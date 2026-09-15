#!/usr/bin/env python3
"""Does a position I gain fix the body-yaw endpoint error? A guarded A/B test.

Background
----------
All endpoint error on this robot is the servo failing to reach its own goal:
the command chain delivers the post-IK target to motor 10 within one encoder
count, and measured yaw equals the encoder within one count. With
``position_i_gain = 0`` the body stops where ``Kp * error`` balances the cable
spring and friction -- commanding -160 deg leaves it at -136 deg holding 23% PWM
with 885 available.

A feedforward calibration can only compensate the *average* of that, and only
for the 27% of real motion that goes through A gotos. An integrator removes the
standing error itself, for every command path and every speed.

What this does
--------------
Runs the same move set twice in one session -- once at the baseline gain, once
with the I gain applied -- so the comparison is same-robot, same-thermal-state,
minutes apart. Restores the baseline on every exit path and verifies it.

The only register this can write is position I gain (address 82). PWM, current,
temperature and shutdown limits are untouched, so hardware protection is
unchanged.

    ./pid_experiment.py --host reachy-mini.local            # I gain 200
    ./pid_experiment.py --host reachy-mini.local --i-gain 100
    ./pid_experiment.py --dry-run                           # rehearse, no robot
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import threading
import time
from typing import Any, Optional

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, THIS_DIR)

from mdiag.capture import TargetChainCapture  # noqa: E402
from mdiag.client import MovementClient  # noqa: E402
from mdiag.console import BOLD, CYAN, GREEN, RED, YELLOW, banner, c  # noqa: E402
from mdiag.hunting import (  # noqa: E402
    HuntingConfig,
    check_effort,
    is_hunting,
    settle_profile,
)
from mdiag.pid_write import (  # noqa: E402
    PidWriteError,
    PositionIGainSession,
    motor_snapshot,
    read_position_gains,
)
from mdiag.safety import safe_return_to_zero, sleep_prompt, wake_sequence  # noqa: E402

def _default_results_dir(env_var: str, area: str) -> str:
    """Where sessions are written when no ``--results-dir`` is given.

    The umbrella workspace keeps generated evidence in ``runs/`` beside the tool
    repositories rather than inside them. Prefer that when this checkout sits in
    the workspace, so a direct ``python pid_experiment.py`` invocation lands in
    the same place as the ``./run`` launcher; fall back to a tool-local
    ``results/`` for a standalone checkout. An explicit environment variable
    always wins. The former bare ``"results"`` default was resolved against the
    *current* directory, so it wrote wherever the caller happened to stand.
    """
    override = os.environ.get(env_var)
    if override:
        return override
    workspace_runs = os.path.normpath(
        os.path.join(THIS_DIR, os.pardir, os.pardir, "runs", area)
    )
    if os.path.isdir(workspace_runs):
        return os.path.join(workspace_runs, "results")
    return os.path.join(THIS_DIR, "results")


DEG = 180.0 / math.pi

# target degrees, speed deg/s. Both directions, near and far, slow and fast.
# The A-goto p90 in live face following is 68 deg/s, so 60 is a realistic upper
# case rather than the 20 deg/s the calibration captures used.
MOVES: list[tuple[float, float]] = [
    (+40, 20), (0, 20), (-40, 20), (0, 20),
    (+40, 60), (0, 60), (-40, 60), (0, 60),
    (+120, 40), (0, 40), (-120, 40), (0, 40),
    (+160, 40), (0, 40), (-160, 40), (0, 40),
]

# Tuning set: stays inside the range already proven safe at I=200 (+-120 held
# with only 1-6 PWM), and includes the large moves where the overshoot was most
# visible. No +-160: that is where the integrator wound up to 567 PWM and tripped
# the motor's overload protection.
TUNING_MOVES: list[tuple[float, float]] = [
    (+40, 20), (0, 20), (-40, 20), (0, 20),
    (+120, 40), (0, 40), (-120, 40), (0, 40),
]

# I removes the standing error; D damps the overshoot that I creates. P stays at
# its current value throughout so every row is comparable.
# Measured 2026-09-13: I=200 with no damping reaches the target (+0.08 deg on a
# 40 deg move) but overshoots 1.92 deg and then limit-cycles -- 8 reversals over
# 0.88 deg in 2 s, roughly 2 Hz. So the sweep needs damping, and a gentler
# integrator as the other escape route. A set that hunts is rejected and the
# sweep moves on, so a bad row costs about ten seconds.
GAIN_SETS: list[dict[str, int]] = [
    {"position_i_gain": 200, "position_d_gain": 800},
    {"position_i_gain": 200, "position_d_gain": 1600},
    {"position_i_gain": 100, "position_d_gain": 800},
    {"position_i_gain": 100, "position_d_gain": 1600},
    {"position_i_gain": 50, "position_d_gain": 800},
    {"position_i_gain": 50, "position_d_gain": 0},       # is damping needed at all?
]

HOLD_S = 5.0              # long enough for an integrator to act
ABORT_YAW_DEG = 170.0

# --- validation of a chosen gain -------------------------------------------
#
# The ladder found I=25 (12 too weak, 50 oscillates, 200 hunts). Before it can
# be deployed, it has to be shown safe across the range and speeds the robot
# ACTUALLY uses -- the ladder only covered +-90 deg at one speed.
#
# The PWM guard is grounded in measurement, not invented:
#   I=25 over +-90 deg : median 11-44, p95 <= 70, MAX 77   (limit 885)
#   I=200 at +-160 deg : 567 sustained -> overload -> jam
# 200 is 2.6x anything I=25 has ever drawn and 2.8x below the level that jammed
# the robot, so it catches wind-up long before the mechanism is loaded.
VALIDATE_I_GAIN = 25
VALIDATE_PWM_GUARD = 200
VALIDATE_PWM_WARN = 150
VALIDATE_RANGE_STEPS = [110.0, 130.0, 150.0]   # probed one at a time, both ways
VALIDATE_SPEEDS = [20.0, 40.0, 80.0]           # live A-goto p90 is 68 deg/s
VALIDATE_OFFSETS = [20.0, 60.0]                # short correction and long turn
VALIDATE_MAX_OVERSHOOT_DEG = 2.0

# --- full-range characterisation -------------------------------------------
#
# The +-110 deg probe stopped on OVERSHOOT while PWM was 1-68 of 885 -- nothing
# was mechanically stressed. Overshoot is a quality measurement, not a safety
# limit, and treating it as one left us with no data at all beyond +-110 deg.
# Here, only genuine safety limits stop the run; overshoot and error are simply
# recorded everywhere.
#
# The reason to separate outward from inward: the cable spring OPPOSES outward
# motion and ASSISTS inward motion, so they are two different plants.
#
#   outward at I=0  : undershoots (the original bug)
#   outward at I=25 : integrator overcomes the spring -- 1.71 deg at +-110
#   inward  at I=0  : already near-perfect, ~0.1 deg loss
#   inward  at I=25 : integrator ADDS to the spring's help -- 3.52 deg overshoot
#
# One gain cannot be optimal for both. The open question this answers is whether
# the inward overshoot scales with SPEED: if it does, the app can command
# return-to-centre moves gently and a single gain serves the whole range.
CHARACTERISE_MAGNITUDES = [30.0, 60.0, 90.0, 120.0, 150.0]
CHARACTERISE_SPEEDS = [20.0, 40.0, 80.0]
CHARACTERISE_I_GAIN = 25

# --- ladder mode -----------------------------------------------------------
#
# Screen cheaply, escalate only on success. Each candidate gets ONE small move
# first; if it overshoots, it is rejected in ~25 s and the ladder moves on.
# Only a setting that stays clean earns bigger moves.
#
# Measured 2026-09-13, and the reason this shape exists:
#   I=200 D=0   accurate (+0.08 deg on 40 deg) but 1.92 deg overshoot, 2 Hz hunt
#   I=200 D=800 WORSE: 2.55-2.72 deg overshoot, up to 6 crossings
# D acts on measured position, which on this mechanism is noisy stick-slip, so
# damping amplified the jitter. D is therefore held at 0 and only I is varied.
#
# An integrator drives the error to zero regardless of its size -- I sets only
# how FAST. So a gentler integrator should keep the accuracy and lose the
# overshoot. That is the untested proposition.
# DESCENDING. The objective is the SMALLEST integrator that still arrives, not
# the largest that stays clean: overshoot scales with I (25 -> 0.74 deg,
# 200 -> 1.92 deg), and I=25 already reaches 0.13 deg final error. Climbing above
# a gain that already arrives can only add overshoot for a faster settle nobody
# asked for. Descend until the body stops arriving; the last one that did is the
# answer.
LADDER_I_GAINS = [25, 12, 6]
LADDER_D_GAIN = 0
LADDER_STAGES: list[float] = [20.0, 45.0, 90.0]   # never beyond 90 deg
# Rejection criteria, grounded in what was actually measured rather than a
# number picked out of the air (an arbitrary 0.5 deg threw away a good I=25
# result on 2026-09-13).
#
# What matters is OSCILLATION, not a single smooth overshoot:
#   I=200  peak 1.92 deg then 8 reversals in 2 s at ~2 Hz     -> unusable
#   I=25   peak 0.74 deg then a monotonic decay to 0.13 deg,  -> good: it is
#          PWM falling 7 -> 0, one crossing, no reversals        quieter at rest
#          than the baseline, which strains at PWM 7 forever
#
# So: reject sustained back-and-forth, and reject a transient only if it is
# larger than the static error it replaces (baseline worst at +-20 deg: 2.07 deg).
LADDER_MAX_CROSSINGS = 1              # one pass through the target is fine
LADDER_OVERSHOOT_REJECT_DEG = 1.5     # bigger than this is a real excursion
LADDER_FINAL_ERROR_DEG = 0.6          # it must still arrive
LADDER_MAX_TARGET_DEG = 90.0
BANNED_I_GAINS = {200}                # jammed the robot; never retried


class Aborted(RuntimeError):
    """Stop the current block.

    ``fatal`` separates a safety stop from a measurement. Sustained high PWM,
    heat or an out-of-bounds yaw end the whole session. Hunting does not: in a
    tuning sweep it is the very thing being measured, so the run records it,
    restores that gain set and moves on to the next one.
    """

    def __init__(self, reason: str, *, fatal: bool = True) -> None:
        super().__init__(reason)
        self.fatal = fatal


class Monitor:
    """Rolling body-yaw / PWM / temperature guard.

    Data arrives from ONE persistent 60 Hz capture stream. An earlier version
    called ``read_instrumented_field`` per sample, which opens a fresh WebSocket
    each time — inside a 50 Hz loop with a 0.4 s timeout it never delivered a
    frame, and the blind-guard correctly refused to run.
    """

    def __init__(self, capture: Any, cfg: HuntingConfig) -> None:
        self.capture, self.cfg = capture, cfg
        self.yaw: list[tuple[float, float]] = []
        self.pwm: list[tuple[float, int]] = []
        self.temperature: Optional[int] = None
        self.armed = False        # only check for hunting once the goal is fixed
        # A silent telemetry failure would disable the PWM and heat guards, so
        # the monitor must be able to prove it is actually seeing the motor.
        self.saw_motor_telemetry = False
        self._mark: float = 0.0
        self._lock = threading.Lock()
        self.collected: list[dict] = []
        self.validation: Optional[dict] = None
        self.characterisation: Optional[dict] = None

    # -- fed by the capture thread, one call per streamed row -----------

    def ingest(self, row: dict) -> None:
        t = row.get("t_mono")
        yaw = row.get("measured_body_yaw")
        if t is None:
            return
        with self._lock:
            if yaw is not None:
                self.yaw.append((t, yaw * DEG))
            motor = row.get("body_motor_diagnostics")
            if isinstance(motor, dict) and motor.get("ok"):
                dyn = motor.get("dynamic") or {}
                if "present_pwm_raw" in dyn:
                    self.pwm.append((t, int(dyn["present_pwm_raw"])))
                    self.saw_motor_telemetry = True
                self.temperature = dyn.get("present_temperature_c", self.temperature)
            # Enough history for a whole move plus its hold at 60 Hz.
            self.yaw = self.yaw[-3000:]
            self.pwm = self.pwm[-3000:]

    # -- evaluated on the MAIN thread so an abort interrupts the run ----

    def mark(self) -> None:
        self._mark = time.monotonic()

    def trace_since_mark(self) -> list[tuple[float, float]]:
        with self._lock:
            return [(t, v) for t, v in self.yaw if t >= self._mark]

    def sample(self) -> None:
        """Check every guard against what the stream has delivered."""
        now = time.monotonic()
        stale = self.capture.staleness_s()
        if stale is not None and stale > 1.5:
            raise Aborted(f"state telemetry stale for {stale:.1f}s")
        with self._lock:
            yaw = list(self.yaw)
            pwm = list(self.pwm)
            temperature = self.temperature
        if yaw and abs(yaw[-1][1]) > ABORT_YAW_DEG:
            raise Aborted(f"measured body yaw {yaw[-1][1]:+.1f} deg beyond "
                          f"+-{ABORT_YAW_DEG}")
        reason = check_effort(pwm, temperature, now=now, cfg=self.cfg)
        if reason:
            raise Aborted(reason)
        if self.armed:
            reason = is_hunting(yaw, now=now, cfg=self.cfg)
            if reason:
                raise Aborted(reason, fatal=False)

    def settle(self, seconds: float) -> None:
        self.armed = True
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.sample()
            time.sleep(0.02)
        self.armed = False
        # Refuse to keep moving with the effort and heat guards blind.
        if not self.saw_motor_telemetry:
            raise Aborted("no motor telemetry reached the monitor — the PWM and "
                          "temperature guards are blind; refusing to continue")


def run_block(client: Any, monitor: Monitor, label: str, *, dry_run: bool,
              moves: Optional[list[tuple[float, float]]] = None,
              collect: bool = False, hold_s: float = HOLD_S) -> list[dict]:
    MOVES = moves if moves is not None else globals()["MOVES"]
    print(c(f"\n  --- {label} ---", BOLD))
    results: list[dict] = []
    if collect and monitor is not None:
        # Publish rows as they are produced so a block cut short by the hunting
        # guard still reports what it measured before it was stopped.
        monitor.collected = results
    simulated_deg = 0.0
    total_s = 0.0
    for target_deg, speed in MOVES:
        # The rehearsal must not touch the client at all: --dry-run is run with
        # no robot and no daemon connection.
        if dry_run:
            start_deg = simulated_deg
            travel = abs(target_deg - start_deg)
            duration = max(travel / speed, 0.3)
            total_s += duration + hold_s
            simulated_deg = float(target_deg)
            results.append({"target_deg": target_deg, "speed_dps": speed,
                            "start_deg": start_deg, "final_deg": float(target_deg),
                            "error_deg": 0.0, "dry_run": True,
                            "overshoot_deg": 0.0, "crossings": 0, "settle_s": None})
            print(f"    {start_deg:+7.1f} -> {target_deg:+7.1f} @ {speed:2g} deg/s  "
                  f"move {duration:4.1f}s + hold {HOLD_S:.0f}s")
            continue
        start = client.present_body_yaw()
        start_deg = start * DEG if start is not None else 0.0
        travel = abs(target_deg - start_deg)
        duration = max(travel / speed, 0.3)
        monitor.mark()                       # start of this move's trace
        res = client.start_goto_body_yaw(math.radians(target_deg), duration=duration)
        uuid = res.get("uuid")
        status = client.await_goto(uuid, timeout=duration + 8.0,
                                   poll_cb=lambda: monitor.sample())
        monitor.settle(hold_s)
        trace = monitor.trace_since_mark()
        profile = settle_profile(trace, start_deg, float(target_deg))
        final = client.present_body_yaw()
        final_deg = final * DEG if final is not None else float("nan")
        snap = motor_snapshot(
            client.read_instrumented_field("body_motor_diagnostics", timeout_s=2.0)
        )
        dyn = (snap or {}).get("dynamic", {}) or {}
        row = {
            "target_deg": target_deg, "speed_dps": speed,
            "start_deg": round(start_deg, 2), "final_deg": round(final_deg, 2),
            "error_deg": round(final_deg - target_deg, 2),
            "goto_status": status,
            "present_pwm_raw": dyn.get("present_pwm_raw"),
            "goal_present_error_deg": dyn.get("goal_present_error_shortest_deg"),
            "in_position": dyn.get("in_position"),
            "temperature_c": dyn.get("present_temperature_c"),
            **profile,
        }
        results.append(row)
        over = profile["overshoot_deg"]
        flag = "  <-- OVERSHOOT" if over >= 1.0 else ""
        print(f"    {start_deg:+7.1f} -> {target_deg:+7.1f} @ {speed:2g} deg/s   "
              f"landed {final_deg:+7.1f}  err {row['error_deg']:+6.2f}  "
              f"over {over:5.2f}  cross {profile['crossings']}  "
              f"PWM {row['present_pwm_raw']}{flag}")
    if dry_run:
        print(f"    ({len(MOVES)} moves, about {total_s / 60.0:.1f} min for this block)")
    return results


def summarise(baseline: list[dict], treated: list[dict], gain: int) -> None:
    banner("Result", CYAN)
    rows = [(b, t) for b, t in zip(baseline, treated) if b.get("target_deg") == t.get("target_deg")]
    if not rows:
        print("  no comparable rows")
        return
    print(f"  {'target':>7s} {'speed':>6s} {'I=0 err':>9s} {'I=%d err' % gain:>10s} {'change':>8s}")
    improved = worse = 0
    for b, t in rows:
        db, dt = abs(b["error_deg"]), abs(t["error_deg"])
        if dt < db - 0.2: improved += 1
        elif dt > db + 0.2: worse += 1
        print(f"  {b['target_deg']:+7.0f} {b['speed_dps']:6g} {b['error_deg']:+9.2f} "
              f"{t['error_deg']:+10.2f} {dt - db:+8.2f}")
    med = lambda v: sorted(v)[len(v) // 2]
    mb = med([abs(b["error_deg"]) for b, _ in rows])
    mt = med([abs(t["error_deg"]) for _, t in rows])
    print(f"\n  median |error|: {mb:.2f} deg  ->  {mt:.2f} deg")
    print(f"  worst  |error|: {max(abs(b['error_deg']) for b, _ in rows):.2f} deg  ->  "
          f"{max(abs(t['error_deg']) for _, t in rows):.2f} deg")
    print(f"  improved {improved} / worse {worse} / unchanged {len(rows) - improved - worse}")
    far = [(b, t) for b, t in rows if abs(b["target_deg"]) >= 160]
    if far:
        print("\n  the decisive cells (+-160 deg, which stalled at -136/+149 before):")
        for b, t in far:
            print(f"    target {b['target_deg']:+.0f}: landed {b['final_deg']:+.1f} "
                  f"-> {t['final_deg']:+.1f}")


def run_ladder(client: Any, monitor: Monitor, host: str, port: int, motor_id: int,
               log: Any = print) -> list[dict]:
    """Screen I gains cheaply, escalate move size only while they stay clean.

    Returns one record per candidate: how far it got and why it stopped.
    """
    records: list[dict] = []
    best: Optional[int] = None
    for i_gain in LADDER_I_GAINS:
        if i_gain in BANNED_I_GAINS:
            continue
        label = f"I={i_gain} D={LADDER_D_GAIN}"
        record = {"i_gain": i_gain, "d_gain": LADDER_D_GAIN,
                  "stages": [], "rejected": None, "reached_deg": 0.0}
        log(c(f"\n  === {label} ===", BOLD))
        try:
            with PositionIGainSession(
                    host, port, motor_id, client=client, log=log,
                    gains={"position_i_gain": i_gain,
                           "position_d_gain": LADDER_D_GAIN}):
                for stage in LADDER_STAGES:
                    moves = [(+stage, 20.0), (0.0, 20.0),
                             (-stage, 20.0), (0.0, 20.0)]
                    rows = run_block(client, monitor, f"{label} at +-{stage:g} deg",
                                     dry_run=False, moves=moves, collect=True)
                    worst = max((r.get("overshoot_deg", 0.0) for r in rows),
                                default=0.0)
                    worst_err = max((abs(r["error_deg"]) for r in rows), default=0.0)
                    worst_cross = max((r.get("crossings", 0) for r in rows),
                                      default=0)
                    record["stages"].append(
                        {"stage_deg": stage, "worst_overshoot_deg": round(worst, 2),
                         "worst_error_deg": round(worst_err, 2),
                         "worst_crossings": worst_cross, "rows": rows})
                    # An error PAST the target and an error SHORT of it demand
                    # opposite responses. Treating "settled beyond the target"
                    # as "did not arrive" made the ladder climb to a stronger
                    # integrator, which is the one thing guaranteed to make
                    # settling-past worse.
                    settled_past = max(
                        (r["error_deg"] * (1.0 if r["target_deg"] >= r["start_deg"]
                                           else -1.0) for r in rows), default=0.0)
                    reason = None
                    if worst_cross > LADDER_MAX_CROSSINGS:
                        reason = (f"{worst_cross} crossings at +-{stage:g} deg — "
                                  f"it is oscillating, not settling")
                    elif worst > LADDER_OVERSHOOT_REJECT_DEG:
                        reason = (f"overshoot {worst:.2f} deg at +-{stage:g} deg "
                                  f"(limit {LADDER_OVERSHOOT_REJECT_DEG})")
                    elif settled_past > LADDER_FINAL_ERROR_DEG:
                        reason = (f"settled {settled_past:.2f} deg PAST the target "
                                  f"at +-{stage:g} deg — the integrator is too "
                                  f"strong")
                    elif worst_err > LADDER_FINAL_ERROR_DEG:
                        reason = (f"final error {worst_err:.2f} deg at "
                                  f"+-{stage:g} deg — it does not arrive")
                    if reason:
                        record["rejected"] = reason
                        log(c(f"    -> REJECTED: {reason}", YELLOW))
                        break
                    record["reached_deg"] = stage
                    log(c(f"    +-{stage:g} deg OK: overshoot {worst:.2f} deg, "
                          f"error {worst_err:.2f} deg, {worst_cross} crossing(s)",
                          GREEN))
        except Aborted as exc:
            if exc.fatal:
                records.append(record)
                raise
            record["rejected"] = str(exc)
            log(c(f"    -> REJECTED: {exc}", YELLOW))
        records.append(record)
        if record["rejected"] is None:
            best = i_gain
            log(c(f"    {label} passed every stage up to "
                  f"+-{LADDER_MAX_TARGET_DEG:g} deg", GREEN))
        else:
            # Descending ladder: keep going down while a gain overshoots,
            # oscillates or settles past the target. Stop as soon as one is too
            # WEAK to arrive, because everything below it is weaker still.
            if "does not arrive" in (record["rejected"] or ""):
                log("    stopping the ladder: a weaker integrator cannot arrive "
                    "either")
                break
        time.sleep(2.0)
    banner("Ladder result", CYAN)
    for r in records:
        state = r["rejected"] or f"clean to +-{r['reached_deg']:g} deg"
        errs = [s["worst_error_deg"] for s in r["stages"]]
        log(f"  I={r['i_gain']:<4d} D={r['d_gain']:<4d} worst error "
            f"{max(errs) if errs else float('nan'):5.2f} deg   {state}")
    if best is not None:
        log(c(f"\n  BEST: I={best} — accurate and no overshoot up to "
              f"+-{LADDER_MAX_TARGET_DEG:g} deg", GREEN))
    else:
        log(c("\n  No integrator setting stayed clean. The feedforward "
              "calibration law is the remaining option.", YELLOW))
    return records


def _stage_worst(rows: list[dict]) -> dict:
    return {
        "worst_error_deg": round(max((abs(r["error_deg"]) for r in rows), default=0.0), 2),
        "worst_overshoot_deg": round(max((r.get("overshoot_deg", 0.0) for r in rows),
                                         default=0.0), 2),
        "worst_crossings": max((r.get("crossings", 0) for r in rows), default=0),
        "worst_pwm": max((abs(r.get("present_pwm_raw") or 0) for r in rows), default=0),
    }


def run_validation(client: Any, monitor: Monitor, host: str, port: int,
                   motor_id: int, log: Any = print) -> dict:
    """Prove a chosen gain across the range, speeds, origins and directions.

    Two phases. First walk OUTWARD one step at a time, stopping at the first
    angle where effort or overshoot says the mechanism is loading up -- that
    establishes the envelope by measurement instead of assumption. Then exercise
    a matrix of origins, directions and speeds strictly inside it.
    """
    out: dict[str, Any] = {"i_gain": VALIDATE_I_GAIN, "range_probe": [],
                           "safe_envelope_deg": 90.0, "matrix": [],
                           "stopped_because": None, "complete": False}
    # Published immediately so a run cut short — by a dropped connection, an
    # abort or Ctrl-C — still saves everything measured up to that point. The
    # 2026-09-14 session lost its whole structured result to a ConnectionReset
    # because this was only returned at the end.
    monitor.validation = out
    with PositionIGainSession(host, port, motor_id, client=client, log=log,
                              gains={"position_i_gain": VALIDATE_I_GAIN,
                                     "position_d_gain": 0}):
        # ---- phase 1: how far can it safely go? ----
        banner(f"Phase 1 — range probe at I={VALIDATE_I_GAIN}", CYAN)
        for step in VALIDATE_RANGE_STEPS:
            rows = run_block(client, monitor, f"probe +-{step:g} deg",
                             dry_run=False, collect=True,
                             moves=[(+step, 40.0), (0.0, 40.0),
                                    (-step, 40.0), (0.0, 40.0)])
            w = _stage_worst(rows)
            w["step_deg"] = step
            w["rows"] = rows
            out["range_probe"].append(w)
            log(f"    +-{step:g} deg: error {w['worst_error_deg']:.2f}  "
                f"overshoot {w['worst_overshoot_deg']:.2f}  "
                f"crossings {w['worst_crossings']}  PWM {w['worst_pwm']}/885")
            if w["worst_pwm"] >= VALIDATE_PWM_WARN:
                out["stopped_because"] = (
                    f"PWM {w['worst_pwm']} at +-{step:g} deg reached the "
                    f"{VALIDATE_PWM_WARN} warning level — the mechanism is loading up")
            elif w["worst_overshoot_deg"] > VALIDATE_MAX_OVERSHOOT_DEG:
                out["stopped_because"] = (
                    f"overshoot {w['worst_overshoot_deg']:.2f} deg at +-{step:g} deg")
            elif w["worst_crossings"] > LADDER_MAX_CROSSINGS:
                out["stopped_because"] = (
                    f"{w['worst_crossings']} crossings at +-{step:g} deg")
            if out["stopped_because"]:
                log(c(f"    stopping the outward probe: {out['stopped_because']}",
                      YELLOW))
                break
            out["safe_envelope_deg"] = step

        envelope = out["safe_envelope_deg"]
        log(c(f"\n  safe envelope: +-{envelope:g} deg", GREEN))

        # ---- phase 2: move AROUND inside that envelope ----
        banner(f"Phase 2 — origins, directions and speeds within +-{envelope:g} deg",
               CYAN)
        # Three origins cover what matters: both extremes (where the cable
        # spring is strongest and the hysteresis widest) and the centre.
        origins = [-envelope * 0.8, 0.0, envelope * 0.8]
        for speed in VALIDATE_SPEEDS:
            for origin in origins:
                moves: list[tuple[float, float]] = [(round(origin, 1), 40.0)]
                for offset in VALIDATE_OFFSETS:
                    for sign in (+1.0, -1.0):
                        target = origin + sign * offset
                        if abs(target) > envelope:
                            continue
                        moves.append((round(target, 1), speed))
                        moves.append((round(origin, 1), speed))
                if len(moves) <= 1:
                    continue
                rows = run_block(
                    client, monitor,
                    f"origin {origin:+.0f} deg at {speed:g} deg/s",
                    dry_run=False, moves=moves, collect=True,
                    # Measured on the I=25 ladder: settle takes a median of
                    # 1.76 s but up to 5.97 s, the +-90 deg moves took 4.2-4.3 s,
                    # and 6 moves had not settled inside a 5 s hold at all. A
                    # 2.5 s hold would therefore cut large moves off mid-creep
                    # and report an error that is really just unfinished
                    # settling. Keep the full hold and pay the ~3 extra minutes.
                    hold_s=HOLD_S)
                w = _stage_worst(rows)
                w.update(origin_deg=round(origin, 1), speed_dps=speed, rows=rows)
                out["matrix"].append(w)
                log(f"    origin {origin:+6.1f} @ {speed:2g} deg/s: "
                    f"error {w['worst_error_deg']:.2f}  "
                    f"overshoot {w['worst_overshoot_deg']:.2f}  "
                    f"crossings {w['worst_crossings']}  PWM {w['worst_pwm']}")
    out["complete"] = True
    return out


def run_characterisation(client: Any, monitor: Monitor, host: str, port: int,
                         motor_id: int, i_gain: int, log: Any = print) -> dict:
    """Overshoot and error vs angle, direction and speed across the whole range.

    Every cell is an outward leg (0 -> target) and an inward leg (target -> 0)
    at the same speed, recorded separately because the spring makes them two
    different plants. Nothing here stops on overshoot: only PWM, temperature,
    sustained oscillation or a yaw bound will end the run.
    """
    out: dict[str, Any] = {"i_gain": i_gain, "cells": [], "complete": False,
                           "stopped_because": None}
    monitor.characterisation = out
    order = [(m, sign, sp) for sp in CHARACTERISE_SPEEDS
             for m in CHARACTERISE_MAGNITUDES for sign in (+1.0, -1.0)]
    with PositionIGainSession(host, port, motor_id, client=client, log=log,
                              gains={"position_i_gain": i_gain,
                                     "position_d_gain": 0}):
        banner(f"Full-range characterisation at I={i_gain}", CYAN)
        log(f"  {len(order)} cells: {len(CHARACTERISE_MAGNITUDES)} magnitudes x "
            f"2 directions x {len(CHARACTERISE_SPEEDS)} speeds, outward and "
            f"inward measured separately")
        for magnitude, sign, speed in order:
            target = sign * magnitude
            rows = run_block(client, monitor,
                             f"{target:+.0f} deg at {speed:g} deg/s",
                             dry_run=False, collect=True,
                             moves=[(target, speed), (0.0, speed)])
            if len(rows) < 2:
                continue
            outward, inward = rows[0], rows[1]
            cell = {
                "magnitude_deg": magnitude, "sign": sign, "speed_dps": speed,
                "outward": {k: outward.get(k) for k in
                            ("start_deg", "target_deg", "final_deg", "error_deg",
                             "overshoot_deg", "crossings", "settle_s",
                             "present_pwm_raw")},
                "inward": {k: inward.get(k) for k in
                           ("start_deg", "target_deg", "final_deg", "error_deg",
                            "overshoot_deg", "crossings", "settle_s",
                            "present_pwm_raw")},
            }
            out["cells"].append(cell)
            log(f"    {target:+6.0f} @ {speed:2g} deg/s   "
                f"OUT err {outward['error_deg']:+5.2f} over "
                f"{outward.get('overshoot_deg', 0):4.2f}   "
                f"IN err {inward['error_deg']:+5.2f} over "
                f"{inward.get('overshoot_deg', 0):4.2f}   "
                f"PWM {max(abs(outward.get('present_pwm_raw') or 0), abs(inward.get('present_pwm_raw') or 0))}")
    out["complete"] = True
    return out


def summarise_characterisation(ch: dict, log: Any = print) -> None:
    """Does one gain serve the whole range, or does inward need separate help?"""
    banner("Full-range characterisation", CYAN)
    cells = ch.get("cells") or []
    if not cells:
        log(c("  no cells measured", YELLOW))
        return
    log(f"  gain: I={ch['i_gain']} D=0     cells: {len(cells)}"
        + (f"   (stopped: {ch['stopped_because']})" if ch.get("stopped_because") else ""))

    log("\n  OVERSHOOT by |angle| and speed — outward / inward")
    speeds = sorted({c["speed_dps"] for c in cells})
    mags = sorted({c["magnitude_deg"] for c in cells})
    header = "  " + f"{'|angle|':>8s}" + "".join(f"{s:g} deg/s".rjust(16) for s in speeds)
    log(header)
    for m in mags:
        line = f"  {m:8.0f}"
        for s in speeds:
            sel = [c for c in cells if c["magnitude_deg"] == m and c["speed_dps"] == s]
            if not sel:
                line += " " * 16
                continue
            o = max(abs(c["outward"].get("overshoot_deg") or 0) for c in sel)
            i = max(abs(c["inward"].get("overshoot_deg") or 0) for c in sel)
            line += f"{o:7.2f} /{i:6.2f} "
        log(line)

    log("\n  FINAL ERROR by |angle| and speed — outward / inward")
    log(header)
    for m in mags:
        line = f"  {m:8.0f}"
        for s in speeds:
            sel = [c for c in cells if c["magnitude_deg"] == m and c["speed_dps"] == s]
            if not sel:
                line += " " * 16
                continue
            o = max(abs(c["outward"].get("error_deg") or 0) for c in sel)
            i = max(abs(c["inward"].get("error_deg") or 0) for c in sel)
            line += f"{o:7.2f} /{i:6.2f} "
        log(line)

    # the decisive question: is the inward overshoot velocity-dependent?
    log("\n  Is the INWARD overshoot velocity-dependent?")
    for s in speeds:
        v = [abs(c["inward"].get("overshoot_deg") or 0)
             for c in cells if c["speed_dps"] == s]
        big = [abs(c["inward"].get("overshoot_deg") or 0)
               for c in cells if c["speed_dps"] == s and c["magnitude_deg"] >= 90]
        log(f"    {s:2g} deg/s: worst {max(v):5.2f} deg   "
            f"worst at |angle|>=90: {max(big) if big else float('nan'):5.2f} deg")
    slow = [abs(c["inward"].get("overshoot_deg") or 0)
            for c in cells if c["speed_dps"] == min(speeds)]
    fast = [abs(c["inward"].get("overshoot_deg") or 0)
            for c in cells if c["speed_dps"] == max(speeds)]
    if slow and fast:
        if max(fast) > max(slow) * 1.4:
            log(c("    -> YES: slowing return-to-centre moves would cut the "
                  "overshoot, so one gain can serve the whole range.", GREEN))
        elif max(slow) > max(fast) * 1.4:
            log(c("    -> INVERTED: slower is worse. The integrator, not "
                  "momentum, is carrying it past.", YELLOW))
        else:
            log(c("    -> NO: overshoot is speed-independent, so it is the "
                  "integrator itself. Inward moves need separate treatment.",
                  YELLOW))
    pwm = max(max(abs(c["outward"].get("present_pwm_raw") or 0),
                  abs(c["inward"].get("present_pwm_raw") or 0)) for c in cells)
    log(f"\n  max standing PWM anywhere: {pwm}/885")


def summarise_validation(v: dict, log: Any = print) -> None:
    banner("Validation result", CYAN)
    log(f"  gain tested: I={v['i_gain']} D=0")
    log(f"  safe envelope: +-{v['safe_envelope_deg']:g} deg"
        + (f"   (stopped: {v['stopped_because']})" if v["stopped_because"] else ""))
    rows = [w for w in v["matrix"]]
    if not rows:
        log(c("  no matrix data", YELLOW))
        return
    log(f"\n  {'origin':>7s} {'speed':>6s} {'|err|':>6s} {'over':>6s} {'cross':>5s} {'PWM':>5s}")
    for w in rows:
        log(f"  {w['origin_deg']:+7.1f} {w['speed_dps']:6g} {w['worst_error_deg']:6.2f} "
            f"{w['worst_overshoot_deg']:6.2f} {w['worst_crossings']:5d} {w['worst_pwm']:5d}")
    err = max(w["worst_error_deg"] for w in rows)
    over = max(w["worst_overshoot_deg"] for w in rows)
    cross = max(w["worst_crossings"] for w in rows)
    pwm = max(w["worst_pwm"] for w in rows)
    log(f"\n  ACROSS EVERYTHING: worst error {err:.2f} deg, worst overshoot "
        f"{over:.2f} deg, max crossings {cross}, max PWM {pwm}/885")
    by_speed = {}
    for w in rows:
        by_speed.setdefault(w["speed_dps"], []).append(w["worst_overshoot_deg"])
    log("  overshoot by speed: " + "  ".join(
        f"{s:g} deg/s -> {max(v):.2f}" for s, v in sorted(by_speed.items())))
    # How long the integrator needs matters as much as where it ends up: live
    # face tracking re-commands every few hundred ms, so a gain that needs
    # seconds to converge will never reach steady state in service.
    settles = sorted(r["settle_s"] for w in rows for r in w["rows"]
                     if r.get("settle_s") is not None)
    never = sum(1 for w in rows for r in w["rows"] if r.get("settle_s") is None)
    if settles:
        log(f"  settle time: median {settles[len(settles) // 2]:.2f}s  "
            f"max {settles[-1]:.2f}s   still creeping at end of hold: {never}")
        if settles[len(settles) // 2] > 1.0:
            log(c("  NOTE: live tracking re-commands far faster than this, so "
                  "steady-state accuracy will not be reached in service — the "
                  "live session is what decides.", YELLOW))


def summarise_sweep(baseline: list[dict],
                    sweep: list[tuple[dict[str, int], list[dict], Optional[str]]]
                    ) -> None:
    """Which gain set arrives accurately AND without running past the target."""
    banner("Gain sweep — accuracy vs overshoot", CYAN)
    med = lambda v: sorted(v)[len(v) // 2] if v else float("nan")

    def stats(rows):
        if not rows:
            return None
        return (med([abs(r["error_deg"]) for r in rows]),
                max(abs(r["error_deg"]) for r in rows),
                max((r.get("overshoot_deg", 0.0) for r in rows), default=0.0),
                max((r.get("crossings", 0) for r in rows), default=0),
                len(rows))

    print(f"  {'gains':>16s} {'n':>3s} {'|err| med':>9s} {'|err| max':>9s} "
          f"{'over max':>8s} {'cross':>5s}  verdict")
    table = [("I=0 D=0 baseline", stats(baseline), None)]
    for gains, rows, hunted in sweep:
        label = " ".join(f"{k.split('_')[1].upper()}={v}"
                         for k, v in sorted(gains.items()))
        table.append((label, stats(rows), hunted))

    usable = []
    for label, s, hunted in table:
        if s is None:
            print(f"  {label:>16s} {'-':>3s} {'-':>9s} {'-':>9s} {'-':>8s} {'-':>5s}  "
                  f"{'HUNTED before any move completed' if hunted else 'no data'}")
            continue
        verdict = "HUNTED" if hunted else ""
        if not hunted and label != "I=0 D=0 baseline":
            if s[1] <= 1.0 and s[2] <= 1.0:
                verdict = "usable"
                usable.append((label, s))
            else:
                verdict = "too much overshoot" if s[2] > 1.0 else "not accurate enough"
        print(f"  {label:>16s} {s[4]:3d} {s[0]:9.2f} {s[1]:9.2f} {s[2]:8.2f} "
              f"{s[3]:5d}  {verdict}")

    print()
    if usable:
        best = min(usable, key=lambda kv: (kv[1][2], kv[1][1]))
        print(c(f"  BEST: {best[0]} — worst error {best[1][1]:.2f} deg, "
                f"worst overshoot {best[1][2]:.2f} deg", GREEN))
        print("  Next: probe the range outward from +-120 deg with this setting.")
    else:
        print(c("  No setting both arrives accurately and stays put.", YELLOW))
        print("  If every set hunted, the integrator is fighting stick-slip: try a")
        print("  lower I (25) or higher D. If they were accurate but overshot, D")
        print("  needs to go higher.")


def main(argv: Optional[list[str]] = None) -> int:
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--host", default="reachy-mini.local")
    p.add_argument("--port", type=int, default=8000)
    p.add_argument("--i-gain", type=int, default=200,
                   help="position I gain to test (0 disables; default 200)")
    p.add_argument("--motor-id", type=int, default=10)
    p.add_argument("--dry-run", action="store_true", help="rehearse without a robot")
    p.add_argument("--characterise", "--characterize", action="store_true",
                   dest="characterise",
                   help=f"overshoot and error across the WHOLE range at "
                        f"I={CHARACTERISE_I_GAIN}: magnitudes "
                        f"{'/'.join(str(int(m)) for m in CHARACTERISE_MAGNITUDES)} deg, "
                        f"both signs, speeds "
                        f"{'/'.join(str(int(v)) for v in CHARACTERISE_SPEEDS)} deg/s, "
                        f"outward and inward measured separately. Only PWM, heat, "
                        f"oscillation or a yaw bound stop it — overshoot is "
                        f"recorded, never a stopping condition.")
    p.add_argument("--validate", action="store_true",
                   help=f"prove I={VALIDATE_I_GAIN} across range, origins, "
                        f"directions and speeds. Walks outward one step at a "
                        f"time to find the safe envelope by measurement, then "
                        f"exercises a matrix inside it. PWM guard {VALIDATE_PWM_GUARD}"
                        f"/885 (I=25 has never drawn more than 77).")
    p.add_argument("--ladder", action="store_true",
                   help="screen I gains from gentlest upward: one small move per "
                        "candidate, rejected in ~25 s if it overshoots, and bigger "
                        "moves only for settings that stay clean. Never exceeds "
                        "+-90 deg. This is the one to run.")
    p.add_argument("--tune", action="store_true",
                   help="sweep I/D gain combinations on a short move set and "
                        "report OVERSHOOT as well as final error. Stays within "
                        "+-120 deg. Use this to stop the body running past its "
                        "target before choosing gains.")
    p.add_argument("--restore-only", action="store_true",
                   help="write position I gain back to 0 and verify, then exit. "
                        "Moves nothing; use after an interrupted run.")
    p.add_argument(
        "--results-dir",
        default=_default_results_dir(
            "REACHY_BODY_MOVEMENT_RESULTS_DIR", "body_movement"
        ),
    )
    a = p.parse_args(argv)

    if a.restore_only:
        banner("Restore position I gain to 0", CYAN)
        client = MovementClient(a.host, a.port)
        client.connect()
        try:
            before = read_position_gains(client)
            print(f"  gains now: P={before['position_p_gain']} "
                  f"I={before['position_i_gain']} D={before['position_d_gain']}")
            if before["position_i_gain"] == 0 and before["position_d_gain"] == 0:
                print(c("  I and D already 0 — nothing to do.", GREEN))
            else:
                from mdiag.pid_write import write_gain
                for gain in ("position_i_gain", "position_d_gain"):
                    if before[gain] != 0:
                        seen = write_gain(a.host, a.port, a.motor_id, gain, 0,
                                          client=client)
                        print(c(f"  {gain} = {seen} (verified by telemetry)", GREEN))
            if before["position_p_gain"] != 200:
                print(c(f"  NOTE: position_p_gain is {before['position_p_gain']}, "
                        f"not 200. If the motor rebooted it reset to its factory "
                        f"default; P must be put back to 200 before further "
                        f"measurements.", YELLOW))
            return 0
        except Exception as exc:  # noqa: BLE001
            print(c(f"  RESTORE FAILED: {exc}", RED))
            print(c("  power-cycle the robot to clear the gain.", RED))
            return 1
        finally:
            client.close()

    banner("Body motor — position I gain A/B test", CYAN)
    print("  This WRITES one motor register (position I gain, address 82) and")
    print("  restores it on every exit path. PWM, current, temperature and")
    print("  shutdown limits are not touched.\n")

    if a.dry_run:
        print(c("  dry run: no robot, no write.", YELLOW))
        base = run_block(None, None, "baseline (rehearsed)", dry_run=True)
        treated = run_block(None, None, f"I gain {a.i_gain} (rehearsed)", dry_run=True)
        summarise(base, treated, a.i_gain)
        return 0

    client = MovementClient(a.host, a.port)
    # This robot's network has dropped three sessions. A bare connect() dumps a
    # 60-line urllib3 traceback that says nothing useful, so retry briefly and
    # then fail with something actionable.
    for attempt in range(1, 4):
        try:
            client.connect()
            break
        except Exception as exc:  # noqa: BLE001
            if attempt < 3:
                print(c(f"  daemon not answering (attempt {attempt}/3) — "
                        f"retrying in 3 s...", YELLOW))
                time.sleep(3.0)
                continue
            print(c(f"\n  Cannot reach the daemon at {a.host}:{a.port}.", RED))
            print(f"  {type(exc).__name__}: {str(exc)[:120]}")
            print("\n  Nothing was written and nothing moved. Check:")
            print(f"    ping {a.host}")
            print(f"    curl -m 5 http://{a.host}:8000/api/daemon/status")
            print("  If the robot is unreachable at all, power-cycle it; that also")
            print("  clears any motor gain left set by an interrupted run.")
            return 2
    cfg = HuntingConfig()
    os.makedirs(a.results_dir, exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    samples_path = os.path.join(a.results_dir, f"pid_experiment_{stamp}.samples.jsonl")
    # One persistent 60 Hz stream feeds the guards AND records the full
    # trajectory of every move, so overshoot is measured rather than eyeballed.
    capture = TargetChainCapture(a.host, a.port, samples_path, frequency=60.0)
    monitor = Monitor(capture, cfg)
    # Wired after construction because the two reference each other: the monitor
    # reads the capture's staleness, and the capture pushes each row to the
    # monitor. The capture reads this attribute per row, so setting it here is
    # equivalent to passing it in.
    capture._on_row = monitor.ingest
    session: Optional[PositionIGainSession] = None
    baseline_rows: list[dict] = []
    sweep_record: list[dict] = []
    audit: dict[str, Any] = {"stamp": stamp, "host": a.host,
                             "restore_attempted": False,
                             "restore_reported_ok": False}
    treated_rows: list[dict] = []
    aborted: Optional[str] = None
    robot_awake = False
    try:
        capture.start()
        mode = client.motor_status()
        print(f"  motors: {mode}")
        gains = read_position_gains(client)
        print(f"  gains in force: P={gains['position_p_gain']} "
              f"I={gains['position_i_gain']} D={gains['position_d_gain']}")
        if gains["position_i_gain"] != 0 or gains["position_d_gain"] != 0:
            print(c("  position I or D gain is already non-zero — stopping so a "
                    "stale value is not mistaken for a baseline. Clear it with "
                    "--restore-only.", RED))
            return 2
        if gains["position_p_gain"] != 200:
            print(c(f"  position_p_gain is {gains['position_p_gain']}, not the 200 "
                    f"every previous measurement used. If the motor rebooted it "
                    f"reset to its factory default; results would not be "
                    f"comparable. Stopping.", RED))
            return 2

        if not wake_sequence(client):
            print(c("  head-clear not confirmed; nothing moved.", RED))
            return 2
        robot_awake = True

        if a.characterise:
            monitor.cfg = HuntingConfig(pwm_abort=VALIDATE_PWM_GUARD,
                                        pwm_abort_sustained_s=2.0,
                                        temperature_abort_c=50)
            baseline_rows = run_block(
                client, monitor, "BASELINE  (I = 0, D = 0)", dry_run=False,
                moves=[(+90.0, 40.0), (0.0, 40.0), (-90.0, 40.0), (0.0, 40.0)])
            ch = run_characterisation(client, monitor, a.host, a.port, a.motor_id,
                                      CHARACTERISE_I_GAIN)
            summarise_characterisation(ch)
            treated_rows = []

        elif a.validate:
            monitor.cfg = HuntingConfig(pwm_abort=VALIDATE_PWM_GUARD,
                                        pwm_abort_sustained_s=2.0,
                                        temperature_abort_c=50)
            baseline_rows = run_block(
                client, monitor, "BASELINE  (I = 0, D = 0)", dry_run=False,
                moves=[(+45.0, 40.0), (0.0, 40.0), (-45.0, 40.0), (0.0, 40.0)])
            validation = run_validation(client, monitor, a.host, a.port, a.motor_id)
            summarise_validation(validation)
            treated_rows = []

        elif a.ladder:
            # One short baseline at the smallest stage, for comparison only.
            baseline_rows = run_block(
                client, monitor, "BASELINE  (I = 0, D = 0)", dry_run=False,
                moves=[(+LADDER_STAGES[0], 20.0), (0.0, 20.0),
                       (-LADDER_STAGES[0], 20.0), (0.0, 20.0)])
            sweep_record = run_ladder(client, monitor, a.host, a.port, a.motor_id)
            treated_rows = []

        elif a.tune:
            moves = TUNING_MOVES
            baseline_rows = run_block(client, monitor, "BASELINE  (I = 0, D = 0)",
                                      dry_run=False, moves=moves)
            sweep: list[tuple[dict[str, int], list[dict], Optional[str]]] = []
            for gains in GAIN_SETS:
                label = " ".join(f"{k.split('_')[1].upper()}={v}"
                                 for k, v in sorted(gains.items()))
                rows: list[dict] = []
                hunted: Optional[str] = None
                try:
                    with PositionIGainSession(a.host, a.port, a.motor_id,
                                              client=client, log=print,
                                              gains=gains) as session:
                        rows = run_block(client, monitor, f"TUNING   {label}",
                                         dry_run=False, moves=moves,
                                         collect=True)
                except Aborted as exc:
                    if exc.fatal:
                        raise
                    # Hunting is the measurement, not a failure of the run.
                    hunted = str(exc)
                    rows = monitor.collected
                    print(c(f"    -> {label} REJECTED: {exc}", YELLOW))
                # The context manager has already restored this set, so the
                # next one starts from a clean 0/0 baseline. `session` is left
                # pointing at it deliberately: restore() is idempotent, and the
                # outer finally calling it again is a harmless backstop.
                sweep.append((gains, rows, hunted))
                # let the mechanism and the motor settle between settings
                time.sleep(2.0)
            summarise_sweep(baseline_rows, sweep)
            treated_rows = next((r for _, r, h in sweep if r and not h), [])
            sweep_record = [{"gains": g, "rows": r, "rejected": h}
                            for g, r, h in sweep]
        else:
            baseline_rows = run_block(client, monitor, "BASELINE  (I = 0, D = 0)",
                                      dry_run=False)
            with PositionIGainSession(a.host, a.port, a.motor_id, a.i_gain,
                                      client=client, log=print) as session:
                treated_rows = run_block(client, monitor,
                                         f"TREATED   (position_i_gain = {a.i_gain})",
                                         dry_run=False)
    except Aborted as exc:
        aborted = str(exc)
        print(c(f"\n  ABORTED: {exc}", RED))
    except (PidWriteError, Exception) as exc:  # noqa: BLE001
        aborted = f"{type(exc).__name__}: {exc}"
        print(c(f"\n  ERROR: {aborted}", RED))
    finally:
        if session is not None:
            session.restore()
        try:
            capture.stop()
        except Exception:  # noqa: BLE001
            pass
        # Audit record: an interrupted run must be independently verifiable
        # from the artifact alone, without asking the robot or the operator.
        audit["restore_attempted"] = session is not None and session.applied
        audit["restore_reported_ok"] = bool(session and session.restored)
        audit["restore_error"] = session.restore_error if session else None
        try:
            final_gains = read_position_gains(client)
            audit["final_gains"] = final_gains
            audit["gains_clean"] = (final_gains["position_i_gain"] == 0
                                    and final_gains["position_d_gain"] == 0)
            print(f"\n  gains now: P={final_gains['position_p_gain']} "
                  f"I={final_gains['position_i_gain']} D={final_gains['position_d_gain']}")
            if not audit["gains_clean"]:
                print(c("  *** position I/D are NOT back to 0 — power-cycle the "
                        "robot before any further use ***", RED))
        except Exception as exc:  # noqa: BLE001
            audit["final_gains"] = None
            audit["gains_clean"] = None
            audit["final_gains_error"] = str(exc)
            print(c(f"  could not confirm final gains: {exc}", RED))
        try:
            snap = motor_snapshot(
                client.read_instrumented_field("body_motor_diagnostics", timeout_s=3.0))
            dyn = (snap or {}).get("dynamic") or {}
            audit["hardware_error_status"] = dyn.get("hardware_error_status")
            audit["final_temperature_c"] = dyn.get("present_temperature_c")
            audit["final_pwm"] = dyn.get("present_pwm_raw")
            audit["final_position_pulses"] = dyn.get("present_position_pulses")
        except Exception as exc:  # noqa: BLE001
            audit["motor_state_error"] = str(exc)
        if robot_awake:
            cleanup: dict[str, Any] = {}
            try:
                cleanup = safe_return_to_zero(client)
                print(f"  return to zero: "
                      f"{cleanup.get('return_confirm', {}).get('detail', cleanup)}")
            except Exception as exc:  # noqa: BLE001
                cleanup = {"error": str(exc), "cleanup_failed": True}
                print(c(f"  cleanup error: {exc}", RED))
            audit["cleanup"] = cleanup
            # sleep_prompt folds only when cleanup actually confirmed the return,
            # so it must see the real result, never a placeholder.
            sleep_prompt(client, cleanup, dry_run=False)

    for partial in (monitor.validation, monitor.characterisation):
        if partial is not None:
            sweep_record = [partial]
            if not partial.get("complete"):
                print(c("  (run was cut short — partial results saved)", YELLOW))
    if baseline_rows and treated_rows and not a.tune and not a.validate:
        summarise(baseline_rows, treated_rows, a.i_gain)
    # Written unconditionally: a session that aborted before any movement still
    # has to leave an auditable record of what the gains were left at.
    os.makedirs(a.results_dir, exist_ok=True)
    path = os.path.join(a.results_dir, f"pid_experiment_{stamp}.json")
    with open(path, "w") as f:
        json.dump({"i_gain": a.i_gain, "tune": bool(a.tune),
                   "validate": bool(a.validate), "aborted": aborted,
                   "audit": audit, "baseline": baseline_rows,
                   "treated": treated_rows, "sweep": sweep_record}, f, indent=2)
    print(c(f"\n  saved: {path}", GREEN))
    print(c(f"  full 60 Hz traces: {samples_path}", GREEN))
    if audit.get("gains_clean") is False:
        print(c("  AUDIT: gains were NOT restored — see 'audit' in the artifact", RED))
    return 1 if aborted else 0


if __name__ == "__main__":
    raise SystemExit(main())
