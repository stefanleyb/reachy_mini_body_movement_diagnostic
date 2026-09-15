#!/usr/bin/env python3
"""Body-movement convergence diagnostic — interactive runner.

One local program that isolates Reachy Mini body motion from face detection and
compares the two motion paths the body-following app actually uses:

* ``A_GOTO``  — a 1.5 s min-jerk ``goto`` sending ``head_pose`` and ``body_yaw``
  together (task UUID, completion/failure recorded);
* ``B_STEP``  — a one-shot absolute ``set_target`` sending ``target_head_pose``
  and ``target_body_yaw`` together (REST ack recorded; not resent);
* ``B_STREAM`` — a deterministic 20 Hz / 1 deg moving-target stream to the same
  endpoint, then an unchanged final target.

**Every** body command — every setup goto, measured move, streamed step, hold
and the return-to-zero — carries a canonical upright head pose
(``x=y=z=roll=pitch=0``, world head yaw = commanded body yaw). ``head=None`` is
never sent and no head target is built from a measured pose: with ``head=None``
the daemon re-commands the measured head pose through IK, which drove the head
downward into the body on 2026-09-10. ``mdiag/kinematics_check.py`` proves
offline, against the robot's own ``AnalyticalKinematics``, that this keeps the
Stewart platform at neutral for the whole planned trajectory; a run refuses to
move if that proof fails.

Staged execution — the 54-trial matrix is never the default / first robot run:

    ./run --dry-run --canary A_GOTO:pos       # rehearse one canary, no robot
    ./run --preflight --host <robot>          # read-only status + kinematics proof
    ./run --canary A_GOTO:pos --host <robot>  # straighten head, then test 0 -> +10
    ./run --matrix --host <robot>             # full 54-trial matrix (after canaries)
    ./run --end-range --host <robot>          # separate slow +-70/80/90 profile
    ./run --calibration-profile --host <robot> # centred slow +-10..100 sweep

It is **not** body-following 0.10: no handoff controller, no face inputs, and it
changes no PID / calibration / limits / daemon code. The legacy matrix remains
within +-50 deg; the explicitly selected end-range profile is separate and
bounded to +-90 deg. It requires the mandatory
daemon wake + a physical head-clear confirmation before it may move anything,
and on completion / abort it stops motion, holds the measured body yaw and does
one slow body-only return to zero.
"""

from __future__ import annotations

import argparse
import math
import os
import sys
import threading
import time
from dataclasses import asdict, dataclass, field
from typing import Any, Optional

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
def _default_results_dir(env_var: str, area: str) -> str:
    """Where sessions are written when no ``--results-dir`` is given.

    The umbrella workspace keeps generated evidence in ``runs/`` beside the tool
    repositories rather than inside them. Prefer that when this checkout sits in
    the workspace, so a direct ``python movement_diagnostic.py`` invocation
    lands in the same place as the ``./run`` launcher; fall back to a
    tool-local ``results/`` for a standalone checkout. An explicit environment
    variable always wins.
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

if THIS_DIR not in sys.path:
    sys.path.insert(0, THIS_DIR)

from mdiag import trials as TR  # noqa: E402
from mdiag.capture import TargetChainCapture  # noqa: E402
from mdiag.console import (  # noqa: E402
    BOLD,
    CYAN,
    DIM,
    GREEN,
    RED,
    YELLOW,
    ask_yes_no,
    banner,
    bell,
    c,
    press_enter,
)
from mdiag.metrics import (  # noqa: E402
    STILLNESS_RANGE_DEG,
    STILLNESS_WINDOW_S,
    TrialContext,
    derive_trial_metrics,
)
from mdiag.report import Recorder  # noqa: E402
from mdiag.safety import (  # noqa: E402
    AbortConfig,
    AbortMonitor,
    safe_return_to_zero,
    sleep_prompt,
    verify_measurement_preconditions,
    wake_sequence,
)

_DEG = 180.0 / math.pi


class Aborted(Exception):
    def __init__(self, reason: str) -> None:
        super().__init__(reason)
        self.reason = reason


@dataclass
class RunConfig:
    host: str = "reachy-mini.local"
    port: int = 8000
    dry_run: bool = False
    results_dir: str = field(
        default_factory=lambda: _default_results_dir(
            "REACHY_BODY_MOVEMENT_RESULTS_DIR", "body_movement"
        )
    )
    only_blocks: Optional[list[str]] = None
    hardware_config_path: Optional[str] = None
    bell: bool = False
    # staged execution — the 54-trial matrix is NEVER the default / first run
    canary: Optional[tuple[str, str]] = None   # (METHOD, "pos"|"neg") — one move
    run_matrix: bool = False                   # --matrix or --only-blocks
    end_range: bool = False                    # separate +-70/80/90 capability profile
    speed_profile: bool = False                # separate 0 -> +-90 deg speed/step battery
    calibration_profile: bool = False          # centred +-10..100 calibration curve
    command_response_profile: bool = False     # origin/distance/velocity A-goto profile
    hysteresis_profile: bool = False           # both-approach calibration-fit profile
    hysteresis_outer_profile: bool = False     # the +-90..160 deg outer band
    blindspot_profile: bool = False            # distance / micro-move / speed gaps
    # timing (documented starting points)
    setup_min_s: float = 1.2
    setup_max_s: float = 3.2
    settle_timeout_s: float = 8.0
    a_goto_duration_s: float = 1.5
    b_stream_hz: float = 20.0
    hold_after_still_s: float = 2.0
    # continuous-stillness confirmation (see _sample_hold) needs more
    # runway than a flat 8s gave slow-settling moves; this is pure
    # observation time after the commanded move already completed, not
    # an extra move, so the larger budget adds no risk.
    hold_hard_max_s: float = 12.0
    confirm_timeout_s: Optional[float] = None  # cleanup return-to-centre confirm
    body_yaw_abort_deg: float = 55.0

    def as_dict(self) -> dict[str, Any]:
        d = asdict(self)
        return d


# --------------------------------------------------------------------------
# session engine
# --------------------------------------------------------------------------

class DiagnosticSession:
    def __init__(self, cfg: RunConfig, client: Any, capture: Any, recorder: Recorder) -> None:
        self.cfg = cfg
        self.client = client
        self.capture = capture
        self.rec = recorder
        self.monitor = AbortMonitor(
            client,
            capture,
            AbortConfig(body_yaw_abort_deg=cfg.body_yaw_abort_deg),
        )

        self.interrupt = threading.Event()
        self._buf: list[dict] = []
        self._collecting = False
        capture_on_row = getattr(capture, "_on_row", None)
        # wire our collector without clobbering an existing hook
        self._prev_on_row = capture_on_row
        try:
            capture._on_row = self._on_row  # type: ignore[attr-defined]
        except Exception:  # noqa: BLE001
            pass

        self.aborted: Optional[dict[str, Any]] = None
        self.operator_notes: list[str] = []
        self._last_ack: Any = None
        self._last_move_status: Optional[str] = None
        # bounded budget for the connectivity-loss reconnect-and-continue path
        # in run_speed_profile (see _reconnect / _looks_like_connectivity_loss)
        # -- a genuine, unrecoverable outage still falls back to the normal
        # full-abort + cleanup path once this is exhausted.
        self._reconnect_budget = 3

    # -- capture collector -------------------------------------------

    def _on_row(self, row: dict) -> None:
        if self._prev_on_row is not None:
            try:
                self._prev_on_row(row)
            except Exception:  # noqa: BLE001
                pass
        if self._collecting:
            self._buf.append(row)

    # -- helpers ---------------------------------------------------

    def _check(self, trial_id: str, phase: str) -> None:
        if self.interrupt.is_set():
            raise Aborted("operator interruption")
        reason = self.monitor.poll(
            last_command_ack=self._last_ack, move_status=self._last_move_status
        )
        if reason:
            self.aborted = {"reason": reason, "trial_id": trial_id, "phase": phase}
            self.rec.event("abort", reason=reason, trial_id=trial_id, phase=phase)
            raise Aborted(reason)

    def _body_series(self) -> list[tuple[float, float]]:
        out = []
        for r in self._buf:
            t = r.get("t_mono")
            v = r.get("measured_body_yaw")
            if isinstance(t, (int, float)) and isinstance(v, (int, float)):
                out.append((t, v))
        return out

    def _is_still(self) -> bool:
        s = self._body_series()
        if len(s) < 3:
            return False
        t_end = s[-1][0]
        win = [v for (t, v) in s if t_end - STILLNESS_WINDOW_S <= t <= t_end]
        covered = s[0][0] <= t_end - STILLNESS_WINDOW_S + 1e-9
        if not covered or len(win) < 3:
            return False
        return (max(win) - min(win)) * _DEG <= STILLNESS_RANGE_DEG

    def _wait_still(self, trial_id: str, phase: str, timeout_s: float) -> bool:
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout_s:
            self._check(trial_id, phase)
            if self._is_still():
                return True
            time.sleep(0.03)
        return False

    def _measured_start_deg(self, t_cmd: float) -> tuple[Optional[float], float]:
        vals = [
            v * _DEG
            for (t, v) in self._body_series()
            if t_cmd - 0.5 <= t <= t_cmd
        ]
        if not vals:
            return None, 0.0
        vals.sort()
        median = vals[len(vals) // 2]
        return median, (max(vals) - min(vals))

    def _run_goto(self, target_rad: float, duration: float, tid: str, phase: str,
                  *, kind: str) -> tuple[Optional[str], str]:
        """Start a body-yaw-only goto NON-BLOCKINGLY and await an authoritative
        result while the abort monitor keeps running the whole time.

        Returns (uuid, status) where status is completed / failed / cancelled /
        timeout / unknown / no_uuid. Never returns 'completed' without a real
        move_completed event.
        """
        started = self.client.start_goto_body_yaw(target_rad, duration=duration)
        uuid = started.get("uuid")
        self.capture.set_context(
            move_uuid=uuid, move_status="running", requested_target_rad=target_rad,
            command_ack=started.get("request"),
        )
        self.rec.event(kind + "_started", trial_id=tid, uuid=uuid,
                       target_rad=target_rad, duration_s=duration)
        if not uuid:
            return None, "no_uuid"
        status = self.client.await_goto(
            uuid,
            timeout=duration + 6.0,
            poll_cb=lambda: self._check(tid, phase),  # continuous safety monitor
        )
        self.capture.set_context(move_status=status)
        return uuid, status

    # -- one trial ---------------------------------------------

    def run_trial(self, trial: TR.Trial, *, is_retry: bool = False) -> dict[str, Any]:
        tid = trial.trial_id
        command_deg = trial.command_deg
        command_rad = trial.command_rad
        self.rec.event(
            "trial_start", trial_id=tid, method=trial.method, block=trial.block,
            start_deg=trial.start_deg, target_deg=trial.target_deg,
            command_target_deg=command_deg,
            occurrence=trial.occurrence, retry=is_retry,
        )
        self._last_ack = None
        self._last_move_status = None
        self.capture.clear_command()
        self.capture.set_context(
            trial_id=tid, block=trial.block, family_key=trial.family_key,
            method=trial.method, direction=trial.direction,
            occurrence=trial.occurrence, pair_id=trial.pair_id, phase="setup",
        )

        # 1. setup move to the intended start position (body-only min-jerk goto)
        self._buf = []
        self._collecting = True
        try:
            # This is also the canary's explicit head-straightening preparation:
            # command the canonical upright head pose together with body yaw 0,
            # wait for authoritative completion, then settle before measuring.
            setup_dur = max(
                self.cfg.setup_min_s,
                min(self.cfg.setup_max_s, abs(trial.start_deg) / 20.0 + 0.6),
            )
            uuid, status = self._run_goto(
                trial.start_rad, setup_dur, tid, "setup", kind="setup_goto"
            )
            self.rec.event("setup_goto", trial_id=tid, target_deg=trial.start_deg,
                           uuid=uuid, status=status)
            if status != "completed":
                self.aborted = {"reason": f"setup goto '{status}' (not an "
                                f"authoritative completion)", "trial_id": tid,
                                "phase": "setup"}
                raise Aborted(self.aborted["reason"])
            self._check(tid, "setup")

            # 2. settle gate — body still within 0.25 deg / 0.5 s
            self.capture.set_context(phase="settle", move_uuid=None,
                                     move_status=None, requested_target_rad=None)
            still = self._wait_still(tid, "settle", self.cfg.settle_timeout_s)
            if not still:
                return self._invalid(trial, "settle_timeout",
                                     "body did not settle before the measured move")

            # 3. issue the method's command(s)
            t_cmd = time.monotonic()
            self.capture.set_context(phase="move", requested_target_rad=command_rad)
            self.rec.event("command", trial_id=tid, method=trial.method,
                           target_deg=trial.target_deg, command_target_deg=command_deg,
                           t_cmd_mono=t_cmd)

            move_uuid: Optional[str] = None
            command_acks: list[Any] = []

            if trial.method == "A_GOTO":
                goto_duration_s = (
                    self.cfg.a_goto_duration_s
                    if trial.duration_s is None else trial.duration_s
                )
                move_uuid, status = self._run_goto(
                    command_rad, goto_duration_s, tid, "move",
                    kind="goto_result",
                )
                self._last_ack = {"uuid": move_uuid}
                command_acks.append({"uuid": move_uuid, "status": status})
                self._last_move_status = status
                self.capture.set_context(move_uuid=move_uuid, move_status=status)
                self.rec.event("goto_result", trial_id=tid, uuid=move_uuid, status=status)
                # only an authoritative move_completed proceeds; failed /
                # cancelled / timeout / unknown / no_uuid all abort
                if status != "completed":
                    self.aborted = {"reason": f"A_GOTO '{status}' (not an "
                                    f"authoritative completion)", "trial_id": tid,
                                    "phase": "move"}
                    raise Aborted(self.aborted["reason"])

            elif trial.method == "B_STEP":
                ack = self.client.set_body_target(command_rad)
                self._last_ack = ack
                command_acks.append(ack)
                self.capture.set_context(command_ack=ack)
                self.rec.event("set_target", trial_id=tid, target_deg=trial.target_deg,
                               command_target_deg=command_deg, ack=ack)
                if not _ack_ok(ack):
                    self.aborted = {"reason": f"set_target not accepted: {ack}",
                                    "trial_id": tid, "phase": "move"}
                    raise Aborted(self.aborted["reason"])

            elif trial.method == "B_STREAM":
                start_deg, _ = self._measured_start_deg(t_cmd)
                start_deg = trial.start_deg if start_deg is None else start_deg
                for step_rad in _stream_steps(start_deg, command_deg):
                    self._check(tid, "move")
                    ack = self.client.set_body_target(step_rad)
                    command_acks.append(ack)
                    self._last_ack = ack
                    self.capture.set_context(command_ack=ack, requested_target_rad=step_rad)
                    if not _ack_ok(ack):
                        self.aborted = {"reason": f"stream set_target not accepted: {ack}",
                                        "trial_id": tid, "phase": "move"}
                        raise Aborted(self.aborted["reason"])
                    time.sleep(1.0 / self.cfg.b_stream_hz)
                # unchanged final target
                ack = self.client.set_body_target(command_rad)
                command_acks.append(ack)
                self.capture.set_context(command_ack=ack, requested_target_rad=command_rad)
                self.rec.event("stream_done", trial_id=tid, n_steps=len(command_acks))

            # 4. hold the final target and keep sampling >= 2 s past stillness
            self.capture.set_context(phase="hold")
            self._sample_hold(tid, t_cmd)

            # 5. metrics
            ctx = TrialContext(
                trial_id=tid, method=trial.method, block=trial.block,
                family_key=trial.family_key, direction=trial.direction,
                start_deg=trial.start_deg, target_deg=trial.target_deg,
                occurrence=trial.occurrence, pair_id=trial.pair_id,
                t_cmd_mono=t_cmd, move_uuid=move_uuid,
                move_status=self._last_move_status, command_acks=command_acks,
                requested_target_deg=command_deg,
            )
            m = derive_trial_metrics(list(self._buf), ctx)
            m["family_label"] = trial.family_label
            m["commanded_duration_s"] = (
                self.cfg.a_goto_duration_s
                if trial.duration_s is None else trial.duration_s
            ) if trial.method == "A_GOTO" else None
            m["commanded_average_speed_dps"] = (
                trial.size_deg / m["commanded_duration_s"]
                if m.get("commanded_duration_s") else None
            )
            m["was_retry"] = is_retry
            m["retrigger_index"] = 1
            self.rec.add_trial(m)
            self.rec.event("trial_done", trial_id=tid, status=m["status"],
                           endpoint_error_at_still_deg=m.get("endpoint_error_at_still_deg"))

            # Repeated retriggers to the SAME target, issued back-to-back with
            # NO return-to-start goto in between (unlike the setup step
            # above). Exercises whether reissuing an identical goto after the
            # timed window closes gets the body measurably closer, since the
            # daemon's goto/play_move is a pure elapsed-time interpolation
            # with no sensor-based arrival check. Only armed when the trial
            # was built with n_repeats > 1 (currently: the 90 deg end-range
            # cells only); every other trial keeps its single attempt.
            if trial.method == "A_GOTO" and trial.n_repeats > 1:
                for rep in range(2, trial.n_repeats + 1):
                    self._check(tid, "retrigger")
                    rep_tid = f"{tid}_retrigger{rep}"
                    rep_t_cmd = time.monotonic()
                    measured_start, _spread = self._measured_start_deg(rep_t_cmd)
                    self.capture.set_context(
                        trial_id=rep_tid, phase="move",
                        requested_target_rad=command_rad,
                    )
                    self.rec.event("command", trial_id=rep_tid, method=trial.method,
                                   target_deg=trial.target_deg, t_cmd_mono=rep_t_cmd,
                                   retrigger_index=rep)
                    rep_uuid, rep_status = self._run_goto(
                        command_rad, self.cfg.a_goto_duration_s, rep_tid, "move",
                        kind="goto_result",
                    )
                    self._last_ack = {"uuid": rep_uuid}
                    self._last_move_status = rep_status
                    self.capture.set_context(move_uuid=rep_uuid, move_status=rep_status)
                    self.rec.event("goto_result", trial_id=rep_tid, uuid=rep_uuid,
                                   status=rep_status)
                    if rep_status != "completed":
                        self.aborted = {
                            "reason": f"A_GOTO retrigger {rep} '{rep_status}' "
                                      "(not an authoritative completion)",
                            "trial_id": rep_tid, "phase": "move",
                        }
                        raise Aborted(self.aborted["reason"])

                    self.capture.set_context(phase="hold")
                    self._sample_hold(rep_tid, rep_t_cmd)

                    rep_samples = [
                        row for row in self._buf
                        if isinstance(row.get("t_mono"), (int, float))
                        and row["t_mono"] >= rep_t_cmd - 1.0
                    ]
                    rep_ctx = TrialContext(
                        trial_id=rep_tid, method=trial.method, block=trial.block,
                        family_key=trial.family_key, direction=trial.direction,
                        start_deg=(trial.target_deg if measured_start is None
                                   else measured_start),
                        target_deg=trial.target_deg, occurrence=trial.occurrence,
                        pair_id=trial.pair_id, t_cmd_mono=rep_t_cmd,
                        move_uuid=rep_uuid, move_status=rep_status,
                        command_acks=[{"uuid": rep_uuid, "status": rep_status}],
                        requested_target_deg=command_deg,
                    )
                    rep_m = derive_trial_metrics(rep_samples, rep_ctx)
                    rep_m["family_label"] = (
                        trial.family_label + f" [retrigger {rep}/{trial.n_repeats}]"
                    )
                    rep_m["was_retry"] = False
                    rep_m["retrigger_index"] = rep
                    self.rec.add_trial(rep_m)
                    self.rec.event(
                        "trial_done", trial_id=rep_tid, status=rep_m["status"],
                        endpoint_error_at_still_deg=rep_m.get(
                            "endpoint_error_at_still_deg"),
                    )
                    self._announce(rep_m)

            return m
        finally:
            self._collecting = False
            self.capture.set_context(phase="idle", requested_target_rad=None)

    # -- speed / step-size profile (separate small battery) -------

    def _invalid_speed(self, trial: "TR.SpeedTrial", tid: str, code: str,
                        detail: str) -> dict[str, Any]:
        self.rec.event("trial_invalid", trial_id=tid, code=code, detail=detail)
        return {
            "trial_id": tid, "method": "SPEED_PROFILE", "block": "speed_profile",
            "family_key": f"speed|{trial.direction}|{trial.speed_label}|{trial.style}",
            "family_label": f"speed profile {trial.trial_id}", "direction": trial.direction,
            "occurrence": 1, "pair_id": trial.trial_id,
            "intended_start_deg": 0.0, "intended_target_deg": trial.target_deg,
            "status": code, "detail": detail, "start_valid": False,
            "telemetry_complete": False, "settled": False,
        }

    def run_speed_trial(self, trial: "TR.SpeedTrial") -> dict[str, Any]:
        """0 -> +-90 deg at one (speed, style) condition. Records one row per
        leg (1 for "single", 9 for "stepped") so the per-leg endpoint error
        can be fit against commanded angle and against speed afterwards.
        """
        tid = trial.trial_id
        family_key = f"speed|{trial.direction}|{trial.speed_label}|{trial.style}"
        self.rec.event(
            "trial_start", trial_id=tid, method="SPEED_PROFILE", block="speed_profile",
            start_deg=0.0, target_deg=trial.target_deg, occurrence=1, retry=False,
        )
        self._last_ack = None
        self._last_move_status = None
        self.capture.clear_command()
        self.capture.set_context(
            trial_id=tid, block="speed_profile", family_key=family_key,
            method="SPEED_PROFILE", direction=trial.direction, occurrence=1,
            pair_id=tid, phase="setup",
        )
        self._buf = []
        self._collecting = True
        leg_m: dict[str, Any] = {}
        try:
            # 1. setup move back to 0 deg (canonical head/body), same as every
            # other trial in this file -- each of the 8 conditions starts clean.
            setup_dur = max(self.cfg.setup_min_s, min(self.cfg.setup_max_s, 0.8))
            uuid, status = self._run_goto(0.0, setup_dur, tid, "setup", kind="setup_goto")
            self.rec.event("setup_goto", trial_id=tid, target_deg=0.0, uuid=uuid, status=status)
            if status != "completed":
                self.aborted = {"reason": f"setup goto '{status}' (not an "
                                f"authoritative completion)", "trial_id": tid, "phase": "setup"}
                raise Aborted(self.aborted["reason"])
            self._check(tid, "setup")

            self.capture.set_context(phase="settle", move_uuid=None, move_status=None,
                                      requested_target_rad=None)
            still = self._wait_still(tid, "settle", self.cfg.settle_timeout_s)
            if not still:
                return self._invalid_speed(trial, tid, "settle_timeout",
                                           "body did not settle before the measured move")

            # 2. issue the leg(s): one 90 deg goto, or nine 10 deg gotos fired
            # back-to-back with NO return-to-zero in between (unlike the setup
            # step above) -- the point is to see the same total nominal travel
            # done in one shot vs in small chunks, at matched average speed.
            leg_targets = trial.leg_targets()
            leg_duration = trial.leg_duration_s()
            prev_leg_target = 0.0
            for leg_i, leg_target in enumerate(leg_targets, start=1):
                self._check(tid, "move")
                leg_t_cmd = time.monotonic()
                self.capture.set_context(phase="move",
                                         requested_target_rad=math.radians(leg_target))
                self.rec.event("command", trial_id=tid, method="SPEED_PROFILE",
                               target_deg=leg_target, t_cmd_mono=leg_t_cmd,
                               leg_index=leg_i, n_legs=len(leg_targets),
                               leg_duration_s=leg_duration)
                leg_uuid, leg_status = self._run_goto(
                    math.radians(leg_target), leg_duration, tid, "move", kind="goto_result",
                )
                self._last_ack = {"uuid": leg_uuid}
                self._last_move_status = leg_status
                self.capture.set_context(move_uuid=leg_uuid, move_status=leg_status)
                self.rec.event("goto_result", trial_id=tid, uuid=leg_uuid,
                               status=leg_status, leg_index=leg_i)
                if leg_status != "completed":
                    self.aborted = {
                        "reason": f"SPEED_PROFILE leg {leg_i}/{len(leg_targets)} "
                                  f"'{leg_status}' (not an authoritative completion)",
                        "trial_id": tid, "phase": "move",
                    }
                    raise Aborted(self.aborted["reason"])

                is_last_leg = leg_i == len(leg_targets)
                if is_last_leg:
                    self.capture.set_context(phase="hold")
                    self._sample_hold(tid, leg_t_cmd)
                else:
                    # interior legs: no multi-second hold (that would defeat
                    # the point of "back-to-back"), just enough for a clean
                    # per-leg position sample before the next command.
                    time.sleep(0.05)

                leg_samples = [
                    row for row in self._buf
                    if isinstance(row.get("t_mono"), (int, float))
                    and row["t_mono"] >= leg_t_cmd - 1.0
                ]
                leg_tid = f"{tid}_leg{leg_i}"
                leg_ctx = TrialContext(
                    trial_id=leg_tid, method="SPEED_PROFILE", block="speed_profile",
                    family_key=family_key, direction=trial.direction,
                    start_deg=prev_leg_target, target_deg=leg_target, occurrence=1,
                    pair_id=tid, t_cmd_mono=leg_t_cmd, move_uuid=leg_uuid,
                    move_status=leg_status,
                    command_acks=[{"uuid": leg_uuid, "status": leg_status}],
                    requested_target_deg=leg_target,
                )
                leg_m = derive_trial_metrics(leg_samples, leg_ctx)
                leg_m["speed_label"] = trial.speed_label
                leg_m["style"] = trial.style
                leg_m["leg_index"] = leg_i
                leg_m["n_legs"] = len(leg_targets)
                leg_m["leg_duration_s"] = leg_duration
                leg_m["seconds_per_deg"] = trial.seconds_per_deg
                leg_m["family_label"] = (
                    f"speed profile {trial.direction} {trial.speed_label} "
                    f"{trial.style} leg {leg_i}/{len(leg_targets)} -> {leg_target:+.0f} deg"
                )
                self.rec.add_trial(leg_m)
                self.rec.event("trial_done", trial_id=leg_tid, status=leg_m["status"],
                               endpoint_error_at_still_deg=leg_m.get("endpoint_error_at_still_deg"))
                if is_last_leg:
                    self._announce(leg_m)
                prev_leg_target = leg_target

            return leg_m
        finally:
            self._collecting = False
            self.capture.set_context(phase="idle", requested_target_rad=None)

    # -- connectivity-loss recovery (speed-profile battery only) -----
    #
    # 2026-09-11: a single missed HTTP poll (motor_control_mode read timeout)
    # ended a 40-trial battery after 33 trials, even though the daemon came
    # back seconds later. The fix is NOT to weaken the live safety gate
    # (`AbortMonitor`/`check_abort` stay exactly as strict as before, so a
    # REAL physical safety trip -- body yaw out of bounds, unsafe head pose,
    # a failed/cancelled move -- still hard-aborts immediately). Instead,
    # when the abort reason is specifically one that means "we lost the
    # connection / couldn't confirm a read", we pause, fully reconnect (REST
    # + the authoritative move-updates stream + state telemetry), re-run the
    # exact same precondition gate used at startup, and only resume once
    # that gate genuinely passes again. If the daemon actually rebooted, the
    # gate will correctly fail (motors no longer 'enabled') and this falls
    # back to the normal full-abort + cleanup + operator-sleep flow.

    @staticmethod
    def _looks_like_connectivity_loss(reason: str) -> bool:
        r = (reason or "").lower()
        if "move-updates stream unavailable" in r:
            return True
        if "motor_control_mode" in r and "'unknown'" in r:
            return True
        if "telemetry stale" in r or "no state telemetry" in r:
            return True
        if "not an authoritative completion" in r and (
            "'timeout'" in r or "'unknown'" in r or "'no_uuid'" in r
        ):
            return True
        return False

    def _reconnect(self, *, tries: int = 3, backoff_s: float = 5.0) -> bool:
        for attempt in range(1, tries + 1):
            print(c(f"  reconnect attempt {attempt}/{tries}...", YELLOW))
            try:
                self.client.close()
            except Exception:  # noqa: BLE001
                pass
            try:
                self.capture.stop()
            except Exception:  # noqa: BLE001
                pass
            try:
                self.client = build_client(self.cfg)
                self.client.connect()
                self.client.wait_ready(timeout=10.0)

                self.capture = build_capture(self.cfg, self.capture.samples_path)
                self._prev_on_row = getattr(self.capture, "_on_row", None)
                try:
                    self.capture._on_row = self._on_row  # type: ignore[attr-defined]
                except Exception:  # noqa: BLE001
                    pass
                self.capture.start()
                time.sleep(0.5)
                if self.capture.latest() is None:
                    raise RuntimeError("no state telemetry after reconnect")

                self.monitor = AbortMonitor(
                    self.client, self.capture,
                    AbortConfig(body_yaw_abort_deg=self.cfg.body_yaw_abort_deg),
                )
                ok, _state = verify_measurement_preconditions(self.client)
                if ok:
                    self.rec.event("reconnected", attempt=attempt)
                    return True
                print(c("  reconnected, but preconditions no longer hold "
                        "(motors likely need re-waking) -- not resuming "
                        "automatically.", RED))
                return False
            except Exception as e:  # noqa: BLE001
                print(c(f"  reconnect attempt {attempt}/{tries} failed: {e}", RED))
                if attempt < tries:
                    time.sleep(backoff_s)
        return False

    def run_speed_profile(self, trials: list["TR.SpeedTrial"]) -> None:
        banner("Speed / step-size profile -- 0 -> +-90 deg, 2 speeds x 2 "
               "styles x 2 sides", CYAN)
        print(c("  8 conditions: single 90 deg goto vs nine 10 deg gotos back-"
                "to-back, at a 'fast' (4.5s/90deg) and a 'slow' (13.5s/90deg) "
                "matched average pace, each side.", DIM))
        print()
        if not self.cfg.dry_run:
            if not ask_yes_no(c("  Start the speed-profile battery? (8 conditions, "
                                "the mechanism has had a rest)", BOLD), True):
                self.operator_notes.append("operator skipped block 'speed_profile'")
                self.rec.event("block_skipped", block="speed_profile")
                return
        self.rec.event("block_start", block="speed_profile", n_trials=len(trials))
        for trial in trials:
            while True:
                try:
                    m = self.run_speed_trial(trial)
                except Aborted as e:
                    reason = str(e)
                    if (self._reconnect_budget > 0
                            and self._looks_like_connectivity_loss(reason)):
                        self._reconnect_budget -= 1
                        self.rec.event("connectivity_lost", trial_id=trial.trial_id,
                                       reason=reason,
                                       reconnect_budget_left=self._reconnect_budget)
                        print(c(f"\n  {trial.trial_id}: lost connectivity ({reason}) "
                                f"-- pausing to reconnect "
                                f"({self._reconnect_budget} retry budget left "
                                f"after this)...", YELLOW))
                        self.operator_notes.append(
                            f"{trial.trial_id}: connectivity lost ({reason}); "
                            f"reconnect attempted"
                        )
                        if self._reconnect():
                            print(c(f"  reconnected -- retrying {trial.trial_id}.", GREEN))
                            self.aborted = None
                            continue
                        print(c("  could not reconnect -- stopping the battery "
                                "here. Everything measured so far is already "
                                "saved.", RED))
                    raise
                break
            if m.get("status") not in ("ok",):
                self.operator_notes.append(
                    f"{trial.trial_id}: leg ended '{m.get('status')}' -- evidence preserved"
                )
        self.rec.event("block_done", block="speed_profile")

    def _invalid(self, trial: TR.Trial, code: str, detail: str) -> dict[str, Any]:
        self.rec.event("trial_invalid", trial_id=trial.trial_id, code=code, detail=detail)
        return {
            "trial_id": trial.trial_id, "method": trial.method, "block": trial.block,
            "family_key": trial.family_key, "family_label": trial.family_label,
            "direction": trial.direction, "occurrence": trial.occurrence,
            "pair_id": trial.pair_id, "intended_start_deg": trial.start_deg,
            "intended_target_deg": trial.target_deg,
            "status": code, "detail": detail, "start_valid": False,
            "telemetry_complete": False, "settled": False,
        }

    def _sample_hold(self, trial_id: str, t_cmd: float) -> None:
        # `t_still` must mark the start of a CONTINUOUS still window: a slow
        # move can pass through a brief near-zero-velocity moment mid-creep
        # (e.g. the 13.5s/90deg slow profile), which used to latch stillness
        # once and then wait out hold_after_still_s regardless of what the
        # body did next -- reporting "settled" while it kept drifting for
        # seconds afterward. Any observed motion now resets the latch.
        t_still: Optional[float] = None
        deadline = t_cmd + self.cfg.hold_hard_max_s
        while time.monotonic() < deadline:
            self._check(trial_id, "hold")
            now = time.monotonic()
            still_now = self._is_still() and now > t_cmd + 0.3
            if still_now:
                if t_still is None:
                    t_still = now
                    self.rec.event("stillness", trial_id=trial_id,
                                   t_after_cmd_s=round(t_still - t_cmd, 3))
                elif now - t_still >= self.cfg.hold_after_still_s:
                    return
            elif t_still is not None:
                self.rec.event("stillness_lost", trial_id=trial_id,
                               t_after_cmd_s=round(now - t_cmd, 3))
                t_still = None
            time.sleep(0.03)
        self.rec.event("hold_timeout", trial_id=trial_id,
                       reached_stillness=t_still is not None)

    # -- one block --------------------------------------------

    def run_block(self, block: TR.Block) -> None:
        banner(block.title, CYAN)
        for line in TR.block_preview(block)[2:]:
            print("  " + line if line else "")
        print()
        if not self.cfg.dry_run and not self.cfg.calibration_profile:
            if not ask_yes_no(c("  Start this block? (the mechanism has had a rest)", BOLD), True):
                self.operator_notes.append(f"operator skipped block '{block.name}'")
                self.rec.event("block_skipped", block=block.name)
                return
        self.rec.event("block_start", block=block.name, n_trials=len(block.trials))

        invalid: list[TR.Trial] = []
        for pair in block.pairs:
            for trial in pair.trials:
                m = self.run_trial(trial)
                self._announce(m)
                if m.get("status") not in ("ok",):
                    invalid.append(trial)

        # at most ONE retry per invalid cell, at the end of its block
        for trial in invalid:
            if self.cfg.dry_run or ask_yes_no(
                f"  Retry the one invalid cell {trial.trial_id} once?", True
            ):
                self.rec.event("retry", trial_id=trial.trial_id)
                m = self.run_trial(trial, is_retry=True)
                self._announce(m)
                if m.get("status") not in ("ok",):
                    self.operator_notes.append(
                        f"{trial.trial_id}: still invalid after one retry "
                        f"({m.get('status')}) — evidence preserved, not repeated further"
                    )
        self.rec.event("block_done", block=block.name)

    def _announce(self, m: dict[str, Any]) -> None:
        ee = m.get("endpoint_error_at_still_deg")
        st = m.get("status")
        col = GREEN if st == "ok" else YELLOW
        extra = "" if ee is None else f"  endpoint err {ee:+.2f} deg"
        print(c(f"    {m['trial_id']:<26} {st}{extra}", col))

    # -- cleanup ---------------------------------------------

    def cleanup(self) -> dict[str, Any]:
        try:
            res = safe_return_to_zero(
                self.client, dry_run=self.cfg.dry_run,
                confirm_timeout_s=getattr(self.cfg, "confirm_timeout_s", None),
            )
        except Exception as e:  # noqa: BLE001
            res = {"error": str(e), "cleanup_failed": True}
        self.rec.event("cleanup", **{k: v for k, v in res.items()
                                     if not isinstance(v, (dict, list))})
        return res


# --------------------------------------------------------------------------
# small pure helpers
# --------------------------------------------------------------------------

def _ack_ok(ack: Any) -> bool:
    if isinstance(ack, dict):
        return str(ack.get("status", "")).lower() in ("ok", "started", "accepted", "")
    return ack is not None


CANARY_TARGET_DEG = 10.0


def canary_trial(method: str, direction: str) -> TR.Trial:
    """One fixed ``0 -> +-10 deg`` movement for a single staged canary run."""
    if method not in TR.METHODS:
        raise ValueError(f"canary method must be one of {TR.METHODS}, got {method!r}")
    if direction not in ("pos", "neg"):
        raise ValueError(f"canary direction must be 'pos' or 'neg', got {direction!r}")
    sign = 1.0 if direction == "pos" else -1.0
    tgt = sign * CANARY_TARGET_DEG
    return TR.Trial(
        trial_id=f"canary_{method}_{direction}",
        block="canary", family_key=f"canary|{direction}|{method}",
        family_label=f"canary 0 -> {direction} {CANARY_TARGET_DEG:.0f} deg ({method})",
        direction=direction, method=method,
        start_deg=0.0, target_deg=tgt, size_deg=CANARY_TARGET_DEG,
        occurrence=1, pair_id=f"canary_{direction}",
        order_in_pair=1, n_methods_in_pair=1,
    )


def _speed_profile_planned_legs(speed_trials: list[Any]) -> list[Any]:
    """Bookkeeping shims (trial_id/family_key/pair_id/target_deg) for every
    leg the speed-profile battery will command, so Recorder.finish() can
    match planned vs measured the same way it does for every other mode.
    """
    from dataclasses import dataclass as _dc

    @_dc(frozen=True)
    class _PlannedLeg:
        trial_id: str
        family_key: str
        pair_id: str
        target_deg: float

    out: list[Any] = []
    for t in speed_trials:
        fam = f"speed|{t.direction}|{t.speed_label}|{t.style}"
        for i, leg_target in enumerate(t.leg_targets(), start=1):
            out.append(_PlannedLeg(f"{t.trial_id}_leg{i}", fam, t.trial_id, leg_target))
    return out


def _speed_profile_proof_trials() -> list[TR.Trial]:
    """Kinematics-proof scope for --speed-profile: the continuous +-90 deg
    A_GOTO sweep on each side is a superset of every point any "stepped"
    9x10 deg sub-trajectory would also pass through, so proving the two
    full sweeps proves every planned command in the battery.
    """
    out = []
    for direction, target in (("pos", 90.0), ("neg", -90.0)):
        out.append(TR.Trial(
            trial_id=f"speed_profile_proof_{direction}", block="speed_profile",
            family_key=f"speed_profile_proof|{direction}",
            family_label=f"speed profile proof 0 -> {direction} 90 deg",
            direction=direction, method="A_GOTO", start_deg=0.0, target_deg=target,
            size_deg=90.0, occurrence=1, pair_id=f"speed_profile_proof_{direction}",
            order_in_pair=1, n_methods_in_pair=1,
        ))
    return out


def verify_planned_trajectories_or_fail(
    dry_run: bool, trials: Optional[list[TR.Trial]] = None
) -> tuple[bool, dict[str, Any]]:
    """Offline proof (same ``AnalyticalKinematics`` as the robot) that every
    planned command — setup / measured / streamed step / hold / return, at
    intermediate ``goto`` points too — keeps post-IK joint 0 == commanded body
    yaw and joints 1..6 at their neutral values. Hard requirement before any
    movement.
    """
    from mdiag.kinematics_check import (
        KinematicsUnavailable,
        verify_matrix_trajectories,
    )

    try:
        res = verify_matrix_trajectories(trials=trials)
    except KinematicsUnavailable as e:
        info = {"ok": False, "unavailable": str(e)}
        if dry_run:
            print(c(f"  kinematics proof SKIPPED (reachy_mini unavailable): {e}",
                    YELLOW))
            return True, info
        print(c(f"  cannot prove the planned trajectory is head-safe ({e}) — "
                f"install reachy_mini on this machine. Refusing to move.", RED))
        return False, info
    if res["ok"]:
        print(c(f"  kinematics proof OK: {res['n_trajectory_points']} planned "
                f"trajectory points, worst Stewart drift "
                f"{res['worst_stewart_dev_deg']:.4f} deg, worst joint-0 error "
                f"{res['worst_joint0_err_deg']:.4f} deg.", GREEN))
        return True, res
    print(c(f"  KINEMATICS PROOF FAILED: {res['n_violations']} planned command(s) "
            f"would move the Stewart platform off neutral — refusing to move.", RED))
    for v in res["violations"][:5]:
        print(c(f"    {v}", RED))
    return False, res


def _stream_steps(start_deg: float, target_deg: float) -> list[float]:
    """1 deg absolute-target steps from start toward target (radians)."""
    step = 1.0 if target_deg >= start_deg else -1.0
    out: list[float] = []
    v = start_deg
    n = int(abs(target_deg - start_deg))
    for _ in range(n):
        v += step
        out.append(math.radians(v))
    if not out or abs(out[-1] - math.radians(target_deg)) > 1e-9:
        out.append(math.radians(target_deg))
    return out


# --------------------------------------------------------------------------
# pid / identity
# --------------------------------------------------------------------------

def read_pid_config(client: Any, hw_config_path: Optional[str]) -> dict[str, Any]:
    info: dict[str, Any] = {
        "active_pid": "unavailable_in_pre_capture_probe",
        "active_pid_evidence": (
            "When the read-only movement-diagnostics layer is active, observed "
            "control-table gains are persisted after capture starts under "
            "summary.capture.motor_configurations and motor_configurations.json."
        ),
    }
    try:
        ks = client.kinematics_info()
        info["kinematics"] = ks.get("info", ks)
    except Exception as e:  # noqa: BLE001
        info["kinematics_error"] = str(e)
    if hw_config_path and os.path.isfile(hw_config_path):
        try:
            with open(hw_config_path) as f:
                raw = f.read()
            info["configured_pid_source"] = {
                "path": os.path.abspath(hw_config_path),
                "raw_first_4kb": raw[:4096],
                "note": (
                    "from the operator-supplied config file; NOT proven to be the "
                    "PID currently active on the motor controller"
                ),
            }
        except Exception as e:  # noqa: BLE001
            info["configured_pid_error"] = str(e)
    else:
        info["reason"] = (
            "This pre-capture REST/config probe does not read the active motor PID. "
            "The packaged default is deliberately NOT assumed and this process "
            "never opens the serial device. Pass --hardware-config <path> to record "
            "configured (not proven active) values; the diagnostic layer's later "
            "read-only capture is the authoritative active-value evidence."
        )
    return info


def daemon_identity(client: Any) -> dict[str, Any]:
    out: dict[str, Any] = {}
    try:
        ds = client.daemon_status_rest()
        out["version"] = ds.get("version")
        out["robot_name"] = ds.get("robot_name")
        out["camera_specs_name"] = ds.get("camera_specs_name")
        out["state"] = ds.get("state")
        out["backend_status"] = ds.get("backend_status")
    except Exception as e:  # noqa: BLE001
        out["error"] = str(e)
    return out


# --------------------------------------------------------------------------
# runner
# --------------------------------------------------------------------------

def build_client(cfg: RunConfig) -> Any:
    if cfg.dry_run:
        from mdiag.fake import FakeMovementClient, SimState

        cfg._sim = SimState()  # type: ignore[attr-defined]
        return FakeMovementClient(cfg._sim)  # type: ignore[attr-defined]
    from mdiag.client import MovementClient

    return MovementClient(cfg.host, cfg.port)


def build_capture(cfg: RunConfig, samples_path: str) -> Any:
    if cfg.dry_run:
        from mdiag.fake import FakeCapture

        return FakeCapture(cfg._sim, samples_path)  # type: ignore[attr-defined]
    return TargetChainCapture(cfg.host, cfg.port, samples_path)


def preflight(client: Any) -> int:
    banner("Preflight — read only, nothing moves", CYAN)
    ident = daemon_identity(client)
    print(f"  daemon version : {ident.get('version')}")
    print(f"  robot name     : {ident.get('robot_name')}")
    bs = ident.get("backend_status") or {}
    print(f"  motor mode     : {c(str(bs.get('motor_control_mode')), BOLD)}")
    try:
        print(f"  present body yaw: {client.present_body_yaw()} rad")
    except Exception as e:  # noqa: BLE001
        print(c(f"  body yaw read error: {e}", RED))
    ua = getattr(client, "updates_available", False)
    print(f"  move-updates    : {c('connected' if ua else 'UNAVAILABLE', BOLD)}"
          + ("" if ua else c(f"  ({getattr(client, 'updates_error', '')}) — "
                             "a real run would refuse to move", RED)))
    try:
        ins = client.read_instrumented_field("automatic_body_yaw_enabled", timeout_s=3.0)
        if ins["present"]:
            print(f"  instrument shim : automatic_body_yaw_enabled = {ins['value']} "
                  f"(present on the state stream)")
        else:
            print(c("  instrument shim : automatic_body_yaw_enabled MISSING — "
                    "install instrument/ (a real run would refuse to move)", RED))
    except Exception as e:  # noqa: BLE001
        print(c(f"  instrument shim : could not read the state stream ({e})", RED))
    print(f"  kinematics      : {read_pid_config(client, None).get('kinematics')}")
    ms = TR.matrix_summary()
    print(f"  matrix          : {ms['n_trials']} measured moves in {ms['n_pairs']} "
          f"start/target pairs, 3 blocks")
    print()
    ok_kin, _kin = verify_planned_trajectories_or_fail(dry_run=False)
    if not ok_kin:
        print(c("\n  Preflight FAILED the offline kinematics proof.", RED))
        return 1
    print(c("\n  Preflight OK. Nothing was moved.", GREEN))
    return 0


def run(cfg: RunConfig) -> int:
    os.makedirs(cfg.results_dir, exist_ok=True)
    banner("Reachy Mini — body-movement convergence diagnostic", CYAN)
    if cfg.dry_run:
        print(c("  DRY RUN: fake daemon, no robot. Files are still written.", YELLOW))
    print(f"  daemon {cfg.host}:{cfg.port}")

    client = build_client(cfg)
    tries = 1 if cfg.dry_run else 5
    for attempt in range(1, tries + 1):
        try:
            client.connect()
            client.wait_ready(timeout=10.0)
            break
        except Exception as e:  # noqa: BLE001
            try:
                client.close()
            except Exception:  # noqa: BLE001
                pass
            if attempt == tries:
                print(c(f"  could not connect after {tries} tries: {e}", RED))
                return 2
            print(c(f"  connect {attempt}/{tries} failed, retrying in 5s...", YELLOW))
            client = build_client(cfg)
            time.sleep(5)

    if getattr(cfg, "_preflight", False):
        try:
            return preflight(client)
        finally:
            client.close()

    # staged execution — the 54-trial matrix is never the default / first run.
    if (not cfg.canary and not cfg.run_matrix and not cfg.end_range
            and not cfg.speed_profile and not cfg.calibration_profile
            and not cfg.command_response_profile and not cfg.hysteresis_profile
            and not cfg.hysteresis_outer_profile and not cfg.blindspot_profile):
        print(c("\n  Nothing to run. Choose a mode:\n"
                "    --canary METHOD:DIR   straighten the head at body 0, then "
                "measure one 0 -> +-10 deg movement\n"
                "    --matrix              the full 54-trial comparison (only "
                "after all six canaries were physically reviewed safe)\n"
                "    --end-range           isolated slow 0 -> +-70/80/90 deg "
                "capability profile\n"
                "    --speed-profile       0 -> +-90 deg, 2 speeds x 2 step "
                "styles (8 conditions)\n"
                "    --calibration-profile centred slow 0 -> +-10,20,...,100 "
                "deg sweep\n"
                "    --command-response-profile 18 A-gotos varying origin, "
                "distance and velocity\n"
                "    --preflight           read-only check, nothing moves", YELLOW))
        client.close()
        return 2

    the_canary: Optional[TR.Trial] = canary_trial(*cfg.canary) if cfg.canary else None
    speed_trials: list[Any] = []
    if cfg.end_range:
        mode = "end_range"
        blocks = TR.build_end_range_blocks()
        planned_for_finish = TR.build_end_range_matrix()
    elif cfg.calibration_profile:
        mode = "calibration_profile"
        blocks = TR.build_calibration_blocks()
        planned_for_finish = TR.build_calibration_matrix()
    elif cfg.speed_profile:
        mode = "speed_profile"
        blocks = []
        speed_trials = TR.build_speed_profile_blocks()
        planned_for_finish = _speed_profile_planned_legs(speed_trials)
    elif cfg.command_response_profile:
        mode = "command_response_profile"
        blocks = TR.build_command_response_blocks()
        planned_for_finish = TR.build_command_response_matrix()
    elif cfg.hysteresis_profile:
        mode = "hysteresis_profile"
        blocks = TR.build_hysteresis_blocks()
        planned_for_finish = TR.build_hysteresis_matrix()
    elif cfg.hysteresis_outer_profile:
        mode = "hysteresis_outer_profile"
        blocks = TR.build_hysteresis_outer_blocks()
        planned_for_finish = TR.build_hysteresis_outer_matrix()
    elif cfg.blindspot_profile:
        mode = "blindspot_profile"
        blocks = TR.build_blindspot_blocks()
        planned_for_finish = TR.build_blindspot_matrix()
    elif the_canary is not None:
        mode = "canary"
        blocks = []
        planned_for_finish = [the_canary]
    else:
        mode = "matrix"
        blocks = TR.build_blocks()
        planned_for_finish = TR.build_matrix()
    if cfg.only_blocks and not cfg.end_range:
        blocks = [b for b in blocks if b.name in cfg.only_blocks]

    # Preserve the legacy canary/matrix proof scope; the end-range and
    # speed-profile modes each supply their own proof trials (speed-profile
    # proves the full +-90 deg continuous sweep, which is a superset of any
    # chunked/stepped sub-trajectory within it).
    if (cfg.end_range or cfg.calibration_profile or cfg.command_response_profile
            or cfg.hysteresis_profile or cfg.hysteresis_outer_profile
            or cfg.blindspot_profile):
        proof_trials = planned_for_finish
    elif cfg.speed_profile:
        proof_trials = _speed_profile_proof_trials()
    else:
        proof_trials = None
    ok_kin, kin_evidence = verify_planned_trajectories_or_fail(
        dry_run=cfg.dry_run, trials=proof_trials
    )
    if not ok_kin:
        client.close()
        return 2

    recorder = Recorder(cfg.results_dir, cfg.as_dict())
    print(c(f"  session dir: {recorder.dir}", GREEN))
    samples_path = recorder.samples_path
    capture = build_capture(cfg, samples_path)

    # Keep the legacy matrix manifest unchanged for canary/filtered matrix
    # runs.  Only the explicitly separate end-range mode has a different
    # planned-matrix description.
    if (cfg.end_range or cfg.calibration_profile or cfg.command_response_profile
            or cfg.hysteresis_profile or cfg.hysteresis_outer_profile
            or cfg.blindspot_profile):
        planned_summary = TR.matrix_summary(blocks)
    elif cfg.speed_profile:
        planned_summary = {
            "blocks": [{"name": "speed_profile",
                        "title": "Speed / step-size profile -- 0 -> +-90 deg, "
                                 "2 speeds x 2 styles x 2 sides",
                        "n_pairs": len(speed_trials),
                        "n_trials": len(planned_for_finish)}],
            "n_trials": len(planned_for_finish), "n_pairs": len(speed_trials),
        }
    else:
        planned_summary = TR.matrix_summary()
    recorder.set_manifest(
        mode=mode,
        canary=list(cfg.canary) if cfg.canary else None,
        kinematics_proof=kin_evidence,
        daemon_identity=daemon_identity(client),
        pid_config=read_pid_config(client, cfg.hardware_config_path),
        planned_matrix=planned_summary,
        blocks_selected=([] if the_canary is not None else [b.name for b in blocks]),
    )

    sess: Optional[DiagnosticSession] = None
    cleanup_res: Optional[dict[str, Any]] = None
    initial_state: dict[str, Any] = {}
    robot_awake = False        # wake confirmed -> EVERY later exit runs cleanup
    started_measuring = False
    preflight_abort: Optional[dict[str, Any]] = None
    rc = 0
    try:
        if not wake_sequence(client, assume_yes=cfg.dry_run):
            print(c("  wake not confirmed — aborting, nothing moved further.", RED))
            preflight_abort = {"reason": "wake not confirmed"}
            rc = 1
            return rc
        robot_awake = True

        ok, initial_state = verify_measurement_preconditions(client)
        recorder.set_manifest(initial_state=initial_state)
        if not ok:
            preflight_abort = {"reason": "measurement preconditions not met"}
            rc = 1
            return rc

        capture.start()
        time.sleep(0.5)
        if capture.latest() is None:
            print(c("  no state samples from the daemon — aborting before any move.", RED))
            preflight_abort = {"reason": "no state telemetry at start"}
            rc = 1
            return rc

        sess = DiagnosticSession(cfg, client, capture, recorder)
        started_measuring = True

        print(c("\n  Ctrl-C at any time interrupts safely: the current move is "
                "stopped, the body is held, then eased back to zero.\n", DIM))

        if the_canary is not None:
            banner(f"Canary — straighten head, then measure: {the_canary.family_label}", CYAN)
            print(c("  First command canonical head/body neutral and wait; then "
                    "measure one body movement. Return, sleep and write results.\n",
                    DIM))
            m = sess.run_trial(the_canary)
            sess._announce(m)
        elif cfg.speed_profile:
            sess.run_speed_profile(speed_trials)
        else:
            for block in blocks:
                sess.run_block(block)
                if sess.aborted:
                    break
                if (not cfg.dry_run and not cfg.calibration_profile
                        and block is not blocks[-1]):
                    press_enter(c("  Block done. Let the mechanism rest, then press "
                                  "Enter for the next block (or Ctrl-C to stop "
                                  "here)...", BOLD))

    except Aborted as e:
        print(c(f"\n  ABORTED: {e.reason}", RED))
        if sess and not sess.aborted:
            sess.aborted = {"reason": e.reason, "trial_id": None, "phase": None}
    except EOFError:
        print(c("\n  no console input available — aborting safely.", RED))
        if sess and not sess.aborted:
            sess.aborted = {"reason": "no console input", "trial_id": None, "phase": None}
    except KeyboardInterrupt:
        print(c("\n  Interrupted (Ctrl-C).", RED))
        if sess and not sess.aborted:
            sess.aborted = {"reason": "KeyboardInterrupt", "trial_id": None, "phase": None}
    finally:
        # Defect 4: once the robot is awake, EVERY exit path (including a
        # failure in preconditions, capture startup or initial telemetry
        # validation) runs the safe cleanup + sleep lifecycle.
        if robot_awake:
            try:
                cleanup_res = sess.cleanup() if sess is not None else \
                    safe_return_to_zero(client, dry_run=cfg.dry_run,
                                        confirm_timeout_s=cfg.confirm_timeout_s)
            except Exception as e:  # noqa: BLE001
                cleanup_res = {"error": str(e), "cleanup_failed": True}
        try:
            capture.stop()
        except Exception:  # noqa: BLE001
            pass
        if robot_awake:
            sleep_prompt(client, cleanup_res, dry_run=cfg.dry_run)

        capture_stats = {
            "n_rows": getattr(capture, "n_rows", 0),
            "n_parse_errors": getattr(capture, "n_parse_errors", 0),
            "n_recv_errors": getattr(capture, "n_recv_errors", 0),
            "target_fields_ever_present": getattr(capture, "target_fields_ever_present", False),
            "motor_configurations": dict(
                getattr(capture, "motor_configurations", {})
            ),
        }
        summary = recorder.finish(
            matrix=planned_for_finish,
            abort=(sess.aborted if sess else preflight_abort),
            cleanup=cleanup_res,
            operator_notes=(sess.operator_notes if sess else []),
            capture_stats=capture_stats,
            preconditions=initial_state,
        )
        client.close()

    cleanup_failed = bool(cleanup_res and cleanup_res.get("cleanup_failed"))
    aborted = bool(sess and sess.aborted)
    if cleanup_failed:
        banner("Session complete — CLEANUP UNCONFIRMED", RED)
    else:
        banner("Session complete" if not aborted else "Session complete — ABORTED",
               GREEN if not aborted else RED)
    print(f"  measured {summary['n_measured_trials']} / {summary['n_planned_trials']} trials")
    if summary["missing_trials"]:
        print(c(f"  missing (never attempted): {len(summary['missing_trials'])}", YELLOW))
    if cleanup_failed:
        print(c("  the body-to-centre return was NOT confirmed — the robot was "
                "left stopped, not slept. Verify / recentre it by hand.", RED))
    if not capture_stats["target_fields_ever_present"]:
        print(c("  NOTE: daemon build did not expose target_body_yaw / "
                "target_head_joints — those chain fields are null "
                "(see instrument/).", YELLOW))
    print(f"  summary : {recorder.summary_md_path}")
    print(f"  csv     : {recorder.summary_csv_path}")
    if cleanup_failed:
        return 3
    return 0 if not aborted else 130


def parse_args(argv: Optional[list[str]] = None) -> RunConfig:
    p = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    p.add_argument("--host", default="reachy-mini.local")
    p.add_argument("--port", type=int, default=8000)
    p.add_argument("--dry-run", action="store_true",
                   help="rehearse with a fake daemon, no robot")
    p.add_argument("--preflight", action="store_true",
                   help="connect, report status, exit — nothing moves")
    p.add_argument(
        "--results-dir",
        default=_default_results_dir("REACHY_BODY_MOVEMENT_RESULTS_DIR", "body_movement"),
    )
    p.add_argument("--canary", default=None, metavar="METHOD:DIR",
                   help="straighten the head at body 0, then run one measured "
                        "movement and stop: METHOD is "
                        "A_GOTO|B_STEP|B_STREAM, DIR is pos|neg. Fixed 0 -> +-10 "
                        "deg. This is the only sanctioned first robot run.")
    p.add_argument("--matrix", action="store_true",
                   help="run the full 54-trial comparison matrix (only after all "
                        "six canaries have been physically reviewed as safe)")
    p.add_argument("--end-range", action="store_true",
                   help="run the separate slow 12-trial body capability profile: "
                        "0 -> +-70/80/90 deg, twice per side")
    p.add_argument("--speed-profile", action="store_true",
                   help="run the separate 0 -> +-90 deg speed/step battery: "
                        "2 speeds x 2 step styles x 2 sides (8 conditions)")
    p.add_argument("--calibration-profile", action="store_true",
                   help="run centred slow body moves to +-10,20,...,100 deg")
    p.add_argument("--command-response-profile", action="store_true",
                   help="run 18 calibrated A-gotos varying one factor at a "
                        "time: origin, distance and nominal velocity")
    p.add_argument("--hysteresis-profile", action="store_true",
                   help="run 102 A-gotos: every target -80..+80 deg approached "
                        "from BOTH directions, three sweeps. Run this with the "
                        "body-yaw-calibration layer DISABLED to fit a new law.")
    p.add_argument("--hysteresis-outer-profile", action="store_true",
                   help="the +-90..160 deg outer band of the same fit (90 moves). "
                        "Run only after reviewing the inner-band result: the law "
                        "must not be extrapolated past its fitted range.")
    p.add_argument("--blindspot-profile", action="store_true",
                   help="120 A-gotos covering what the hysteresis fit never saw: "
                        "travel distance at a fixed target, micro-moves inside the "
                        "friction band, and speed where the spring is strong.")
    p.add_argument("--only-blocks", default=None,
                   help="comma list: central,direction,correction (implies --matrix)")
    p.add_argument("--hardware-config", default=None,
                   help="path to the daemon hardware-config YAML, to RECORD "
                        "(never change) the configured motor PID")
    p.add_argument("--bell", action="store_true")
    a = p.parse_args(argv)

    canary: Optional[tuple[str, str]] = None
    if a.canary:
        sep = ":" if ":" in a.canary else ("=" if "=" in a.canary else None)
        parts = a.canary.split(sep) if sep else [a.canary]
        if len(parts) != 2:
            p.error("--canary must be METHOD:DIR, e.g. A_GOTO:pos")
        method = parts[0].strip().upper()
        d = parts[1].strip().lower()
        d = {"+": "pos", "-": "neg", "positive": "pos", "negative": "neg"}.get(d, d)
        if method not in TR.METHODS or d not in ("pos", "neg"):
            p.error(f"--canary METHOD must be one of {TR.METHODS} and DIR pos|neg")
        canary = (method, d)

    cfg = RunConfig(
        host=a.host, port=a.port, dry_run=a.dry_run,
        results_dir=a.results_dir,
        only_blocks=(a.only_blocks.split(",") if a.only_blocks else None),
        hardware_config_path=a.hardware_config, bell=a.bell,
        canary=canary,
        run_matrix=bool(a.matrix or a.only_blocks),
        end_range=bool(a.end_range),
        speed_profile=bool(a.speed_profile),
        calibration_profile=bool(a.calibration_profile),
        command_response_profile=bool(a.command_response_profile),
        hysteresis_profile=bool(a.hysteresis_profile),
        hysteresis_outer_profile=bool(a.hysteresis_outer_profile),
        blindspot_profile=bool(a.blindspot_profile),
        a_goto_duration_s=(4.5 if a.end_range else 1.5),
        body_yaw_abort_deg=(170.0 if (a.hysteresis_outer_profile or a.blindspot_profile) else
                            110.0 if (a.calibration_profile or a.hysteresis_profile)
                            else (65.0 if a.command_response_profile else
                             (95.0 if (a.end_range or a.speed_profile) else 55.0))),
    )
    cfg._preflight = a.preflight  # type: ignore[attr-defined]
    selected_modes = (int(bool(cfg.canary)) + int(cfg.run_matrix)
                       + int(cfg.end_range) + int(cfg.speed_profile)
                       + int(cfg.calibration_profile)
                       + int(cfg.command_response_profile)
                       + int(cfg.hysteresis_profile)
                       + int(cfg.hysteresis_outer_profile)
                       + int(cfg.blindspot_profile))
    if selected_modes > 1:
        p.error("choose only one of --canary, --matrix/--only-blocks, "
                "--end-range, --speed-profile, --calibration-profile, or "
                "--command-response-profile")
    return cfg


def main(argv: Optional[list[str]] = None) -> int:
    return run(parse_args(argv))


if __name__ == "__main__":
    raise SystemExit(main())
