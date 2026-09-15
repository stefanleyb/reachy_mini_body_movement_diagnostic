"""Per-trial movement metrics — pure functions over a captured sample list.

No daemon, no robot. ``derive_trial_metrics`` takes the list of 50 Hz sample
rows recorded for one trial (see ``capture.sample_row``) plus a small context
object and returns the derived quantities named in
``../../../coordination/archive/face_following_full_history.md``:

* requested-target -> daemon-target and daemon-target -> post-IK differences
  (``None`` when the daemon build does not expose the target chain);
* movement onset, time to first stillness, endpoint error at first stillness and
  0.5 / 1.0 / 2.0 s later;
* peak velocity, overshoot, direction reversals;
* whether the daemon-retained target changed after the command;
* start-position validity.

Angles in the sample rows are radians; every derived value this module returns
is in degrees (or deg/s) so the report and CSV need no further conversion.
"""

from __future__ import annotations

import math
import statistics
from dataclasses import dataclass, field
from typing import Any, Optional, Sequence

from .kinematics_check import DEFAULT_HEAD_SAFETY_TOL, evaluate_head_canonical_safety

_DEG = 180.0 / math.pi

# tuning constants (documented starting points, not hardware limits)
STILLNESS_WINDOW_S = 0.5
STILLNESS_RANGE_DEG = 0.25          # same rule the app's 0.9 controller uses
STILLNESS_CONFIRM_S = 2.0           # must remain still, not merely pass one quiet instant
MIN_STILLNESS_CONFIRM_S = 0.15      # permits deliberately shortened offline fixtures
ONSET_MOVE_DEG = 0.5               # body must leave the start by this to count as moving
ONSET_CONSECUTIVE = 3             # ...for this many consecutive samples
START_STILL_WINDOW_S = 0.5
START_ABS_TOL_DEG = 5.0           # |measured start - intended start| still "valid"
VELOCITY_NOISE_DPS = 3.0          # |body velocity| below this is treated as stopped
RETAINED_TARGET_EPS_DEG = 0.1     # daemon target movement below this = unchanged
POST_STILL_SAMPLES = (0.5, 1.0, 2.0)


@dataclass
class TrialContext:
    trial_id: str
    method: str
    block: str
    family_key: str
    direction: str
    start_deg: float
    target_deg: float
    occurrence: int
    pair_id: str
    t_cmd_mono: Optional[float]      # when the method's first command was issued
    move_uuid: Optional[str] = None
    move_status: Optional[str] = None
    command_acks: list[Any] = field(default_factory=list)
    requested_target_deg: Optional[float] = None  # last diagnostic-requested target


def _num(v: Any) -> Optional[float]:
    return float(v) if isinstance(v, (int, float)) and math.isfinite(v) else None


def _series(samples: Sequence[dict], key: str) -> list[tuple[float, float]]:
    out: list[tuple[float, float]] = []
    for s in samples:
        t = _num(s.get("t_mono"))
        v = _num(s.get(key))
        if t is not None and v is not None:
            out.append((t, v))
    out.sort(key=lambda z: z[0])
    return out


def _window(series: Sequence[tuple[float, float]], t_end: float,
            dur: float) -> list[float]:
    return [v for (t, v) in series if t_end - dur <= t <= t_end]


def _covered(series: Sequence[tuple[float, float]], t_end: float,
             dur: float) -> bool:
    """True when there is a sample at/behind ``t_end - dur`` and one near t_end."""
    xs = [t for (t, _v) in series]
    if not xs:
        return False
    return min(xs) <= t_end - dur + 1e-9 and max(xs) >= t_end - 1e-9


def _value_at(series: Sequence[tuple[float, float]], t: float,
              tol: float = 0.08) -> Optional[float]:
    best: Optional[tuple[float, float]] = None
    for (ts, v) in series:
        d = abs(ts - t)
        if d <= tol and (best is None or d < best[0]):
            best = (d, v)
    return None if best is None else best[1]


def _velocity(series: Sequence[tuple[float, float]]) -> list[tuple[float, float]]:
    """Centred finite-difference velocity (deg/s) at each interior sample."""
    out: list[tuple[float, float]] = []
    for i in range(1, len(series) - 1):
        t0, v0 = series[i - 1]
        t2, v2 = series[i + 1]
        dt = t2 - t0
        if dt > 1e-6:
            out.append((series[i][0], (v2 - v0) * _DEG / dt))
    return out


def _first_stillness(body: Sequence[tuple[float, float]], t_from: float,
                     t_to: float) -> Optional[float]:
    """Earliest still-window end followed by continuous confirmed stillness.

    A slow trajectory can briefly pass through a quiet 0.5 s window and then
    continue moving.  That is not a settled endpoint.  Match the live hold gate
    by requiring the trailing window to remain within the same range for the
    following confirmation interval.
    """
    for (t, _v) in body:
        if t <= t_from:
            continue
        if not _covered(body, t, STILLNESS_WINDOW_S):
            continue
        win = _window(body, t, STILLNESS_WINDOW_S)
        if not win or (max(win) - min(win)) * _DEG > STILLNESS_RANGE_DEG:
            continue
        confirm_to = min(t + STILLNESS_CONFIRM_S, t_to)
        if confirm_to - t < MIN_STILLNESS_CONFIRM_S:
            continue
        confirmation = [(tc, vc) for tc, vc in body if t < tc <= confirm_to]
        if not confirmation or confirmation[-1][0] < confirm_to - 0.08:
            continue
        combined = win + [v for _tc, v in confirmation]
        if (max(combined) - min(combined)) * _DEG <= STILLNESS_RANGE_DEG:
            return t
    return None


def derive_trial_metrics(samples: Sequence[dict], ctx: TrialContext) -> dict[str, Any]:
    body = _series(samples, "measured_body_yaw")
    d_target = _series(samples, "target_body_yaw")
    postik = _series(samples, "target_head_joints_0")
    head_rel = _series(samples, "head_rel_yaw")
    requested = _series(samples, "requested_target_body_yaw")

    m: dict[str, Any] = {
        "trial_id": ctx.trial_id,
        "method": ctx.method,
        "block": ctx.block,
        "family_key": ctx.family_key,
        "direction": ctx.direction,
        "occurrence": ctx.occurrence,
        "pair_id": ctx.pair_id,
        "intended_start_deg": ctx.start_deg,
        "intended_target_deg": ctx.target_deg,
        "move_uuid": ctx.move_uuid,
        "move_status": ctx.move_status,
        "command_acks": list(ctx.command_acks),
        "n_samples": len(samples),
    }

    if not body:
        m.update(
            {
                "status": "no_body_telemetry",
                "telemetry_complete": False,
                "start_valid": False,
            }
        )
        return m

    t0 = body[0][0]
    t1 = body[-1][0]
    span = t1 - t0
    m["duration_s"] = round(span, 3)
    m["sample_hz"] = round((len(body) - 1) / span, 1) if span > 0 else None

    # ---- telemetry completeness -----------------------------------------
    gaps = [b - a for (a, _x), (b, _y) in zip(body, body[1:])]
    max_gap = max(gaps) if gaps else None
    expected = span * 50.0 if span > 0 else 0.0
    frac = (len(body) / expected) if expected > 0 else 0.0
    # a real 50 Hz daemon stream with the odd wifi hiccup should still pass;
    # a genuine multi-100-ms hole or a badly starved stream should not.
    telemetry_complete = bool(
        frac >= 0.6 and (max_gap is None or max_gap <= 0.35)
    )
    m["max_sample_gap_s"] = None if max_gap is None else round(max_gap, 3)
    m["telemetry_complete"] = telemetry_complete

    t_cmd = ctx.t_cmd_mono if ctx.t_cmd_mono is not None else t0

    # ---- start position + validity ------------------------------------
    pre = _window(body, t_cmd, START_STILL_WINDOW_S)
    if not pre:
        pre = [v for (t, v) in body if t <= t_cmd] or [body[0][1]]
    measured_start_deg = statistics.median(pre) * _DEG
    start_range_deg = (max(pre) - min(pre)) * _DEG
    start_offset_deg = measured_start_deg - ctx.start_deg
    start_still = start_range_deg <= STILLNESS_RANGE_DEG
    start_valid = bool(
        start_still
        and telemetry_complete
        and abs(start_offset_deg) <= START_ABS_TOL_DEG
    )
    m["measured_start_deg"] = round(measured_start_deg, 3)
    m["start_offset_deg"] = round(start_offset_deg, 3)
    m["start_range_deg"] = round(start_range_deg, 3)
    m["start_still"] = start_still
    m["start_valid"] = start_valid

    # ---- onset ------------------------------------------------------
    onset_s: Optional[float] = None
    run = 0
    for (t, v) in body:
        if t < t_cmd:
            continue
        if abs(v * _DEG - measured_start_deg) > ONSET_MOVE_DEG:
            run += 1
            if run >= ONSET_CONSECUTIVE:
                onset_s = t - t_cmd
                break
        else:
            run = 0
    m["onset_s"] = None if onset_s is None else round(onset_s, 3)

    # ---- time to first stillness ------------------------------------
    search_from = t_cmd + (onset_s if onset_s is not None else 0.0)
    t_still = _first_stillness(body, search_from, t1)
    # if the body never moved (tiny correction, or a no-op) fall back to the
    # first still window after the command
    if t_still is None and onset_s is None:
        t_still = _first_stillness(body, t_cmd, t1)
    m["time_to_stillness_s"] = None if t_still is None else round(t_still - t_cmd, 3)
    m["settled"] = t_still is not None

    # ---- endpoint error at first stillness and after --------------
    def _err_at(t: Optional[float]) -> Optional[float]:
        if t is None:
            return None
        v = _value_at(body, t, tol=0.12)
        return None if v is None else round(v * _DEG - ctx.target_deg, 3)

    m["endpoint_error_at_still_deg"] = _err_at(t_still)
    for dt in POST_STILL_SAMPLES:
        key = f"endpoint_error_plus_{str(dt).replace('.', 'p')}s_deg"
        m[key] = _err_at(None if t_still is None else t_still + dt)

    # final measured state
    m["final_body_yaw_deg"] = round(body[-1][1] * _DEG, 3)
    if head_rel:
        m["final_head_rel_yaw_deg"] = round(head_rel[-1][1] * _DEG, 3)
        m["final_abs_head_rel_yaw_deg"] = round(abs(head_rel[-1][1]) * _DEG, 3)

    # ---- peak velocity ------------------------------------------
    vel = _velocity(body)
    move_vel = [vv for (t, vv) in vel if t >= t_cmd]
    m["peak_velocity_dps"] = round(max((abs(x) for x in move_vel), default=0.0), 2)

    # ---- overshoot ------------------------------------------
    travel = ctx.target_deg - ctx.start_deg
    sign = 1.0 if travel >= 0 else -1.0
    past = [
        sign * (v * _DEG - ctx.target_deg)
        for (t, v) in body
        if t >= t_cmd
    ]
    m["overshoot_deg"] = round(max([p for p in past if p > 0.0], default=0.0), 3)

    # ---- reversals during the move -----------------------------
    reversals = 0
    prev_dir = 0
    end_rev = t_still if t_still is not None else t1
    for (t, vv) in vel:
        if t < t_cmd or t > end_rev:
            continue
        if abs(vv) < VELOCITY_NOISE_DPS:
            continue
        d = 1 if vv > 0 else -1
        if prev_dir != 0 and d != prev_dir:
            reversals += 1
        prev_dir = d
    m["reversals"] = reversals

    # ---- requested -> daemon -> post-IK target chain -----------
    req_last = requested[-1][1] if requested else (
        math.radians(ctx.requested_target_deg)
        if ctx.requested_target_deg is not None else None
    )
    dt_last = d_target[-1][1] if d_target else None
    pk_last = postik[-1][1] if postik else None
    m["daemon_target_available"] = bool(d_target)
    m["post_ik_target_available"] = bool(postik)
    if req_last is not None and dt_last is not None:
        m["requested_to_daemon_target_diff_deg"] = round(
            (req_last - dt_last) * _DEG, 3
        )
    else:
        m["requested_to_daemon_target_diff_deg"] = None
    if dt_last is not None and pk_last is not None:
        m["daemon_target_to_post_ik_diff_deg"] = round((dt_last - pk_last) * _DEG, 3)
    else:
        m["daemon_target_to_post_ik_diff_deg"] = None
    m["daemon_retained_target_deg"] = None if dt_last is None else round(dt_last * _DEG, 3)
    m["post_ik_body_joint_target_deg"] = None if pk_last is None else round(pk_last * _DEG, 3)

    # ---- did the daemon-retained target change after the command? -
    if d_target:
        after = [v for (t, v) in d_target if t >= t_cmd + 0.2]
        if len(after) >= 2:
            dev = (max(after) - min(after)) * _DEG
            m["retained_target_changed"] = dev > RETAINED_TARGET_EPS_DEG
            m["retained_target_max_dev_deg"] = round(dev, 3)
            m["retained_target_n_distinct"] = len(
                {round(v, 5) for v in after}
            )
        else:
            m["retained_target_changed"] = None
            m["retained_target_max_dev_deg"] = None
            m["retained_target_n_distinct"] = None
    else:
        m["retained_target_changed"] = None
        m["retained_target_max_dev_deg"] = None
        m["retained_target_n_distinct"] = None

    # ---- complete-robot-pose safety (head canonical throughout) --------
    hs = _head_safety_over_trial(samples)
    m.update(hs)

    # ---- overall cell status ----------------------------------
    if not telemetry_complete:
        m["status"] = "incomplete_telemetry"
    elif not start_valid:
        m["status"] = "invalid_start"
    elif not m["settled"]:
        m["status"] = "no_stillness_in_window"
    else:
        m["status"] = "ok"
    # A body trial is NEVER 'ok' if the complete robot pose was unsafe at any
    # sample — this overrides every other status. (A trial whose samples simply
    # carry no head telemetry at all is left to the telemetry-completeness
    # status above; ``head_pose_safe`` is then ``None``.)
    if hs["head_pose_safe"] is False:
        m["status"] = "unsafe_head_pose"
    return m


def _head_safety_over_trial(samples: Sequence[dict]) -> dict[str, Any]:
    """Worst canonical-pose deviation across the trial + a safe/unsafe verdict."""
    worst = {"pitch_deg": 0.0, "roll_deg": 0.0, "translation_m": 0.0,
             "rel_yaw_deg": 0.0, "stewart_target_dev_rad": 0.0}
    n_violating = 0        # complete telemetry that actually left canonical bounds
    n_incomplete = 0       # head telemetry missing / incomplete on this sample
    n_complete = 0
    first_reason: Optional[str] = None
    for s in samples:
        res = evaluate_head_canonical_safety(s, tol=DEFAULT_HEAD_SAFETY_TOL)
        for k in worst:
            v = res["deviations"].get(k)
            if isinstance(v, (int, float)):
                worst[k] = max(worst[k], v)
        if res["telemetry_complete"]:
            n_complete += 1
            if not res["ok"]:
                n_violating += 1
                if first_reason is None:
                    first_reason = res["reason"]
        else:
            n_incomplete += 1

    if n_violating > 0:
        head_pose_safe: Optional[bool] = False
    elif n_complete > 0:
        head_pose_safe = True
    else:
        head_pose_safe = None   # never evaluated (no head telemetry in samples)
    return {
        "head_pose_safe": head_pose_safe,
        "head_unsafe_sample_count": n_violating,
        "head_incomplete_sample_count": n_incomplete,
        "head_unsafe_first_reason": first_reason,
        "head_canonical_max_pitch_deg": round(worst["pitch_deg"], 3),
        "head_canonical_max_roll_deg": round(worst["roll_deg"], 3),
        "head_canonical_max_translation_m": round(worst["translation_m"], 4),
        "head_canonical_max_rel_yaw_deg": round(worst["rel_yaw_deg"], 3),
        "head_canonical_max_stewart_target_dev_rad": round(
            worst["stewart_target_dev_rad"], 5),
    }


# --------------------------------------------------------------------------
# pair- and family-level rollups
# --------------------------------------------------------------------------

def pair_comparison(pair_id: str, metrics: Sequence[dict]) -> dict[str, Any]:
    """Cross-method comparison for one occurrence (identical start/target)."""
    ms = [m for m in metrics if m.get("pair_id") == pair_id]
    starts = [m["measured_start_deg"] for m in ms if m.get("measured_start_deg") is not None]
    start_spread = (max(starts) - min(starts)) if len(starts) >= 2 else None
    out: dict[str, Any] = {
        "pair_id": pair_id,
        "methods": [m["method"] for m in ms],
        "measured_start_spread_deg": None if start_spread is None else round(start_spread, 3),
        "start_mismatch": bool(start_spread is not None and start_spread > 0.5),
        "endpoint_error_by_method_deg": {
            m["method"]: m.get("endpoint_error_at_still_deg") for m in ms
        },
        "time_to_stillness_by_method_s": {
            m["method"]: m.get("time_to_stillness_s") for m in ms
        },
        "overshoot_by_method_deg": {
            m["method"]: m.get("overshoot_deg") for m in ms
        },
    }
    return out


def family_rollup(family_key: str, metrics: Sequence[dict]) -> dict[str, Any]:
    ms = sorted(
        (m for m in metrics if m.get("family_key") == family_key),
        key=lambda z: z.get("occurrence", 0),
    )

    def _stats(key: str) -> dict[str, Any]:
        vals = [m[key] for m in ms if isinstance(m.get(key), (int, float))]
        if not vals:
            return {"values": [], "range_deg": None, "median": None, "n": 0}
        return {
            "values": [round(v, 3) for v in vals],
            "range_deg": round(max(vals) - min(vals), 3),
            "median": round(statistics.median(vals), 3),
            "n": len(vals),
        }

    return {
        "family_key": family_key,
        "family_label": ms[0]["family_label"] if ms and "family_label" in ms[0] else family_key,
        "method": ms[0]["method"] if ms else None,
        "direction": ms[0]["direction"] if ms else None,
        "n_occurrences": len(ms),
        "n_ok": sum(1 for m in ms if m.get("status") == "ok"),
        "occurrences": [
            {
                "occurrence": m.get("occurrence"),
                "trial_id": m.get("trial_id"),
                "status": m.get("status"),
                "measured_start_deg": m.get("measured_start_deg"),
                "endpoint_error_at_still_deg": m.get("endpoint_error_at_still_deg"),
                "endpoint_error_plus_2p0s_deg": m.get("endpoint_error_plus_2p0s_deg"),
                "time_to_stillness_s": m.get("time_to_stillness_s"),
                "overshoot_deg": m.get("overshoot_deg"),
                "reversals": m.get("reversals"),
                "peak_velocity_dps": m.get("peak_velocity_dps"),
            }
            for m in ms
        ],
        "endpoint_error_at_still_deg": _stats("endpoint_error_at_still_deg"),
        "time_to_stillness_s": _stats("time_to_stillness_s"),
        "overshoot_deg": _stats("overshoot_deg"),
    }
