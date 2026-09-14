"""Offline proof that the canonical coordinated head pose keeps the head upright.

The 2026-09-10 robot attempt failed because body ``goto`` commands passed
``head=None``. Daemon ``GotoMove`` then substitutes the *currently measured*
head pose and re-commands that Cartesian pose through IK for the whole move, so
a drifted head pose is captured and carried forward — the head crept downward
into the body.

The correction: **every** body command carries a canonical upright head pose —
``x=y=z=roll=pitch=0`` and world-frame yaw equal to the commanded body yaw, so
head-relative yaw is 0 (the head looks straight forward *with* the robot).

This module proves, against the **same** ``AnalyticalKinematics`` the robot runs
(``automatic_body_yaw=False``), that for canonical command endpoints and
canonical-to-canonical planned paths:

* post-IK joint 0 equals the commanded body yaw;
* post-IK joints 1..6 (the Stewart platform) stay at their neutral values;

This does not assert that a live ``goto`` starts at mathematical neutral: the
daemon interpolates from the measured head pose, which normally differs
slightly from neutral after wake. Runtime safety therefore guards the measured
head pose throughout and checks the neutral target only once it should be held.

If ``reachy_mini`` kinematics cannot be imported the checks raise
``KinematicsUnavailable`` — the runner treats that as "cannot prove, refuse".
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Optional

import numpy as np

_DEG = 180.0 / math.pi


class KinematicsUnavailable(RuntimeError):
    """reachy_mini analytical kinematics / goto could not be imported."""


# tolerances — the invariant is exact in theory; these absorb float noise only
JOINT0_TOL_RAD = 1e-4          # post-IK joint 0 vs commanded body yaw
STEWART_TOL_RAD = 1e-3         # post-IK joints 1..6 vs proven neutral (~0.06 deg)

# Post-IK joints 1..6 at the canonical pose (from ``ik(canonical(0), 0)`` on the
# same ``AnalyticalKinematics`` the daemon runs; verified invariant across the
# whole matrix — see :func:`verify_matrix_trajectories`). Kept as a literal so
# the safety monitor and the metrics pass do not need ``reachy_mini`` at all.
NEUTRAL_STEWART_JOINTS: tuple[float, ...] = (
    0.6265471361608503,
    -0.6265425506844712,
    0.6265402507582244,
    -0.6265361796605952,
    0.6265371961549016,
    -0.62653923545576,
)


@dataclass(frozen=True)
class HeadSafetyTol:
    """How far the *measured / commanded* head may drift from the canonical
    upright, body-forward pose before a body trial is unsafe.

    Not new behavioural thresholds for the movement itself — the same
    "close to neutral" idea the wake check already uses, expressed per DOF so
    the abort monitor can see a head being driven down into the body (the
    2026-09-10 failure), which a single head-yaw number could not.
    """

    pitch_deg: float = 12.0
    roll_deg: float = 12.0
    translation_m: float = 0.02
    rel_yaw_deg: float = 15.0          # canonical head-relative yaw is 0
    stewart_target_dev_rad: float = 0.05   # ~2.9 deg; proof shows drift ~0


DEFAULT_HEAD_SAFETY_TOL = HeadSafetyTol()


def canonical_head_pose_matrix(body_yaw_rad: float) -> np.ndarray:
    """4x4 pose: pure world-frame yaw = body yaw, zero translation, zero roll/pitch."""
    from scipy.spatial.transform import Rotation as R

    m = np.eye(4)
    m[:3, :3] = R.from_euler("xyz", [0.0, 0.0, float(body_yaw_rad)]).as_matrix()
    return m


def canonical_head_pose_xyzrpy(body_yaw_rad: float) -> dict[str, float]:
    """The XYZRPY form sent on the wire (``/api/move/goto`` head_pose /
    ``/api/move/set_target`` target_head_pose)."""
    return {"x": 0.0, "y": 0.0, "z": 0.0, "roll": 0.0, "pitch": 0.0,
            "yaw": float(body_yaw_rad)}


def _kin():
    try:
        from reachy_mini.kinematics.analytical_kinematics import AnalyticalKinematics
    except Exception as e:  # noqa: BLE001
        raise KinematicsUnavailable(f"AnalyticalKinematics import failed: {e}") from e
    return AnalyticalKinematics(automatic_body_yaw=False)


def _goto_cls():
    try:
        from reachy_mini.motion.goto import GotoMove
        from reachy_mini.utils.interpolation import InterpolationTechnique
    except Exception as e:  # noqa: BLE001
        raise KinematicsUnavailable(f"GotoMove import failed: {e}") from e
    return GotoMove, InterpolationTechnique


def neutral_stewart_joints() -> list[float]:
    """Post-IK joints 1..6 at the canonical pose for body yaw 0 — the values every
    canonical command must preserve. Raises ``KinematicsUnavailable``.

    Cross-checks the live value against the :data:`NEUTRAL_STEWART_JOINTS`
    literal the runtime safety monitor uses, so a kinematics change on the robot
    that moved these values would be caught by the preflight proof.
    """
    k = _kin()
    j = k.ik(canonical_head_pose_matrix(0.0), body_yaw=0.0)
    live = [float(x) for x in np.asarray(j)[1:7]]
    drift = max(abs(a - b) for a, b in zip(live, NEUTRAL_STEWART_JOINTS))
    if drift > STEWART_TOL_RAD:
        raise AssertionError(
            f"live neutral Stewart joints drifted {drift:.2e} rad from the "
            f"literal used by the safety monitor — update NEUTRAL_STEWART_JOINTS"
        )
    return live


# --------------------------------------------------------------------------
# runtime head-canonical safety (pure — no reachy_mini, no numpy needed)
# --------------------------------------------------------------------------

def _f(v: Any) -> Optional[float]:
    return float(v) if isinstance(v, (int, float)) and math.isfinite(v) else None


def present_head_pose_components(head_pose: Any) -> Optional[dict[str, float]]:
    """``{x,y,z,roll,pitch,yaw}`` (all finite) from the XYZRPY dict or a 4x4
    matrix, or ``None`` if anything required is missing / non-finite."""
    if isinstance(head_pose, dict):
        keys = ("x", "y", "z", "roll", "pitch", "yaw")
        out = {k: _f(head_pose.get(k)) for k in keys}
        if any(v is None for v in out.values()):
            return None
        return out  # type: ignore[return-value]
    if isinstance(head_pose, (list, tuple)):
        flat = list(head_pose)
        if len(flat) == 4 and all(isinstance(r, (list, tuple)) for r in flat):
            flat = [x for r in flat for x in r]
        if len(flat) != 16:
            return None
        m = [flat[0:4], flat[4:8], flat[8:12], flat[12:16]]
        try:
            x, y, z = float(m[0][3]), float(m[1][3]), float(m[2][3])
            yaw = math.atan2(m[1][0], m[0][0])
            pitch = math.atan2(-m[2][0], math.hypot(m[2][1], m[2][2]))
            roll = math.atan2(m[2][1], m[2][2])
        except Exception:  # noqa: BLE001
            return None
        vals = {"x": x, "y": y, "z": z, "roll": roll, "pitch": pitch, "yaw": yaw}
        if any(not math.isfinite(v) for v in vals.values()):
            return None
        return vals
    return None


def evaluate_head_canonical_safety(
    row: Optional[dict],
    *,
    tol: HeadSafetyTol = DEFAULT_HEAD_SAFETY_TOL,
    expect_target_stewart: bool = False,
) -> dict[str, Any]:
    """Is the complete robot head pose still the canonical upright, body-forward
    pose? Pure; reads only fields :func:`capture.sample_row` records.

    Returns ``{"ok", "reason", "telemetry_complete", "deviations"}``. ``ok`` is
    ``False`` when head-pose / joint telemetry is missing or incomplete, when
    pitch / roll / translation / head-relative yaw leave the canonical tolerance,
    or when the target Stewart joints depart from the proven neutral values.
    ``row=None`` (no sample yet) returns ``ok=True`` — startup is gated
    elsewhere.
    """
    dev: dict[str, Any] = {}
    if row is None:
        return {"ok": True, "reason": None, "telemetry_complete": False,
                "deviations": dev}

    comps = present_head_pose_components(row.get("present_head_pose")
                                         or row.get("head_pose"))
    present_joints = row.get("present_head_joints")
    joints_ok = (isinstance(present_joints, (list, tuple))
                 and len(present_joints) >= 7
                 and all(_f(v) is not None for v in present_joints[:7]))
    if comps is None or not joints_ok:
        return {
            "ok": False,
            "reason": ("head-pose telemetry incomplete"
                       if comps is None else
                       "present head-joint telemetry incomplete (<7 finite joints)"),
            "telemetry_complete": False,
            "deviations": dev,
        }

    pitch_deg = abs(comps["pitch"]) * _DEG
    roll_deg = abs(comps["roll"]) * _DEG
    trans_m = math.sqrt(comps["x"] ** 2 + comps["y"] ** 2 + comps["z"] ** 2)
    rel = _f(row.get("head_rel_yaw"))
    if rel is None:
        world = _f(comps["yaw"])
        body = _f(row.get("measured_body_yaw"))
        rel = (world - body) if (world is not None and body is not None) else None
    rel_yaw_deg = None if rel is None else abs(rel) * _DEG

    tgt = row.get("target_head_joints")
    stewart_dev = None
    if isinstance(tgt, (list, tuple)) and len(tgt) >= 7 and all(
        _f(v) is not None for v in tgt[:7]
    ):
        stewart_dev = max(
            abs(float(tgt[1 + i]) - NEUTRAL_STEWART_JOINTS[i]) for i in range(6)
        )

    dev.update({
        "pitch_deg": round(pitch_deg, 3),
        "roll_deg": round(roll_deg, 3),
        "translation_m": round(trans_m, 4),
        "rel_yaw_deg": None if rel_yaw_deg is None else round(rel_yaw_deg, 3),
        "stewart_target_dev_rad": None if stewart_dev is None else round(stewart_dev, 5),
    })

    if pitch_deg > tol.pitch_deg:
        return _bad(f"head pitch {pitch_deg:.1f} deg > {tol.pitch_deg} deg "
                    f"(canonical is 0)", dev)
    if roll_deg > tol.roll_deg:
        return _bad(f"head roll {roll_deg:.1f} deg > {tol.roll_deg} deg", dev)
    if trans_m > tol.translation_m:
        return _bad(f"head translation {trans_m * 100:.1f} cm > "
                    f"{tol.translation_m * 100:.0f} cm", dev)
    if rel_yaw_deg is not None and rel_yaw_deg > tol.rel_yaw_deg:
        return _bad(f"head-relative yaw {rel_yaw_deg:.1f} deg > {tol.rel_yaw_deg} "
                    f"deg (head no longer straight with the body)", dev)
    if (expect_target_stewart and stewart_dev is not None
            and stewart_dev > tol.stewart_target_dev_rad):
        return _bad(f"target Stewart joints {stewart_dev:.3f} rad from proven "
                    f"neutral > {tol.stewart_target_dev_rad} rad", dev)
    if stewart_dev is None and expect_target_stewart:
        return _bad("target head-joint telemetry vanished (shim field lost)", dev)

    return {"ok": True, "reason": None, "telemetry_complete": True, "deviations": dev}


def _bad(reason: str, dev: dict[str, Any]) -> dict[str, Any]:
    return {"ok": False, "reason": reason, "telemetry_complete": True,
            "deviations": dev}


def _check_one(k: Any, neutral: np.ndarray, head_pose: np.ndarray,
               body_yaw: float) -> Optional[dict[str, Any]]:
    """Return a violation dict, or None if the canonical invariant holds."""
    j = np.asarray(k.ik(head_pose, body_yaw=body_yaw), dtype=float)
    j0_err = abs(float(j[0]) - float(body_yaw))
    stewart_dev = float(np.max(np.abs(j[1:7] - neutral)))
    if j0_err > JOINT0_TOL_RAD or stewart_dev > STEWART_TOL_RAD:
        return {
            "body_yaw_deg": round(body_yaw * _DEG, 3),
            "joint0_err_deg": round(j0_err * _DEG, 5),
            "max_stewart_dev_deg": round(stewart_dev * _DEG, 5),
            "joints": [round(float(x), 6) for x in j],
        }
    return None


def verify_canonical_invariant(body_yaws_deg: list[float]) -> dict[str, Any]:
    """Check the canonical (endpoint) invariant at each yaw. Raises if kinematics
    is unavailable; otherwise returns ``{ok, n_checked, worst, violations}``."""
    k = _kin()
    neutral = np.asarray(neutral_stewart_joints(), dtype=float)
    violations: list[dict[str, Any]] = []
    worst_j0 = 0.0
    worst_st = 0.0
    for d in body_yaws_deg:
        y = float(d) / _DEG
        j = np.asarray(k.ik(canonical_head_pose_matrix(y), body_yaw=y), dtype=float)
        worst_j0 = max(worst_j0, abs(float(j[0]) - y))
        worst_st = max(worst_st, float(np.max(np.abs(j[1:7] - neutral))))
        v = _check_one(k, neutral, canonical_head_pose_matrix(y), y)
        if v:
            violations.append(v)
    return {
        "ok": not violations,
        "n_checked": len(body_yaws_deg),
        "worst_joint0_err_deg": round(worst_j0 * _DEG, 6),
        "worst_stewart_dev_deg": round(worst_st * _DEG, 6),
        "violations": violations,
        "neutral_stewart_joints_rad": [round(x, 6) for x in neutral],
    }


def verify_matrix_trajectories(*, goto_samples: int = 25,
                               goto_duration_s: float = 1.5,
                               trials: list[object] | None = None) -> dict[str, Any]:
    """Prove the invariant across **every** command the matrix will issue —
    setup gotos, measured A gotos, one-shot B targets, every 1 deg B-stream step,
    the hold and the return-to-zero — including intermediate ``GotoMove``
    trajectory points. Raises ``KinematicsUnavailable`` if kinematics is missing.
    """
    from . import trials as TR

    k = _kin()
    GotoMove, Interp = _goto_cls()
    neutral = np.asarray(neutral_stewart_joints(), dtype=float)

    violations: list[dict[str, Any]] = []
    n_points = 0
    worst_j0 = 0.0
    worst_st = 0.0

    def _pt(head_pose: np.ndarray, body_yaw: float, label: str) -> None:
        nonlocal n_points, worst_j0, worst_st
        n_points += 1
        j = np.asarray(k.ik(head_pose, body_yaw=body_yaw), dtype=float)
        j0e = abs(float(j[0]) - float(body_yaw))
        std = float(np.max(np.abs(j[1:7] - neutral)))
        worst_j0 = max(worst_j0, j0e)
        worst_st = max(worst_st, std)
        if j0e > JOINT0_TOL_RAD or std > STEWART_TOL_RAD:
            violations.append({"label": label, "body_yaw_deg": round(body_yaw * _DEG, 3),
                               "joint0_err_deg": round(j0e * _DEG, 5),
                               "max_stewart_dev_deg": round(std * _DEG, 5)})

    def _sample_goto(start_deg: float, target_deg: float, label: str) -> None:
        gm = GotoMove(
            canonical_head_pose_matrix(start_deg / _DEG),
            canonical_head_pose_matrix(target_deg / _DEG),
            np.zeros(2), np.zeros(2),
            start_deg / _DEG, target_deg / _DEG,
            goto_duration_s, Interp.MIN_JERK,
        )
        for i in range(goto_samples + 1):
            t = (i / goto_samples) * goto_duration_s
            hp, _a, byaw = gm.evaluate(t)
            _pt(np.asarray(hp, dtype=float), float(byaw), f"{label}@t={t:.2f}")

    def _stream_steps(start_deg: float, target_deg: float, label: str) -> None:
        step = 1.0 if target_deg >= start_deg else -1.0
        v = start_deg
        n = int(abs(target_deg - start_deg))
        for _ in range(n):
            v += step
            _pt(canonical_head_pose_matrix(v / _DEG), v / _DEG, f"{label}:{v:+.0f}")
        _pt(canonical_head_pose_matrix(target_deg / _DEG), target_deg / _DEG, label)

    selected_trials = TR.build_matrix() if trials is None else trials
    prev_deg = 0.0  # daemon comes up at body yaw ~0 after wake
    for t in selected_trials:
        command_target = float(getattr(t, "command_deg", t.target_deg))
        # setup goto: from wherever the previous trial left the body, to the start
        _sample_goto(prev_deg, t.start_deg, f"{t.trial_id}/setup")
        if t.method == "A_GOTO":
            _sample_goto(t.start_deg, command_target, f"{t.trial_id}/A")
        elif t.method == "B_STEP":
            _pt(canonical_head_pose_matrix(command_target / _DEG), command_target / _DEG,
                f"{t.trial_id}/B_STEP")
        elif t.method == "B_STREAM":
            _stream_steps(t.start_deg, command_target, f"{t.trial_id}/B_STREAM")
        # hold at target, then this trial's end position feeds the next setup
        _pt(canonical_head_pose_matrix(command_target / _DEG), command_target / _DEG,
            f"{t.trial_id}/hold")
        prev_deg = command_target

    # canary movements (0 -> +-10) and the return-to-zero
    for d in (10.0, -10.0):
        _sample_goto(0.0, d, f"canary/A/{d:+.0f}")
        _pt(canonical_head_pose_matrix(d / _DEG), d / _DEG, f"canary/B/{d:+.0f}")
        _stream_steps(0.0, d, f"canary/Bstream/{d:+.0f}")
        _sample_goto(d, 0.0, f"canary/return/{d:+.0f}")
    max_target = max(
        [50.0] + [abs(float(getattr(t, "command_deg", t.target_deg))) for t in selected_trials]
    )
    _sample_goto(max_target, 0.0, "return_to_zero/worst")
    _sample_goto(-max_target, 0.0, "return_to_zero/worst_neg")

    return {
        "ok": not violations,
        "n_trajectory_points": n_points,
        "goto_samples_per_move": goto_samples,
        "worst_joint0_err_deg": round(worst_j0 * _DEG, 6),
        "worst_stewart_dev_deg": round(worst_st * _DEG, 6),
        "tolerances": {"joint0_deg": round(JOINT0_TOL_RAD * _DEG, 6),
                       "stewart_deg": round(STEWART_TOL_RAD * _DEG, 6)},
        "violations": violations[:20],
        "n_violations": len(violations),
    }


if __name__ == "__main__":  # quick manual proof
    import json

    try:
        print(json.dumps(verify_matrix_trajectories(), indent=2))
    except KinematicsUnavailable as e:
        print(f"KINEMATICS UNAVAILABLE: {e}")
        raise SystemExit(2)
