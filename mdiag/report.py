"""Output writers: manifest / events / per-trial JSON, plus Markdown + CSV.

``../../../coordination/archive/face_following_full_history.md`` requires that individual trials are preserved and that
per-cell **range and median** are reported, not just a pooled average. The
Markdown summary therefore lists every occurrence in every family and adds the
observed state of each interpretation gate — as an *observation only*. Choosing a
new B relief / completion / latch rule is explicitly a separate later action.
"""

from __future__ import annotations

import csv
import json
import os
import platform
import socket
import tempfile
from datetime import datetime, timezone
from typing import Any, Optional, Sequence

from .metrics import family_rollup, pair_comparison

_DEG = 180.0 / 3.141592653589793


def _now_stamp() -> str:
    return datetime.now().strftime("%Y%m%d_%H%M%S")


def _atomic_write(path: str, text: str) -> None:
    d = os.path.dirname(path) or "."
    fd, tmp = tempfile.mkstemp(dir=d, prefix=".tmp_")
    try:
        with os.fdopen(fd, "w") as f:
            f.write(text)
        os.replace(tmp, path)
    finally:
        if os.path.exists(tmp):
            os.unlink(tmp)


class Recorder:
    """Owns the session directory and all output files."""

    def __init__(self, base_dir: str, run_config: dict[str, Any]) -> None:
        self.stamp = _now_stamp()
        self.dir = os.path.join(base_dir, f"movement_{self.stamp}")
        os.makedirs(self.dir, exist_ok=False)
        self.run_config = run_config

        self.manifest_path = os.path.join(self.dir, "manifest.json")
        self.events_path = os.path.join(self.dir, "events.jsonl")
        self.samples_path = os.path.join(self.dir, "samples.jsonl")
        self.trials_path = os.path.join(self.dir, "trials.json")
        self.summary_md_path = os.path.join(self.dir, "summary.md")
        self.summary_csv_path = os.path.join(self.dir, "summary.csv")

        self._events_fp = open(self.events_path, "w")
        self._finished = False
        self._trials: list[dict[str, Any]] = []
        self._manifest: dict[str, Any] = {
            "kind": "reachy_mini_body_movement_convergence_diagnostic",
            "created": datetime.now(timezone.utc).isoformat(),
            "stamp": self.stamp,
            "dir": self.dir,
            "run_config": run_config,
            "environment": {
                "host": socket.gethostname(),
                "platform": platform.platform(),
                "python": platform.python_version(),
            },
        }

    # -- events ------------------------------------------------------

    def event(self, kind: str, **fields: Any) -> None:
        if self._finished:
            return
        rec = {"t_wall": datetime.now(timezone.utc).isoformat(), "kind": kind}
        rec.update(fields)
        self._events_fp.write(json.dumps(rec, default=str) + "\n")
        self._events_fp.flush()

    # -- manifest --------------------------------------------------

    def set_manifest(self, **fields: Any) -> None:
        self._manifest.update(fields)
        self._write_manifest()

    def _write_manifest(self) -> None:
        _atomic_write(self.manifest_path, json.dumps(self._manifest, indent=2, default=str))

    # -- trials ---------------------------------------------------

    def add_trial(self, metrics: dict[str, Any]) -> None:
        self._trials.append(metrics)
        _atomic_write(
            self.trials_path,
            json.dumps(
                {"stamp": self.stamp, "trials": self._trials}, indent=2, default=str
            ),
        )

    # -- finalise -----------------------------------------------

    def finish(self, *, matrix: Sequence[Any], abort: Optional[dict[str, Any]],
               cleanup: Optional[dict[str, Any]], operator_notes: list[str],
               capture_stats: dict[str, Any],
               preconditions: Optional[dict[str, Any]] = None) -> dict[str, Any]:
        if self._finished:
            return self._manifest.get("summary", {})
        self._finished = True
        self._events_fp.flush()
        self._events_fp.close()

        planned = {t.trial_id for t in matrix}
        measured = {m["trial_id"] for m in self._trials}
        missing = sorted(planned - measured)

        family_keys: list[str] = []
        for t in matrix:
            if t.family_key not in family_keys:
                family_keys.append(t.family_key)
        rollups = [family_rollup(k, self._trials) for k in family_keys]

        pair_ids: list[str] = []
        for t in matrix:
            if t.pair_id not in pair_ids:
                pair_ids.append(t.pair_id)
        pairs = [pair_comparison(p, self._trials) for p in pair_ids]

        gates = _interpretation_gates(self._trials, pairs)

        summary = {
            "kind": "reachy_mini_body_movement_convergence_summary",
            "stamp": self.stamp,
            "dir": self.dir,
            "n_planned_trials": len(planned),
            "n_measured_trials": len(measured),
            "missing_trials": missing,
            "capture": capture_stats,
            "preconditions": preconditions or {},
            "abort": abort,
            "cleanup": cleanup,
            "operator_notes": operator_notes,
            "family_rollups": rollups,
            "pair_comparisons": pairs,
            "interpretation_gates_observed": gates,
        }
        self.set_manifest(summary=summary)
        _atomic_write(self.summary_md_path, _summary_md(summary, self._trials))
        _write_csv(self.summary_csv_path, self._trials)
        return summary


# --------------------------------------------------------------------------
# interpretation gates — observations only
# --------------------------------------------------------------------------

def _interpretation_gates(trials: Sequence[dict], pairs: Sequence[dict]) -> dict[str, Any]:
    ok = [t for t in trials if t.get("status") == "ok"]

    def _median(xs: list[float]) -> Optional[float]:
        xs = sorted(xs)
        return None if not xs else xs[len(xs) // 2]

    req_daemon = [
        t["requested_to_daemon_target_diff_deg"]
        for t in ok
        if isinstance(t.get("requested_to_daemon_target_diff_deg"), (int, float))
    ]
    daemon_postik = [
        t["daemon_target_to_post_ik_diff_deg"]
        for t in ok
        if isinstance(t.get("daemon_target_to_post_ik_diff_deg"), (int, float))
    ]
    err_by_method: dict[str, list[float]] = {}
    for t in ok:
        v = t.get("endpoint_error_at_still_deg")
        if isinstance(v, (int, float)):
            err_by_method.setdefault(t["method"], []).append(v)

    # A vs B_STEP at the same pair
    a_vs_b: list[dict[str, Any]] = []
    for p in pairs:
        eb = p.get("endpoint_error_by_method_deg", {})
        if isinstance(eb.get("A_GOTO"), (int, float)) and isinstance(eb.get("B_STEP"), (int, float)):
            a_vs_b.append(
                {
                    "pair_id": p["pair_id"],
                    "A_GOTO": eb["A_GOTO"],
                    "B_STEP": eb["B_STEP"],
                    "diff_deg": round(eb["B_STEP"] - eb["A_GOTO"], 3),
                }
            )

    # direction dependence (approach families)
    below = [t["endpoint_error_at_still_deg"] for t in ok
             if "from_below" in t.get("family_key", "")
             and isinstance(t.get("endpoint_error_at_still_deg"), (int, float))]
    above = [t["endpoint_error_at_still_deg"] for t in ok
             if "from_above" in t.get("family_key", "")
             and isinstance(t.get("endpoint_error_at_still_deg"), (int, float))]

    # angle dependence: central vs correction blocks
    central = [t["endpoint_error_at_still_deg"] for t in ok if t.get("block") == "central"
               and isinstance(t.get("endpoint_error_at_still_deg"), (int, float))]
    edge = [t["endpoint_error_at_still_deg"] for t in ok if t.get("block") == "correction"
            and isinstance(t.get("endpoint_error_at_still_deg"), (int, float))]

    stream_err = err_by_method.get("B_STREAM", [])
    bstep_err = err_by_method.get("B_STEP", [])

    return {
        "requested_vs_daemon_target": {
            "n": len(req_daemon),
            "median_deg": _median(req_daemon),
            "note": (
                "target chain not exposed by this daemon build"
                if not req_daemon
                else "investigate transport/rejection/ownership if non-zero"
            ),
        },
        "daemon_target_vs_post_ik": {
            "n": len(daemon_postik),
            "median_deg": _median(daemon_postik),
            "note": (
                "target chain not exposed by this daemon build"
                if not daemon_postik
                else "investigate IK / automatic-body ownership if non-zero"
            ),
        },
        "endpoint_error_median_by_method_deg": {
            k: _median(v) for k, v in err_by_method.items()
        },
        "A_GOTO_vs_B_STEP_same_endpoint": a_vs_b,
        "approach_direction_dependence": {
            "from_below_median_deg": _median(below),
            "from_above_median_deg": _median(above),
        },
        "angle_dependence": {
            "central_median_deg": _median(central),
            "edge_correction_median_deg": _median(edge),
        },
        "b_stream_vs_b_step": {
            "b_stream_median_deg": _median(stream_err),
            "b_step_median_deg": _median(bstep_err),
        },
        "reminder": (
            "Observations only. Do not pick a new B relief / completion / latch "
            "rule in the same action — record the source layer first."
        ),
    }


# --------------------------------------------------------------------------
# markdown
# --------------------------------------------------------------------------

def _fmt(v: Any, spec: str = "+.2f") -> str:
    if v is None:
        return "—"
    if isinstance(v, (int, float)):
        return format(v, spec)
    return str(v)


def _summary_md(summary: dict[str, Any], trials: Sequence[dict]) -> str:
    L: list[str] = [
        f"# Body-movement convergence diagnostic — {summary['stamp']}",
        "",
        f"Result directory: `{summary['dir']}`",
        "",
        f"Planned trials: {summary['n_planned_trials']}  ·  "
        f"measured: {summary['n_measured_trials']}  ·  "
        f"missing: {len(summary['missing_trials'])}",
        "",
    ]

    cap = summary.get("capture", {})
    if not cap.get("target_fields_ever_present", False):
        L += [
            "> ## ⚠ Target chain not captured on this daemon build",
            ">",
            "> The daemon's `FullState` response model did not return "
            "`target_body_yaw` / `target_head_joints`, so the *daemon-retained "
            "target* and *post-IK body joint target* are recorded as `null` for "
            "every sample. `requested → daemon` and `daemon → post-IK` gates "
            "cannot be evaluated. Everything below (requested target, measured "
            "body yaw, motion metrics) is unaffected. See `instrument/` for an "
            "optional reversible re-exposure.",
            ">",
        ]

    pc = summary.get("preconditions") or {}
    if pc:
        send = pc.get("automatic_body_yaw_disable_send")
        verified = pc.get("automatic_body_yaw_verified") or {}
        L += [
            "## Preconditions",
            "",
            f"- motor mode at start: `{pc.get('motor_control_mode_at_start')}`",
            f"- move-updates stream: `{pc.get('move_updates_stream', pc.get('move_updates_error'))}`",
            f"- automatic-body-yaw disable **send** (fire-and-forget, not an ack): "
            f"`{send}`" if send is not None else
            f"- automatic-body-yaw disable send: `{pc.get('automatic_body_yaw_disable_send_error', 'not attempted')}`",
            f"- automatic-body-yaw **verified state** (`automatic_body_yaw_enabled` "
            f"from the shim): matched={verified.get('matched')}, "
            f"last_value={verified.get('last_value')!r}, frames={verified.get('n_frames')}, "
            f"reason={verified.get('reason')!r}",
            "",
        ]

    unsafe = [t for t in trials if t.get("status") == "unsafe_head_pose"
              or t.get("head_pose_safe") is False]
    L += [
        "## Complete-robot-pose safety (head canonical throughout)",
        "",
    ]
    if unsafe:
        L += [
            "> ## ⚠ One or more trials had an UNSAFE head pose — reported "
            "`unsafe_head_pose`, never `ok`",
            ">",
        ]
        for t in unsafe:
            L.append(
                f"> - `{t.get('trial_id')}`: {t.get('head_unsafe_first_reason')} "
                f"(max pitch {_fmt(t.get('head_canonical_max_pitch_deg'), '.1f')} deg, "
                f"roll {_fmt(t.get('head_canonical_max_roll_deg'), '.1f')} deg, "
                f"rel-yaw {_fmt(t.get('head_canonical_max_rel_yaw_deg'), '.1f')} deg)"
            )
        L.append(">")
    else:
        worst_p = max((t.get("head_canonical_max_pitch_deg") or 0.0) for t in trials) \
            if trials else 0.0
        worst_r = max((t.get("head_canonical_max_roll_deg") or 0.0) for t in trials) \
            if trials else 0.0
        L.append(
            f"All {len(trials)} trial(s) held the canonical upright, body-forward "
            f"head pose (worst pitch {worst_p:.1f} deg, worst roll {worst_r:.1f} "
            f"deg, within tolerance)."
        )
    L.append("")

    ab = summary.get("abort")
    if ab:
        L += [
            "> ## ⚠ Session aborted",
            f"> reason: **{ab.get('reason')}**  ·  at trial `{ab.get('trial_id')}` "
            f"phase `{ab.get('phase')}`",
            ">",
        ]

    notes = summary.get("operator_notes") or []
    if notes:
        L += ["## Operator notes", ""]
        L += [f"- {n}" for n in notes]
        L += [""]

    if summary["missing_trials"]:
        L += ["## Missing / invalid evidence (not retried into a preferred result)", ""]
        L += [f"- `{t}`" for t in summary["missing_trials"]]
        L += [""]

    L += [
        "## Per-cell endpoint error at first stillness (deg = measured − target)",
        "",
        "Every occurrence is listed. `range` and `median` are per cell; left and "
        "right are never pooled.",
        "",
        "| family | dir | method | occ errors (deg) | range | median | settle s (median) | overshoot (median) |",
        "|---|---|---|---|---|---|---|---|",
    ]
    for r in summary["family_rollups"]:
        ee = r["endpoint_error_at_still_deg"]
        ts = r["time_to_stillness_s"]
        ov = r["overshoot_deg"]
        errs = ", ".join(_fmt(v) for v in ee["values"]) or "—"
        L.append(
            f"| {r['family_label']} | {r['direction']} | {r['method']} "
            f"| {errs} | {_fmt(ee['range_deg'], '.2f')} | {_fmt(ee['median'])} "
            f"| {_fmt(ts['median'], '.2f')} | {_fmt(ov['median'], '.2f')} |"
        )

    L += ["", "## Matched pairs — identical start/target, method to method", "",
          "| pair | start spread (deg) | flag | endpoint error by method (deg) |",
          "|---|---|---|---|"]
    for p in summary["pair_comparisons"]:
        eb = ", ".join(f"{k} {_fmt(v)}" for k, v in p["endpoint_error_by_method_deg"].items())
        flag = "start_mismatch" if p["start_mismatch"] else ""
        L.append(
            f"| {p['pair_id']} | {_fmt(p['measured_start_spread_deg'], '.2f')} "
            f"| {flag} | {eb} |"
        )

    g = summary["interpretation_gates_observed"]
    L += ["", "## Interpretation gates — observed (not a decision)", ""]
    L += [
        f"- requested vs daemon target: {g['requested_vs_daemon_target']['note']} "
        f"(n={g['requested_vs_daemon_target']['n']}, "
        f"median {_fmt(g['requested_vs_daemon_target']['median_deg'])})",
        f"- daemon target vs post-IK: {g['daemon_target_vs_post_ik']['note']} "
        f"(n={g['daemon_target_vs_post_ik']['n']}, "
        f"median {_fmt(g['daemon_target_vs_post_ik']['median_deg'])})",
        f"- endpoint-error median by method (deg): "
        + ", ".join(f"{k} {_fmt(v)}" for k, v in g["endpoint_error_median_by_method_deg"].items()),
        f"- approach direction: from_below median "
        f"{_fmt(g['approach_direction_dependence']['from_below_median_deg'])}, "
        f"from_above median "
        f"{_fmt(g['approach_direction_dependence']['from_above_median_deg'])}",
        f"- angle: central median {_fmt(g['angle_dependence']['central_median_deg'])}, "
        f"edge-correction median {_fmt(g['angle_dependence']['edge_correction_median_deg'])}",
        f"- B_STREAM vs B_STEP median (deg): "
        f"{_fmt(g['b_stream_vs_b_step']['b_stream_median_deg'])} vs "
        f"{_fmt(g['b_stream_vs_b_step']['b_step_median_deg'])}",
        "",
        f"_{g['reminder']}_",
    ]

    cl = summary.get("cleanup")
    if cl:
        L += ["", "## Cleanup", ""]
        if cl.get("cleanup_failed"):
            L += [
                "> ## ⚠ CLEANUP UNCONFIRMED — the robot was left stopped, not slept",
                ">",
                f"> {cl.get('return_confirm', {}).get('detail', '')}",
                f"> after stopping the move: "
                f"{cl.get('return_confirm_after_stop', {}).get('detail', '')}",
                "> Physically verify / recentre the robot before any further use.",
                ">",
            ]
        L += [
            f"- body yaw before return: {_fmt(cl.get('body_yaw_before_return_deg'), '+.1f')} deg",
            f"- body yaw after return: {_fmt(cl.get('body_yaw_after_return_deg'), '+.1f')} deg",
            f"- return goto status: {cl.get('return_goto_status')}",
            f"- return confirmed (measured yaw + stillness): "
            f"{cl.get('return_confirmed')}",
            f"- return goto duration: {_fmt(cl.get('return_duration_s'), '.1f')} s",
        ]

    L += ["", "Raw 50 Hz chain: `samples.jsonl`  ·  events: `events.jsonl`  ·  "
          "per-trial metrics: `trials.json`  ·  run + matrix + identity: `manifest.json`.",
          ""]
    return "\n".join(L) + "\n"


# --------------------------------------------------------------------------
# csv
# --------------------------------------------------------------------------

_CSV_FIELDS = [
    "trial_id", "block", "family_key", "direction", "method", "occurrence",
    "pair_id", "status",
    "intended_start_deg", "measured_start_deg", "start_offset_deg", "start_valid",
    "intended_target_deg", "commanded_duration_s", "commanded_average_speed_dps",
    "onset_s", "time_to_stillness_s", "settled",
    "endpoint_error_at_still_deg",
    "endpoint_error_plus_0p5s_deg", "endpoint_error_plus_1p0s_deg",
    "endpoint_error_plus_2p0s_deg",
    "peak_velocity_dps", "overshoot_deg", "reversals",
    "requested_to_daemon_target_diff_deg", "daemon_target_to_post_ik_diff_deg",
    "daemon_retained_target_deg", "post_ik_body_joint_target_deg",
    "retained_target_changed", "retained_target_max_dev_deg",
    "final_body_yaw_deg", "final_abs_head_rel_yaw_deg",
    "head_pose_safe", "head_unsafe_sample_count", "head_unsafe_first_reason",
    "head_canonical_max_pitch_deg", "head_canonical_max_roll_deg",
    "head_canonical_max_translation_m", "head_canonical_max_rel_yaw_deg",
    "head_canonical_max_stewart_target_dev_rad",
    "telemetry_complete", "max_sample_gap_s", "n_samples",
    "move_uuid", "move_status",
]


def _write_csv(path: str, trials: Sequence[dict]) -> None:
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=_CSV_FIELDS, extrasaction="ignore")
        w.writeheader()
        for t in trials:
            w.writerow({k: t.get(k) for k in _CSV_FIELDS})
