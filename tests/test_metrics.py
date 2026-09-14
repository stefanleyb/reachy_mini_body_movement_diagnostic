"""Per-trial metric derivation from synthetic 50 Hz sample lists."""

from __future__ import annotations

import math
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from mdiag.metrics import (  # noqa: E402
    TrialContext,
    derive_trial_metrics,
    family_rollup,
    pair_comparison,
)

_R = math.radians
_HZ = 50.0
_DT = 1.0 / _HZ


def _min_jerk(x: float) -> float:
    x = max(0.0, min(1.0, x))
    return 10 * x**3 - 15 * x**4 + 6 * x**5


def synth_trial(
    start_deg: float,
    target_deg: float,
    *,
    undershoot_deg: float = 0.0,
    overshoot_deg: float = 0.0,
    t_cmd: float = 1.0,
    move_dur: float = 1.4,
    hold_s: float = 2.6,
    settle: bool = True,
    target_fields: bool = True,
    start_noise_deg: float = 0.0,
    reversal: bool = False,
    drop_after_s: float | None = None,
    gap_windows: list[tuple[float, float]] | None = None,
) -> list[dict]:
    """Pre-command hold at start, a min-jerk move to (target - undershoot), hold."""
    rows: list[dict] = []
    n_total = int((t_cmd + move_dur + hold_s) / _DT)
    travel = target_deg - start_deg
    sign = 1.0 if travel >= 0 else -1.0
    landed = target_deg - sign * undershoot_deg
    for i in range(n_total):
        t = i * _DT
        if drop_after_s is not None and t > drop_after_s:
            break
        if gap_windows and any(a <= t <= b for (a, b) in gap_windows):
            continue
        if t < t_cmd:
            body = start_deg + start_noise_deg * math.sin(t * 30.0)
        elif t < t_cmd + move_dur:
            frac = (t - t_cmd) / move_dur
            body = start_deg + travel * _min_jerk(frac)
            if overshoot_deg and 0.55 < frac < 0.9:
                body += sign * overshoot_deg * math.sin((frac - 0.55) / 0.35 * math.pi)
            if reversal and 0.3 < frac < 0.45:
                body -= sign * 4.0
        else:
            body = landed if settle else landed + 3.0 * math.sin(t * 6.0)
        req = start_deg if t < t_cmd else target_deg
        row = {
            "t_mono": round(t, 4),
            "measured_body_yaw": _R(body),
            "requested_target_body_yaw": _R(req),
            "head_world_yaw": 0.0,
            "head_rel_yaw": _R(-body),
            "phase": "settle" if t < t_cmd else "move",
        }
        if target_fields:
            row["target_body_yaw"] = _R(req)
            row["target_head_joints_0"] = _R(req)
        rows.append(row)
    return rows


def ctx(start_deg: float, target_deg: float, method: str = "B_STEP") -> TrialContext:
    return TrialContext(
        trial_id=f"T_{method}", method=method, block="central",
        family_key=f"central|pos|{method}", direction="pos",
        start_deg=start_deg, target_deg=target_deg, occurrence=1,
        pair_id="P1", t_cmd_mono=1.0, requested_target_deg=target_deg,
    )


class MetricsTest(unittest.TestCase):
    def test_clean_move_endpoint_error_zero(self) -> None:
        m = derive_trial_metrics(synth_trial(0, 30), ctx(0, 30))
        self.assertEqual(m["status"], "ok")
        self.assertTrue(m["start_valid"])
        self.assertTrue(m["settled"])
        self.assertAlmostEqual(m["endpoint_error_at_still_deg"], 0.0, delta=0.3)
        self.assertAlmostEqual(m["endpoint_error_plus_2p0s_deg"], 0.0, delta=0.3)
        self.assertIsNotNone(m["onset_s"])
        self.assertGreater(m["peak_velocity_dps"], 5.0)

    def test_undershoot_shows_as_signed_endpoint_error(self) -> None:
        m = derive_trial_metrics(
            synth_trial(0, 45, undershoot_deg=3.6), ctx(0, 45)
        )
        # measured stops 3.6 deg short of +45 -> error about -3.6
        self.assertLess(m["endpoint_error_at_still_deg"], -2.5)
        self.assertGreater(m["endpoint_error_at_still_deg"], -4.5)
        self.assertAlmostEqual(
            m["endpoint_error_plus_1p0s_deg"], m["endpoint_error_at_still_deg"], delta=0.3
        )

    def test_negative_direction_undershoot_sign(self) -> None:
        m = derive_trial_metrics(
            synth_trial(0, -45, undershoot_deg=3.0),
            ctx(0, -45),
        )
        # body stops at about -42 -> measured - target = -42 - (-45) = +3
        self.assertGreater(m["endpoint_error_at_still_deg"], 2.0)

    def test_overshoot_detected(self) -> None:
        m = derive_trial_metrics(
            synth_trial(0, 30, overshoot_deg=5.0), ctx(0, 30)
        )
        self.assertGreater(m["overshoot_deg"], 2.0)

    def test_reversal_counted(self) -> None:
        m = derive_trial_metrics(
            synth_trial(0, 40, reversal=True), ctx(0, 40)
        )
        self.assertGreaterEqual(m["reversals"], 1)

    def test_no_stillness_when_body_keeps_oscillating(self) -> None:
        m = derive_trial_metrics(
            synth_trial(0, 30, settle=False), ctx(0, 30)
        )
        self.assertFalse(m["settled"])
        self.assertEqual(m["status"], "no_stillness_in_window")
        self.assertIsNone(m["endpoint_error_at_still_deg"])

    def test_brief_quiet_window_mid_move_is_not_reported_as_settled(self) -> None:
        rows = synth_trial(0, 30, move_dur=4.0, hold_s=3.0)
        # Force a 0.7 s plateau during the trajectory, long enough to satisfy
        # the old single-window rule, then let the original movement resume.
        plateau = math.radians(12.0)
        for row in rows:
            if 2.0 <= row["t_mono"] <= 2.7:
                row["measured_body_yaw"] = plateau
        m = derive_trial_metrics(rows, ctx(0, 30))
        self.assertTrue(m["settled"])
        self.assertGreater(m["time_to_stillness_s"], 4.0)
        self.assertAlmostEqual(m["endpoint_error_at_still_deg"], 0.0, delta=0.3)

    def test_invalid_start_when_offset_too_large(self) -> None:
        # intended start 43, body actually sits at 30 during the pre-window
        rows = synth_trial(30, 46, t_cmd=1.0)
        m = derive_trial_metrics(rows, ctx(43, 46))
        self.assertFalse(m["start_valid"])
        self.assertEqual(m["status"], "invalid_start")
        self.assertLess(m["start_offset_deg"], -10.0)

    def test_invalid_start_when_not_still(self) -> None:
        rows = synth_trial(0, 30, start_noise_deg=1.0)
        m = derive_trial_metrics(rows, ctx(0, 30))
        self.assertFalse(m["start_still"])
        self.assertFalse(m["start_valid"])

    def test_incomplete_telemetry_flagged_on_stream_gap(self) -> None:
        rows = synth_trial(0, 30, gap_windows=[(1.6, 2.3)])  # 0.7 s telemetry hole
        m = derive_trial_metrics(rows, ctx(0, 30))
        self.assertFalse(m["telemetry_complete"])
        self.assertGreater(m["max_sample_gap_s"], 0.2)
        self.assertEqual(m["status"], "incomplete_telemetry")

    def test_trial_cut_short_is_not_ok(self) -> None:
        rows = synth_trial(0, 30, drop_after_s=1.4)  # ends right after the command
        m = derive_trial_metrics(rows, ctx(0, 30))
        self.assertNotEqual(m["status"], "ok")
        self.assertFalse(m["settled"])

    def test_target_chain_diffs_present_when_fields_present(self) -> None:
        m = derive_trial_metrics(synth_trial(0, 30), ctx(0, 30))
        self.assertTrue(m["daemon_target_available"])
        self.assertTrue(m["post_ik_target_available"])
        self.assertAlmostEqual(m["requested_to_daemon_target_diff_deg"], 0.0, delta=0.01)
        self.assertAlmostEqual(m["daemon_target_to_post_ik_diff_deg"], 0.0, delta=0.01)

    def test_target_chain_unavailable_when_fields_absent(self) -> None:
        m = derive_trial_metrics(
            synth_trial(0, 30, target_fields=False), ctx(0, 30)
        )
        self.assertFalse(m["daemon_target_available"])
        self.assertIsNone(m["daemon_target_to_post_ik_diff_deg"])
        self.assertIsNone(m["retained_target_changed"])

    def test_retained_target_change_detected(self) -> None:
        rows = synth_trial(0, 30)
        # inject a daemon target that drifts after the command
        for r in rows:
            if r["t_mono"] > 1.5:
                r["target_body_yaw"] = _R(30 + 4.0)
        m = derive_trial_metrics(rows, ctx(0, 30))
        self.assertTrue(m["retained_target_changed"])
        self.assertGreater(m["retained_target_max_dev_deg"], 1.0)

    def test_no_body_telemetry_at_all(self) -> None:
        m = derive_trial_metrics([], ctx(0, 30))
        self.assertEqual(m["status"], "no_body_telemetry")
        self.assertFalse(m["start_valid"])

    def test_rollups_report_every_occurrence_plus_range_median(self) -> None:
        ms = []
        for occ, u in enumerate((3.0, 4.0, 5.0), start=1):
            cx = ctx(0, 45)
            cx = TrialContext(**{**cx.__dict__, "occurrence": occ})
            m = derive_trial_metrics(synth_trial(0, 45, undershoot_deg=u), cx)
            m["family_label"] = "central travel 0 -> pos (B_STEP)"
            ms.append(m)
        roll = family_rollup("central|pos|B_STEP", ms)
        self.assertEqual(roll["n_occurrences"], 3)
        self.assertEqual(len(roll["occurrences"]), 3)
        ee = roll["endpoint_error_at_still_deg"]
        self.assertEqual(ee["n"], 3)
        self.assertIsNotNone(ee["range_deg"])
        self.assertIsNotNone(ee["median"])

    def test_pair_comparison_start_mismatch_flag(self) -> None:
        a = derive_trial_metrics(synth_trial(0.0, 30), ctx(0, 30, "A_GOTO"))
        b = derive_trial_metrics(synth_trial(1.0, 30), ctx(0, 30, "B_STEP"))
        pc = pair_comparison("P1", [a, b])
        self.assertTrue(pc["start_mismatch"])
        self.assertGreater(pc["measured_start_spread_deg"], 0.5)


if __name__ == "__main__":
    unittest.main()
