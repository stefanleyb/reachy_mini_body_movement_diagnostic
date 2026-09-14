"""Staged execution: a canary explicitly straightens the head at body zero,
then performs one measured movement and returns to neutral / sleep.
"""

from __future__ import annotations

import json
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import movement_diagnostic as MD  # noqa: E402

FAST = dict(
    setup_min_s=0.15, setup_max_s=0.4, settle_timeout_s=1.5,
    a_goto_duration_s=0.3, b_stream_hz=60.0,
    hold_after_still_s=0.2, hold_hard_max_s=2.0,
)


def _run(argv):
    tmp = tempfile.mkdtemp()
    rc = MD.parse_args(argv + ["--dry-run", "--results-dir", tmp])
    for k, v in FAST.items():
        setattr(rc, k, v)
    code = MD.run(rc)
    dirs = [d for d in os.listdir(tmp) if d.startswith("movement_")]
    manifest = events = None
    if dirs:
        d = os.path.join(tmp, dirs[0])
        manifest = json.load(open(os.path.join(d, "manifest.json")))
        events = [json.loads(x) for x in open(os.path.join(d, "events.jsonl"))]
    return code, manifest, events


class StagedGateTest(unittest.TestCase):
    def test_no_mode_refuses_and_moves_nothing(self) -> None:
        code, manifest, _ev = _run([])
        self.assertEqual(code, 2)
        self.assertIsNone(manifest)  # no session dir — nothing ran

    def test_canary_and_matrix_together_is_rejected(self) -> None:
        with self.assertRaises(SystemExit):
            MD.parse_args(["--dry-run", "--canary", "A_GOTO:pos", "--matrix"])

    def test_bad_canary_spec_is_rejected(self) -> None:
        for bad in ("A_GOTO", "NOPE:pos", "A_GOTO:sideways"):
            with self.assertRaises(SystemExit):
                MD.parse_args(["--dry-run", "--canary", bad])

    def test_only_blocks_implies_matrix(self) -> None:
        cfg = MD.parse_args(["--dry-run", "--only-blocks", "central"])
        self.assertTrue(cfg.run_matrix)
        self.assertIsNone(cfg.canary)

    def test_end_range_is_a_separate_slow_bounded_mode(self) -> None:
        cfg = MD.parse_args(["--dry-run", "--end-range"])
        self.assertTrue(cfg.end_range)
        self.assertFalse(cfg.run_matrix)
        self.assertIsNone(cfg.canary)
        self.assertEqual(cfg.a_goto_duration_s, 4.5)
        self.assertEqual(cfg.body_yaw_abort_deg, 95.0)

    def test_end_range_rejects_other_motion_modes(self) -> None:
        for args in (
            ["--end-range", "--matrix"],
            ["--end-range", "--canary", "A_GOTO:pos"],
            ["--end-range", "--only-blocks", "central"],
        ):
            with self.subTest(args=args), self.assertRaises(SystemExit):
                MD.parse_args(["--dry-run", *args])

    def test_calibration_profile_is_normal_speed_and_bounded(self) -> None:
        cfg = MD.parse_args(["--dry-run", "--calibration-profile"])
        self.assertTrue(cfg.calibration_profile)
        self.assertEqual(cfg.a_goto_duration_s, 1.5)
        self.assertEqual(cfg.body_yaw_abort_deg, 110.0)

    def test_calibration_profile_rejects_other_motion_modes(self) -> None:
        for args in (
            ["--calibration-profile", "--matrix"],
            ["--calibration-profile", "--end-range"],
            ["--calibration-profile", "--speed-profile"],
        ):
            with self.subTest(args=args), self.assertRaises(SystemExit):
                MD.parse_args(["--dry-run", *args])

    def test_command_response_profile_is_separate_and_bounded(self) -> None:
        cfg = MD.parse_args(["--dry-run", "--command-response-profile"])
        self.assertTrue(cfg.command_response_profile)
        self.assertFalse(cfg.run_matrix)
        self.assertEqual(cfg.body_yaw_abort_deg, 65.0)

    def test_command_response_profile_rejects_other_motion_modes(self) -> None:
        for args in (
            ["--command-response-profile", "--matrix"],
            ["--command-response-profile", "--calibration-profile"],
            ["--command-response-profile", "--speed-profile"],
        ):
            with self.subTest(args=args), self.assertRaises(SystemExit):
                MD.parse_args(["--dry-run", *args])

class CanaryOneMovementTest(unittest.TestCase):
    def _assert_one_movement(self, events, method) -> None:
        kinds = [e["kind"] for e in events]
        # explicit canonical head/body-zero preparation precedes measurement
        self.assertIn("setup_goto_started", kinds)
        self.assertIn("setup_goto", kinds)
        self.assertNotIn("setup_skipped", kinds)
        self.assertLess(kinds.index("setup_goto"), kinds.index("command"))
        # exactly one measured command
        self.assertEqual(kinds.count("command"), 1)
        if method == "A_GOTO":
            self.assertEqual(kinds.count("goto_result"), 1)
            self.assertNotIn("set_target", kinds)
        elif method == "B_STEP":
            self.assertEqual(kinds.count("set_target"), 1)
            self.assertNotIn("goto_result", kinds)
        else:  # B_STREAM: the streamed steps + one final target, no goto
            self.assertIn("stream_done", kinds)
            self.assertNotIn("goto_result", kinds)
        # then the return-to-neutral cleanup ran
        self.assertIn("cleanup", kinds)

    def test_each_method_direction_runs_one_move_then_cleanup(self) -> None:
        for method in ("A_GOTO", "B_STEP", "B_STREAM"):
            for direction in ("pos", "neg"):
                with self.subTest(method=method, direction=direction):
                    code, manifest, events = _run(
                        ["--canary", f"{method}:{direction}"])
                    self.assertEqual(code, 0)
                    self.assertEqual(manifest["mode"], "canary")
                    self.assertEqual(manifest["canary"], [method, direction])
                    self.assertEqual(manifest["summary"]["n_planned_trials"], 1)
                    self.assertEqual(manifest["summary"]["n_measured_trials"], 1)
                    cu = manifest["summary"]["cleanup"]
                    self.assertTrue(cu["return_confirmed"])
                    self._assert_one_movement(events, method)

    def test_canary_records_the_kinematics_proof(self) -> None:
        _code, manifest, _ev = _run(["--canary", "A_GOTO:pos"])
        proof = manifest["kinematics_proof"]
        self.assertTrue(proof["ok"])
        self.assertGreater(proof["n_trajectory_points"], 2000)

    def test_canary_target_is_ten_degrees(self) -> None:
        t = MD.canary_trial("B_STEP", "neg")
        self.assertEqual(t.start_deg, 0.0)
        self.assertEqual(t.target_deg, -10.0)


if __name__ == "__main__":
    unittest.main()
