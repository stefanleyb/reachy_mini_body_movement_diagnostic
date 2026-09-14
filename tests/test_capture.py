"""``sample_row`` — the pure builder of one 50 Hz target-chain row."""

from __future__ import annotations

import math
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from mdiag.capture import TargetChainCapture, _head_world_yaw, sample_row  # noqa: E402

_CTX = {
    "trial_id": "C_pos_30_B_STEP",
    "block": "central",
    "family_key": "central|pos|B_STEP",
    "method": "B_STEP",
    "direction": "pos",
    "occurrence": 2,
    "pair_id": "C_pos_30",
    "phase": "move",
    "requested_target_rad": math.radians(30.0),
    "command_ack": {"status": "ok"},
    "move_uuid": None,
    "move_status": None,
}


def _state(with_targets: bool = True) -> dict:
    s = {
        "control_mode": "enabled",
        "head_pose": {"x": 0, "y": 0, "z": 0, "roll": 0, "pitch": 0,
                      "yaw": math.radians(2.0)},
        "head_joints": [math.radians(27.5), 0, 0, 0, 0, 0, 0],
        "body_yaw": math.radians(27.5),
        "timestamp": "2026-09-09T10:00:00",
    }
    if with_targets:
        s["target_body_yaw"] = math.radians(30.0)
        s["target_head_joints"] = [math.radians(30.0), 0, 0, 0, 0, 0, 0]
        s["automatic_body_yaw_enabled"] = False
        s["body_motor_diagnostics"] = {
            "ok": True,
            "motor_id": 10,
            "configuration": {"model_number": 1240, "position_p_gain": 200},
            "configuration_fingerprint": "abc123",
            "dynamic": {"goal_present_error_shortest_deg": 2.0},
            "health": {"poll_sequence": 4, "last_poll_ok": True},
            "sample_age_s": 0.01,
        }
    return s


class SampleRowTest(unittest.TestCase):
    def test_full_chain_present(self) -> None:
        row = sample_row(_state(True), _CTX, seq=5, t_mono=123.0, t_wall=1.0)
        for k in (
            "requested_target_body_yaw", "command_ack", "target_body_yaw",
            "target_head_joints_0", "measured_body_yaw", "present_head_joint_0",
            "head_world_yaw", "head_rel_yaw", "control_mode", "daemon_ts",
            "trial_id", "method", "phase", "move_uuid", "move_status", "errors",
        ):
            self.assertIn(k, row)
        self.assertEqual(row["seq"], 5)
        self.assertEqual(row["control_mode"], "enabled")
        self.assertEqual(row["method"], "B_STEP")
        self.assertEqual(row["phase"], "move")
        self.assertTrue(row["target_fields_present"])
        self.assertIs(row["automatic_body_yaw_enabled"], False)
        self.assertTrue(row["body_motor_diagnostics"]["ok"])
        self.assertNotIn("configuration", row["body_motor_diagnostics"])
        self.assertEqual(
            row["body_motor_diagnostics"]["configuration_fingerprint"], "abc123"
        )
        self.assertAlmostEqual(row["target_body_yaw"], math.radians(30.0))
        self.assertAlmostEqual(row["target_head_joints_0"], math.radians(30.0))
        self.assertAlmostEqual(row["measured_body_yaw"], math.radians(27.5))
        self.assertAlmostEqual(row["present_head_joint_0"], math.radians(27.5))
        # head-relative yaw = world head yaw - body yaw
        self.assertAlmostEqual(
            row["head_rel_yaw"], math.radians(2.0) - math.radians(27.5), places=6
        )
        self.assertEqual(row["errors"], [])

    def test_target_fields_absent_marks_unavailable(self) -> None:
        row = sample_row(_state(False), _CTX, seq=0, t_mono=1.0, t_wall=1.0)
        self.assertFalse(row["target_fields_present"])
        self.assertIsNone(row["target_body_yaw"])
        self.assertIsNone(row["target_head_joints_0"])
        self.assertIsNone(row["automatic_body_yaw_enabled"])
        # measured chain still present
        self.assertIsNotNone(row["measured_body_yaw"])

    def test_missing_body_yaw_is_an_error(self) -> None:
        s = _state(True)
        del s["body_yaw"]
        row = sample_row(s, _CTX, seq=0, t_mono=1.0, t_wall=1.0)
        self.assertTrue(any(e["detail"] == "body_yaw missing" for e in row["errors"]))
        self.assertIsNone(row["head_rel_yaw"])

    def test_head_world_yaw_from_matrix_forms(self) -> None:
        # 90 deg rotation about z
        m = [0.0, -1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0,
             0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]
        self.assertAlmostEqual(_head_world_yaw(m), math.pi / 2, places=6)
        self.assertAlmostEqual(
            _head_world_yaw([0, 0, 0, 0, 0, math.radians(15.0)]),
            math.radians(15.0),
        )

    def test_json_serialisable(self) -> None:
        import json

        row = sample_row(_state(True), _CTX, seq=1, t_mono=1.0, t_wall=1.0)
        json.dumps(row)

    def test_configuration_is_persisted_once_outside_sample_rows(self) -> None:
        import json

        with tempfile.TemporaryDirectory() as tmp:
            capture = TargetChainCapture("localhost", 8000, os.path.join(tmp, "samples.jsonl"))
            state = _state(True)
            capture._remember_motor_configuration(state)
            capture._remember_motor_configuration(state)
            with open(capture.motor_configurations_path) as fp:
                saved = json.load(fp)
        self.assertEqual(list(saved), ["abc123"])
        self.assertEqual(saved["abc123"]["configuration"]["model_number"], 1240)
        self.assertEqual(saved["abc123"]["first_seen_poll_sequence"], 4)
        self.assertIsInstance(saved["abc123"]["first_seen_wall_time"], float)


if __name__ == "__main__":
    unittest.main()
