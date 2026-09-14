"""The 2026-09-10 correction: every body command carries a canonical upright
head pose; the safety monitor and the metrics see the complete head pose.
"""

from __future__ import annotations

import math
import os
import sys
import tempfile
import time
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from mdiag import trials as TR  # noqa: E402
from mdiag.capture import sample_row  # noqa: E402
from mdiag.client import MovementClient  # noqa: E402
from mdiag.fake import FakeCapture, FakeMovementClient, SimState  # noqa: E402
from mdiag.kinematics_check import (  # noqa: E402
    NEUTRAL_STEWART_JOINTS,
    evaluate_head_canonical_safety,
)
from mdiag.metrics import TrialContext, derive_trial_metrics  # noqa: E402
from mdiag.report import Recorder  # noqa: E402
from mdiag.safety import AbortMonitor, check_canonical_head_abort  # noqa: E402

import movement_diagnostic as MD  # noqa: E402

_R = math.radians


class _RecordingClient(MovementClient):
    """Real client wiring, but capture the wire payloads instead of HTTP."""

    def __init__(self) -> None:
        super().__init__("127.0.0.1", 8000)
        self.posts: list[tuple[str, dict]] = []

    def _post(self, path, body=None):  # type: ignore[override]
        self.posts.append((path, body))
        if path == "/api/move/goto":
            return {"uuid": "u-goto"}
        return {"status": "ok"}

    def _get(self, path):  # type: ignore[override]
        raise AssertionError("no GET expected in these tests")


# --------------------------------------------------------------------------
# 1. every real client body command carries the matching canonical head pose
# --------------------------------------------------------------------------

class ClientCanonicalHeadTest(unittest.TestCase):
    def test_goto_sends_head_pose_and_body_yaw_together(self) -> None:
        cl = _RecordingClient()
        cl.start_goto_body_yaw(_R(37.0), duration=1.5)
        path, body = cl.posts[-1]
        self.assertEqual(path, "/api/move/goto")
        self.assertIn("head_pose", body)
        self.assertIsNotNone(body["head_pose"])          # never head=None
        hp = body["head_pose"]
        self.assertEqual((hp["x"], hp["y"], hp["z"], hp["roll"], hp["pitch"]),
                         (0.0, 0.0, 0.0, 0.0, 0.0))
        self.assertAlmostEqual(hp["yaw"], _R(37.0))       # world head yaw == body yaw
        self.assertAlmostEqual(body["body_yaw"], _R(37.0))

    def test_set_target_sends_target_head_pose_and_body_yaw_together(self) -> None:
        cl = _RecordingClient()
        cl.set_body_target(_R(-22.0))
        path, body = cl.posts[-1]
        self.assertEqual(path, "/api/move/set_target")
        self.assertIn("target_head_pose", body)
        self.assertIsNotNone(body["target_head_pose"])
        self.assertAlmostEqual(body["target_head_pose"]["yaw"], _R(-22.0))
        self.assertAlmostEqual(body["target_body_yaw"], _R(-22.0))

    def test_hold_alias_is_also_coordinated(self) -> None:
        cl = _RecordingClient()
        cl.set_body_yaw_hold(_R(15.0))
        _p, body = cl.posts[-1]
        self.assertAlmostEqual(body["target_head_pose"]["yaw"], _R(15.0))

    def test_no_body_command_path_omits_the_head(self) -> None:
        """setup goto, measured goto, one-shot set_target, every streamed step,
        the hold and the return-to-zero — none pass head=None."""
        cl = _RecordingClient()
        cl.start_goto_body_yaw(0.0, duration=2.0)                 # setup / return
        cl.start_goto_body_yaw(_R(45.0), duration=1.5)            # measured A
        cl.set_body_target(_R(45.0))                              # B one-shot / hold
        for v in (1, 2, 3, 4, 5):
            cl.set_body_target(_R(v))                             # streamed steps
        for path, body in cl.posts:
            key = "head_pose" if path.endswith("/goto") else "target_head_pose"
            self.assertIn(key, body, path)
            self.assertIsNotNone(body[key], path)
            # yaw of the head command always equals the commanded body yaw
            byaw = body.get("body_yaw", body.get("target_body_yaw"))
            self.assertAlmostEqual(body[key]["yaw"], byaw)


# --------------------------------------------------------------------------
# 3. streamed commands move head yaw and body yaw together
# --------------------------------------------------------------------------

class StreamCoordinatedTest(unittest.TestCase):
    def test_stream_steps_each_carry_a_matching_head_pose(self) -> None:
        cl = _RecordingClient()
        for step_rad in MD._stream_steps(0.0, 6.0):
            cl.set_body_target(step_rad)
        yaws = [(b["target_head_pose"]["yaw"], b["target_body_yaw"]) for _p, b in cl.posts]
        self.assertEqual(len(yaws), 6)
        for head_yaw, body_yaw in yaws:
            self.assertAlmostEqual(head_yaw, body_yaw)
        # and they actually advance toward the target, not stay at 0
        self.assertGreater(yaws[-1][0], yaws[0][0])


# --------------------------------------------------------------------------
# 4. the fake models a head that stays straight relative to the body
# --------------------------------------------------------------------------

class FakeHeadModelTest(unittest.TestCase):
    def test_head_world_yaw_tracks_body_not_fixed_at_zero(self) -> None:
        sim = SimState()
        sim.body_yaw = _R(40.0)
        st = sim.snapshot_state()
        self.assertAlmostEqual(st["head_pose"]["yaw"], _R(40.0), places=3)  # not 0
        self.assertAlmostEqual(st["head_pose"]["pitch"], 0.0)
        self.assertAlmostEqual(st["head_pose"]["roll"], 0.0)
        self.assertEqual(len(st["head_joints"]), 7)
        self.assertEqual(len(st["target_head_joints"]), 7)
        for j, n in zip(st["head_joints"][1:], NEUTRAL_STEWART_JOINTS):
            self.assertAlmostEqual(j, n)
        # head-relative yaw ~ 0
        row = sample_row(st, {}, seq=0, t_mono=0.0, t_wall=0.0)
        self.assertLess(abs(row["head_rel_yaw"]), 1e-6)


# --------------------------------------------------------------------------
# 5. full head pose + all joints written to every sample
# --------------------------------------------------------------------------

class CaptureCompletePoseTest(unittest.TestCase):
    def test_sample_row_has_full_pose_and_all_joints(self) -> None:
        sim = SimState()
        sim.body_yaw = _R(12.0)
        row = sample_row(sim.snapshot_state(), {}, seq=1, t_mono=1.0, t_wall=1.0)
        for k in ("x", "y", "z", "roll", "pitch", "yaw"):
            self.assertIn(k, row["present_head_pose"])
        self.assertEqual(len(row["present_head_joints"]), 7)
        self.assertEqual(len(row["target_head_joints"]), 7)
        self.assertTrue(row["head_pose_complete"])
        self.assertEqual(row["errors"], [])

    def test_missing_head_pose_marks_incomplete_and_errors(self) -> None:
        sim = SimState()
        sim.drop_head_telemetry = True
        row = sample_row(sim.snapshot_state(), {}, seq=1, t_mono=1.0, t_wall=1.0)
        self.assertFalse(row["head_pose_complete"])
        self.assertIsNone(row["present_head_joints"])
        self.assertTrue(any("head pose" in e["detail"] for e in row["errors"]))


# --------------------------------------------------------------------------
# 6 + 7. missing head telemetry / injected deviations abort at a safety poll
# --------------------------------------------------------------------------

def _mk_session(tmp, sim):
    sim.motor_mode = "enabled"
    cfg = MD.RunConfig(dry_run=True, results_dir=tmp)
    client = FakeMovementClient(sim)
    rec = Recorder(tmp, cfg.as_dict())
    cap = FakeCapture(sim, rec.samples_path)
    cap.start()
    time.sleep(0.15)
    return AbortMonitor(client, cap), cap


class CanonicalHeadAbortTest(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.mkdtemp()

    def _poll_reason(self, sim, *, phase: str | None = None) -> str | None:
        mon, cap = _mk_session(self.tmp, sim)
        try:
            if phase is not None:
                cap.set_context(phase=phase)
            time.sleep(0.1)
            return mon.poll()
        finally:
            cap.stop()

    def test_missing_head_telemetry_aborts(self) -> None:
        sim = SimState()
        sim.drop_head_telemetry = True
        self.assertIsNotNone(self._poll_reason(sim))

    def test_injected_head_pitch_aborts(self) -> None:
        sim = SimState()
        sim.inject_head_pitch_deg = 25.0
        self.assertIn("pitch", self._poll_reason(sim) or "")

    def test_injected_head_roll_aborts(self) -> None:
        sim = SimState()
        sim.inject_head_roll_deg = 25.0
        self.assertIn("roll", self._poll_reason(sim) or "")

    def test_injected_head_translation_aborts(self) -> None:
        sim = SimState()
        sim.inject_head_xyz_m = (0.05, 0.0, 0.0)
        self.assertIn("translation", self._poll_reason(sim) or "")

    def test_injected_head_relative_yaw_aborts(self) -> None:
        sim = SimState()
        sim.inject_head_rel_yaw_deg = 30.0
        self.assertIn("yaw", self._poll_reason(sim) or "")

    def test_in_motion_stewart_target_deviation_does_not_abort_safe_head(self) -> None:
        sim = SimState()
        sim.inject_stewart_target_dev_rad = 0.2
        self.assertIsNone(self._poll_reason(sim, phase="move"))

    def test_settled_stewart_target_deviation_aborts(self) -> None:
        sim = SimState()
        sim.inject_stewart_target_dev_rad = 0.2
        self.assertIn("Stewart", self._poll_reason(sim, phase="hold") or "")

    def test_canonical_pose_does_not_abort(self) -> None:
        sim = SimState()
        sim.body_yaw = _R(30.0)   # head follows -> rel yaw ~ 0, still canonical
        self.assertIsNone(self._poll_reason(sim))

    def test_pure_checker_tolerates_no_row(self) -> None:
        self.assertIsNone(check_canonical_head_abort(None))


# --------------------------------------------------------------------------
# 8. an unsafe full-head pose can never yield trial status 'ok'
# --------------------------------------------------------------------------

class UnsafeHeadNeverOkTest(unittest.TestCase):
    def _ctx(self) -> TrialContext:
        return TrialContext(
            trial_id="T", method="B_STEP", block="central",
            family_key="central|pos|B_STEP", direction="pos",
            start_deg=0.0, target_deg=10.0, occurrence=1, pair_id="P",
            t_cmd_mono=0.0,
        )

    def _samples(self, *, pitch_deg: float) -> list[dict]:
        out = []
        for i in range(60):
            t = i * 0.02
            body = _R(10.0) * min(1.0, t / 0.5)
            st = {
                "control_mode": "enabled",
                "body_yaw": body,
                "head_pose": {"x": 0.0, "y": 0.0, "z": 0.0, "roll": 0.0,
                              "pitch": _R(pitch_deg), "yaw": body},
                "head_joints": [body] + list(NEUTRAL_STEWART_JOINTS),
                "target_body_yaw": _R(10.0),
                "target_head_joints": [_R(10.0)] + list(NEUTRAL_STEWART_JOINTS),
                "timestamp": "2026-09-10T00:00:00Z",
            }
            out.append(sample_row(st, {}, seq=i, t_mono=t, t_wall=t))
        return out

    def test_clean_pose_is_ok_but_pitched_pose_is_unsafe(self) -> None:
        ok_m = derive_trial_metrics(self._samples(pitch_deg=0.0), self._ctx())
        self.assertEqual(ok_m["status"], "ok")
        self.assertIs(ok_m["head_pose_safe"], True)

        bad_m = derive_trial_metrics(self._samples(pitch_deg=25.0), self._ctx())
        self.assertEqual(bad_m["status"], "unsafe_head_pose")
        self.assertIs(bad_m["head_pose_safe"], False)
        self.assertGreater(bad_m["head_canonical_max_pitch_deg"], 20.0)


class EvaluateHeadSafetyUnitTest(unittest.TestCase):
    def test_expect_target_stewart_flags_a_vanished_field(self) -> None:
        row = sample_row(
            {"body_yaw": 0.0,
             "head_pose": {"x": 0, "y": 0, "z": 0, "roll": 0, "pitch": 0, "yaw": 0},
             "head_joints": [0.0] + list(NEUTRAL_STEWART_JOINTS)},
            {}, seq=0, t_mono=0.0, t_wall=0.0,
        )
        self.assertTrue(evaluate_head_canonical_safety(row)["ok"])
        self.assertFalse(
            evaluate_head_canonical_safety(row, expect_target_stewart=True)["ok"]
        )


if __name__ == "__main__":
    unittest.main()
