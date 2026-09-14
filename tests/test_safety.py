"""Abort rule (pure) + wake refusal + return-to-zero cleanup via the fake."""

from __future__ import annotations

import math
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from mdiag.fake import FakeMovementClient, SimState  # noqa: E402
from mdiag.safety import (  # noqa: E402
    AbortConfig,
    RETURN_CENTRE_TOL_DEG,
    _confirm_body_centered,
    check_abort,
    safe_return_to_zero,
    sleep_prompt,
    verify_measurement_preconditions,
)

_R = math.radians


def _row(body_deg: float = 10.0, sep_deg: float | None = None,
         errors: list | None = None) -> dict:
    if sep_deg is None:
        sep_deg = -body_deg
    return {
        "measured_body_yaw": _R(body_deg),
        "head_rel_yaw": _R(sep_deg),
        "errors": errors or [],
    }


class CheckAbortTest(unittest.TestCase):
    def test_in_bounds_is_none(self) -> None:
        self.assertIsNone(
            check_abort(_row(30.0), motor_mode="enabled", staleness_s=0.1)
        )

    def test_body_yaw_beyond_55(self) -> None:
        r = check_abort(_row(56.0), motor_mode="enabled", staleness_s=0.0)
        self.assertIn("body yaw", r)

    def test_head_body_separation_beyond_60(self) -> None:
        r = check_abort(_row(10.0, sep_deg=61.0), motor_mode="enabled", staleness_s=0.0)
        self.assertIn("separation", r)

    def test_motor_mode_leaving_enabled(self) -> None:
        r = check_abort(_row(), motor_mode="gravity_compensation", staleness_s=0.0)
        self.assertIn("motor_control_mode", r)

    def test_telemetry_loss(self) -> None:
        r = check_abort(_row(), motor_mode="enabled", staleness_s=2.0)
        self.assertIn("stale", r)

    def test_ignored_command(self) -> None:
        r = check_abort(
            _row(), motor_mode="enabled", staleness_s=0.0,
            last_command_ack={"status": "ignored", "reason": "move_running"},
        )
        self.assertIn("not accepted", r)

    def test_failed_move(self) -> None:
        r = check_abort(_row(), motor_mode="enabled", staleness_s=0.0,
                        move_status="move_failed")
        self.assertIn("move failed", r)

    def test_state_error_in_stream(self) -> None:
        r = check_abort(_row(errors=[{"kind": "state", "detail": "x"}]),
                        motor_mode="enabled", staleness_s=0.0)
        self.assertIn("state error", r)

    def test_custom_bounds_respected(self) -> None:
        cfg = AbortConfig(body_yaw_abort_deg=40.0)
        self.assertIsNotNone(
            check_abort(_row(45.0), motor_mode="enabled", staleness_s=0.0, cfg=cfg)
        )

    def test_no_row_yet_is_tolerated(self) -> None:
        self.assertIsNone(check_abort(None, motor_mode="enabled", staleness_s=0.2))


class PreconditionsTest(unittest.TestCase):
    def test_refuses_when_motors_not_enabled(self) -> None:
        sim = SimState()
        sim.motor_mode = "disabled"
        ok, state = verify_measurement_preconditions(FakeMovementClient(sim))
        self.assertFalse(ok)
        self.assertEqual(state["motor_control_mode_at_start"], "disabled")

    def test_disables_tracking_and_verifies_auto_body_yaw(self) -> None:
        sim = SimState()
        sim.motor_mode = "enabled"
        sim.tracking = True
        sim.auto_body_yaw = True
        cl = FakeMovementClient(sim)
        ok, state = verify_measurement_preconditions(cl)
        self.assertTrue(ok)
        self.assertFalse(sim.tracking)
        self.assertFalse(sim.auto_body_yaw)          # applied disable
        self.assertIn("head_tracking_disable_ack", state)
        # the send is recorded as a SEND, not an acknowledgement
        self.assertFalse(state["automatic_body_yaw_disable_send"]["acknowledged"])
        # and the disable is VERIFIED from the instrumented state stream
        self.assertTrue(state["automatic_body_yaw_verified"]["matched"])


class CleanupTest(unittest.TestCase):
    def test_stationary_body_inside_four_degrees_is_safe_to_sleep(self) -> None:
        sim = SimState()
        sim.body_yaw = _R(3.9)
        sim.force_body_yaw_deg = 3.9
        cl = FakeMovementClient(sim)
        out = _confirm_body_centered(
            cl, dry_run=True, still_window_s=0.08, timeout_s=0.5
        )
        self.assertEqual(RETURN_CENTRE_TOL_DEG, 4.0)
        self.assertTrue(out["confirmed"])
        self.assertTrue(out["still"])
        self.assertTrue(out["within_tol"])

    def test_stationary_body_outside_four_degrees_still_blocks_sleep(self) -> None:
        sim = SimState()
        sim.body_yaw = _R(4.1)
        sim.force_body_yaw_deg = 4.1
        cl = FakeMovementClient(sim)
        out = _confirm_body_centered(
            cl, dry_run=True, still_window_s=0.08, timeout_s=0.2
        )
        self.assertFalse(out["confirmed"])
        self.assertTrue(out["still"])
        self.assertFalse(out["within_tol"])

    def test_return_to_zero_from_a_turned_body_confirms(self) -> None:
        sim = SimState()
        sim.motor_mode = "enabled"
        sim.body_yaw = _R(40.0)
        sim.set_target(_R(40.0))
        cl = FakeMovementClient(sim)
        out = safe_return_to_zero(cl, dry_run=True)
        self.assertEqual(out["stop_move"], "sent")
        self.assertTrue(out["return_confirmed"])
        self.assertFalse(out["cleanup_failed"])
        self.assertLess(abs(out["body_yaw_after_return_deg"]), 2.0)
        self.assertTrue(out["return_confirm"]["still"])

    def test_cleanup_fails_when_return_move_has_no_effect(self) -> None:
        sim = SimState()
        sim.motor_mode = "enabled"
        sim.body_yaw = _R(40.0)
        sim.force_body_yaw_deg = 40.0          # the return goto cannot move it
        cl = FakeMovementClient(sim)
        out = safe_return_to_zero(cl, dry_run=True, confirm_timeout_s=1.0)
        self.assertFalse(out["return_confirmed"])
        self.assertTrue(out["cleanup_failed"])
        self.assertEqual(out["stop_move_after_unconfirmed"], "sent")
        self.assertGreater(abs(out["body_yaw_after_return_deg"]), 30.0)

    def test_cleanup_fails_with_update_stream_down_and_body_off_centre(self) -> None:
        # the review's repro: stream dropped, await_goto returns 'unknown' at
        # once; without an independent confirm this used to proceed as centred.
        sim = SimState()
        sim.motor_mode = "enabled"
        sim.body_yaw = _R(40.0)
        sim.force_body_yaw_deg = 39.98
        cl = FakeMovementClient(sim)
        cl.drop_updates()
        out = safe_return_to_zero(cl, dry_run=True, confirm_timeout_s=1.0)
        self.assertEqual(out["return_goto_status"], "unknown")
        self.assertTrue(out["cleanup_failed"])
        self.assertFalse(out["return_confirmed"])

    def test_sleep_prompt_blocks_sleep_when_cleanup_failed(self) -> None:
        sim = SimState()
        sim.motor_mode = "enabled"
        cl = FakeMovementClient(sim)
        cl._slept = False
        orig = cl.goto_sleep_motion

        def _spy():
            cl._slept = True
            return orig()

        cl.goto_sleep_motion = _spy
        sleep_prompt(cl, {"cleanup_failed": True, "body_yaw_after_return_deg": 39.9,
                          "return_confirm": {"detail": "not confirmed"}},
                     dry_run=False)
        self.assertFalse(cl._slept)
        self.assertEqual(sim.motor_mode, "enabled")  # motors NOT disabled

    def test_sleep_prompt_proceeds_when_cleanup_confirmed(self) -> None:
        sim = SimState()
        sim.motor_mode = "enabled"
        cl = FakeMovementClient(sim)
        sleep_prompt(cl, {"cleanup_failed": False, "return_confirmed": True},
                     dry_run=True)  # dry_run stops before the actual disable
        # no exception, and it did not hit the blocked branch


if __name__ == "__main__":
    unittest.main()
