"""Regression tests for the pre-robot-review blockers:

* authoritative goto completion (no completion inferred from the running list);
* continuous safety monitoring during setup + measured gotos;
* automatic body yaw: fire-and-forget send + verified-disabled-from-the-stream;
* the move-updates stream is required.
"""

from __future__ import annotations

import math
import os
import sys
import tempfile
import time
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from mdiag.fake import FakeCapture, FakeMovementClient, SimState  # noqa: E402
from mdiag.report import Recorder  # noqa: E402
from mdiag.safety import (  # noqa: E402
    AbortMonitor,
    verify_measurement_preconditions,
)

import movement_diagnostic as MD  # noqa: E402

FAST = dict(
    setup_min_s=0.15, setup_max_s=0.4, settle_timeout_s=1.5,
    a_goto_duration_s=0.3, b_stream_hz=60.0,
    hold_after_still_s=0.2, hold_hard_max_s=2.0,
)


def _mk(tmp, sim=None):
    sim = sim or SimState()
    sim.motor_mode = "enabled"
    cfg = MD.RunConfig(dry_run=True, results_dir=tmp, **FAST)
    cfg._sim = sim  # type: ignore[attr-defined]
    client = FakeMovementClient(sim)
    rec = Recorder(tmp, cfg.as_dict())
    cap = FakeCapture(sim, rec.samples_path)
    cap.start()
    time.sleep(0.15)
    sess = MD.DiagnosticSession(cfg, client, cap, rec)
    return sess, sim, client, cap, rec


def _trial(**over):
    base = dict(
        trial_id="T1", block="central", family_key="central|pos|A_GOTO",
        family_label="central travel 0 -> pos (A_GOTO)", direction="pos",
        method="A_GOTO", start_deg=10.0, target_deg=30.0, size_deg=20.0,
        occurrence=1, pair_id="P1", order_in_pair=1, n_methods_in_pair=1,
    )
    base.update(over)
    from mdiag import trials as TR
    return TR.Trial(**base)


class AutoBodyYawPreconditionTest(unittest.TestCase):
    """Send fire-and-forget, then verify `automatic_body_yaw_enabled == false`
    from the instrumented state stream (not from the send result)."""

    def _client(self, **sim_kw):
        sim = SimState()
        sim.motor_mode = "enabled"
        for k, v in sim_kw.items():
            setattr(sim, k, v)
        return FakeMovementClient(sim), sim

    def test_send_then_verified_false_passes(self) -> None:
        cl, sim = self._client()
        ok, state = verify_measurement_preconditions(cl)
        self.assertTrue(ok, state)
        self.assertEqual(state["automatic_body_yaw_disable_send"]["acknowledged"], False)
        self.assertTrue(state["automatic_body_yaw_verified"]["matched"])
        self.assertIs(state["automatic_body_yaw_verified"]["last_value"], False)
        self.assertFalse(sim.auto_body_yaw)  # applied

    def test_send_exception_fails_before_movement(self) -> None:
        cl, sim = self._client(sdk_ws_broken=True)
        ok, state = verify_measurement_preconditions(cl)
        self.assertFalse(ok)
        self.assertIn("automatic_body_yaw_disable_send_error", state)
        self.assertNotIn("automatic_body_yaw_verified", state)  # never got that far

    def test_missing_field_fails_before_movement(self) -> None:
        cl, sim = self._client(emit_auto_body_yaw=False)
        ok, state = verify_measurement_preconditions(cl)
        self.assertFalse(ok)
        v = state["automatic_body_yaw_verified"]
        self.assertFalse(v["matched"])
        self.assertFalse(v["field_present"])
        self.assertIn("missing", v["reason"])

    def test_null_field_value_fails_before_movement(self) -> None:
        # shim present but the applied state could not be read -> serialised null
        cl, sim = self._client(auto_body_yaw=None, auto_by_apply=False)
        ok, state = verify_measurement_preconditions(cl)
        self.assertFalse(ok)
        v = state["automatic_body_yaw_verified"]
        self.assertFalse(v["matched"])
        self.assertTrue(v["field_present"])   # the key is there...
        self.assertIsNone(v["last_value"])    # ...but it is null, not a bool

    def test_field_stays_true_until_timeout_fails(self) -> None:
        # command sent but the daemon does not apply it -> field stays true
        cl, sim = self._client(auto_by_apply=False)
        t0 = time.monotonic()
        ok, state = verify_measurement_preconditions(cl)
        self.assertFalse(ok)
        v = state["automatic_body_yaw_verified"]
        self.assertFalse(v["matched"])
        self.assertIs(v["last_value"], True)          # reports APPLIED state, not requested
        self.assertGreaterEqual(time.monotonic() - t0, 0.5)  # it actually waited

    def test_stale_no_state_samples_fails(self) -> None:
        cl, sim = self._client(state_frozen=True)
        ok, state = verify_measurement_preconditions(cl)
        self.assertFalse(ok)
        v = state["automatic_body_yaw_verified"]
        self.assertFalse(v["matched"])
        self.assertTrue(v["stale"])
        self.assertEqual(v["n_frames"], 0)

    def test_unreadable_state_stream_fails(self) -> None:
        cl, sim = self._client(state_stream_broken=True)
        ok, state = verify_measurement_preconditions(cl)
        self.assertFalse(ok)
        self.assertIn("unreadable", state["automatic_body_yaw_verified"]["reason"])

    def test_field_reflects_applied_not_requested(self) -> None:
        # explicit: requested False, applied stays True -> the verified value
        # must be True (applied), which fails the precondition
        cl, sim = self._client(auto_by_apply=False)
        cl.set_automatic_body_yaw(False)
        r = cl.await_instrumented_field("automatic_body_yaw_enabled", False,
                                       timeout_s=0.6)
        self.assertFalse(r["matched"])
        self.assertIs(r["last_value"], True)


class PreconditionMoveUpdatesTest(unittest.TestCase):
    def test_missing_move_updates_stream_fails_precondition(self) -> None:
        sim = SimState()
        sim.motor_mode = "enabled"
        cl = FakeMovementClient(sim)
        cl.drop_updates()
        ok, state = verify_measurement_preconditions(cl)
        self.assertFalse(ok)
        self.assertIn("move_updates_error", state)


class AbortMonitorTest(unittest.TestCase):
    def test_monitor_aborts_when_updates_stream_drops(self) -> None:
        tmp = tempfile.mkdtemp()
        sess, sim, client, cap, rec = _mk(tmp)
        try:
            self.assertIsNone(sess.monitor.poll())
            client.drop_updates()
            self.assertIn("move-updates stream unavailable", sess.monitor.poll())
        finally:
            cap.stop()


class GotoCompletionTest(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.mkdtemp()

    def test_failed_goto_aborts_not_completes(self) -> None:
        sess, sim, client, cap, rec = _mk(self.tmp)
        client.next_goto_result = "failed"
        try:
            with self.assertRaises(MD.Aborted):
                sess.run_trial(_trial())
        finally:
            cap.stop()
        self.assertIn("failed", sess.aborted["reason"])

    def test_cancelled_goto_aborts(self) -> None:
        sess, sim, client, cap, rec = _mk(self.tmp)
        client.next_goto_result = "cancelled"
        try:
            with self.assertRaises(MD.Aborted):
                sess.run_trial(_trial())
        finally:
            cap.stop()
        self.assertIn("cancelled", sess.aborted["reason"])

    def test_unknown_when_updates_unavailable_never_completes(self) -> None:
        sess, sim, client, cap, rec = _mk(self.tmp)
        client._updates_available = False  # stream down from the start
        try:
            with self.assertRaises(MD.Aborted):
                sess.run_trial(_trial())
        finally:
            cap.stop()
        self.assertRegex(sess.aborted["reason"], r"unknown|move-updates")

    def test_await_goto_returns_unknown_not_completed_without_stream(self) -> None:
        sim = SimState()
        cl = FakeMovementClient(sim)
        cl._updates_available = False
        started = cl.start_goto_body_yaw(math.radians(20.0), duration=0.1)
        status = cl.await_goto(started["uuid"], timeout=1.0)
        self.assertEqual(status, "unknown")

    def test_setup_goto_failure_aborts_before_measurement(self) -> None:
        sess, sim, client, cap, rec = _mk(self.tmp)
        client.next_goto_result = "failed"  # the very first (setup) goto fails
        try:
            with self.assertRaises(MD.Aborted):
                sess.run_trial(_trial(start_deg=20.0))
        finally:
            cap.stop()
        self.assertEqual(sess.aborted["phase"], "setup")


class ContinuousMonitoringTest(unittest.TestCase):
    def test_bounds_breached_during_a_goto_aborts_mid_move(self) -> None:
        tmp = tempfile.mkdtemp()
        sess, sim, client, cap, rec = _mk(tmp)
        # make the measured goto long, then force an out-of-bounds body yaw
        # while it is still "running" -> the poll_cb must catch it
        sess.cfg.a_goto_duration_s = 2.0
        import threading

        def _breach():
            time.sleep(0.4)
            sim.force_body_yaw_deg = 62.0

        threading.Thread(target=_breach, daemon=True).start()
        t0 = time.monotonic()
        try:
            with self.assertRaises(MD.Aborted):
                sess.run_trial(_trial(start_deg=0.0, target_deg=30.0))
        finally:
            cap.stop()
        # aborted well before the 2.0 s goto would have finished
        self.assertLess(time.monotonic() - t0, 1.8)
        self.assertIn("body yaw", sess.aborted["reason"])


if __name__ == "__main__":
    unittest.main()
