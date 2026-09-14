"""End-to-end session engine with the fake daemon: trials, timeouts, aborts,
retry, cleanup, and full output files."""

from __future__ import annotations

import json
import math
import os
import sys
import tempfile
import time
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from mdiag import trials as TR  # noqa: E402
from mdiag.fake import FakeCapture, FakeMovementClient, SimState  # noqa: E402
from mdiag.report import Recorder  # noqa: E402

import movement_diagnostic as MD  # noqa: E402

FAST = dict(
    setup_min_s=0.15, setup_max_s=0.4, settle_timeout_s=1.5,
    a_goto_duration_s=0.3, b_stream_hz=60.0,
    hold_after_still_s=0.25, hold_hard_max_s=2.5,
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
    time.sleep(0.2)
    sess = MD.DiagnosticSession(cfg, client, cap, rec)
    return sess, sim, cap, rec


def _events(rec) -> list[dict]:
    with open(rec.events_path) as f:
        return [json.loads(x) for x in f if x.strip()]


class SessionTest(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.mkdtemp()

    def _trial(self, **over) -> TR.Trial:
        base = dict(
            trial_id="T1", block="central", family_key="central|pos|B_STEP",
            family_label="central travel 0 -> pos (B_STEP)", direction="pos",
            method="B_STEP", start_deg=0.0, target_deg=30.0, size_deg=30.0,
            occurrence=1, pair_id="P1", order_in_pair=1, n_methods_in_pair=1,
        )
        base.update(over)
        return TR.Trial(**base)

    def test_b_step_trial_records_undershoot(self) -> None:
        sess, sim, cap, rec = _mk(self.tmp)
        sim.set_target_undershoot_deg = 3.5
        try:
            m = sess.run_trial(self._trial(target_deg=45.0))
        finally:
            cap.stop()
        self.assertEqual(m["status"], "ok")
        self.assertTrue(m["settled"])
        # body settles ~3.5 deg short of +45
        self.assertLess(m["endpoint_error_at_still_deg"], -1.5)
        self.assertIsNotNone(m["time_to_stillness_s"])
        self.assertTrue(os.path.isfile(rec.trials_path))

    def test_a_goto_trial_has_uuid_and_status(self) -> None:
        sess, sim, cap, rec = _mk(self.tmp)
        try:
            m = sess.run_trial(self._trial(method="A_GOTO", target_deg=28.0))
        finally:
            cap.stop()
        self.assertEqual(m["status"], "ok")
        self.assertIsNotNone(m["move_uuid"])
        self.assertEqual(m["move_status"], "completed")

    def test_b_stream_trial_steps_and_settles(self) -> None:
        sess, sim, cap, rec = _mk(self.tmp)
        try:
            m = sess.run_trial(self._trial(method="B_STREAM", target_deg=30.0))
        finally:
            cap.stop()
        self.assertEqual(m["status"], "ok")
        acks = [e for e in _events(rec) if e["kind"] == "set_target" or e["kind"] == "stream_done"]
        self.assertTrue(any(e["kind"] == "stream_done" for e in _events(rec)))

    def test_settle_timeout_yields_invalid_cell_not_a_loop(self) -> None:
        sim = SimState()
        sim.noise_deg = 6.0  # body never within 0.25 deg / 0.5 s
        sess, sim, cap, rec = _mk(self.tmp, sim)
        try:
            m = sess.run_trial(self._trial())
        finally:
            cap.stop()
        self.assertEqual(m["status"], "settle_timeout")
        self.assertFalse(m["start_valid"])

    def test_abort_on_body_yaw_beyond_55(self) -> None:
        sess, sim, cap, rec = _mk(self.tmp)
        sim.force_body_yaw_deg = 60.0
        try:
            with self.assertRaises(MD.Aborted):
                sess.run_trial(self._trial())
        finally:
            cap.stop()
        self.assertIsNotNone(sess.aborted)
        self.assertIn("body yaw", sess.aborted["reason"])
        self.assertTrue(any(e["kind"] == "abort" for e in _events(rec)))

    def test_abort_on_motor_mode_change(self) -> None:
        sess, sim, cap, rec = _mk(self.tmp)
        sim.motor_mode = "gravity_compensation"
        try:
            with self.assertRaises(MD.Aborted):
                sess.run_trial(self._trial())
        finally:
            cap.stop()
        self.assertIn("motor_control_mode", sess.aborted["reason"])

    def test_interrupt_flag_stops_the_trial(self) -> None:
        sess, sim, cap, rec = _mk(self.tmp)
        sess.interrupt.set()
        try:
            with self.assertRaises(MD.Aborted):
                sess.run_trial(self._trial())
        finally:
            cap.stop()

    def test_block_retries_invalid_cell_at_most_once(self) -> None:
        sim = SimState()
        sim.noise_deg = 6.0
        sess, sim, cap, rec = _mk(self.tmp, sim)
        block = TR.Block("central", "t", pairs=[
            TR.Pair("P1", "central", "pos", 0.0, 30.0, 1, trials=[self._trial()])
        ])
        try:
            sess.run_block(block)
        finally:
            cap.stop()
        evs = _events(rec)
        retries = [e for e in evs if e["kind"] == "retry"]
        self.assertEqual(len(retries), 1)  # exactly one retry, then give up
        self.assertTrue(any("still invalid after one retry" in n
                            for n in sess.operator_notes))

    def test_cleanup_returns_body_to_zero(self) -> None:
        sess, sim, cap, rec = _mk(self.tmp)
        sim.body_yaw = math.radians(35.0)
        sim.set_target(math.radians(35.0))
        try:
            res = sess.cleanup()
        finally:
            cap.stop()
        self.assertLess(abs(res["body_yaw_after_return_deg"]), 2.5)


class PostWakeCleanupTest(unittest.TestCase):
    """Defect 4: once the robot is awake, every exit runs cleanup + sleep."""

    def _run_with(self, tmp, mutate):
        rc = MD.parse_args(["--dry-run", "--results-dir", tmp, "--only-blocks", "central"])
        for k, v in FAST.items():
            setattr(rc, k, v)
        real_build = MD.build_client

        def _build(cfg):
            cl = real_build(cfg)
            mutate(cl)
            return cl

        MD.build_client = _build
        try:
            code = MD.run(rc)
        finally:
            MD.build_client = real_build
        d = os.path.join(tmp, [x for x in os.listdir(tmp) if x.startswith("movement_")][0])
        manifest = json.loads(open(os.path.join(d, "manifest.json")).read())
        return code, manifest

    def test_precondition_failure_after_wake_still_cleans_up(self) -> None:
        # automatic body yaw sent (fire-and-forget) but NOT applied -> the
        # instrumented state field stays true -> precondition refuses movement
        tmp = tempfile.mkdtemp()
        code, manifest = self._run_with(
            tmp, lambda cl: setattr(cl.sim, "auto_by_apply", False))
        self.assertEqual(code, 1)
        cu = manifest["summary"]["cleanup"]
        self.assertIsNotNone(cu)
        self.assertIn("body_yaw_after_return_deg", cu)
        self.assertTrue(cu["return_confirmed"])
        self.assertEqual(manifest["summary"]["abort"]["reason"],
                         "measurement preconditions not met")
        v = manifest["summary"]["preconditions"]["automatic_body_yaw_verified"]
        self.assertFalse(v["matched"])
        self.assertIs(v["last_value"], True)

    def test_missing_move_updates_after_wake_still_cleans_up(self) -> None:
        tmp = tempfile.mkdtemp()
        code, manifest = self._run_with(tmp, lambda cl: cl.drop_updates())
        self.assertEqual(code, 1)
        self.assertIn("body_yaw_after_return_deg", manifest["summary"]["cleanup"])


class FullRunTest(unittest.TestCase):
    def test_dry_run_one_block_writes_every_output(self) -> None:
        tmp = tempfile.mkdtemp()
        rc = MD.parse_args([
            "--dry-run", "--results-dir", tmp, "--only-blocks", "correction",
        ])
        for k, v in FAST.items():
            setattr(rc, k, v)
        code = MD.run(rc)
        self.assertEqual(code, 0)
        sess_dirs = [d for d in os.listdir(tmp) if d.startswith("movement_")]
        self.assertEqual(len(sess_dirs), 1)
        d = os.path.join(tmp, sess_dirs[0])
        for name in ("manifest.json", "events.jsonl", "samples.jsonl",
                     "trials.json", "summary.md", "summary.csv"):
            self.assertTrue(os.path.isfile(os.path.join(d, name)), name)
        manifest = json.loads(open(os.path.join(d, "manifest.json")).read())
        # correction block = 2 sides * 3 occ * 2 methods = 12 measured trials
        self.assertEqual(manifest["summary"]["n_measured_trials"], 12)
        self.assertEqual(manifest["summary"]["n_planned_trials"], 54)
        self.assertIsNone(manifest["summary"]["abort"])
        # PID recorded as unavailable, not inferred
        self.assertEqual(
            manifest["pid_config"]["active_pid"],
            "unavailable_in_pre_capture_probe",
        )
        # cleanup happened
        self.assertIn("body_yaw_after_return_deg", manifest["summary"]["cleanup"])


if __name__ == "__main__":
    unittest.main()
