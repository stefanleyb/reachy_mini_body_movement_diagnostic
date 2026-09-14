"""The guard rules and the restore contract for the position-I-gain experiment."""

from __future__ import annotations

import math
import os
import sys
import time
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from mdiag import pid_write  # noqa: E402
from mdiag.hunting import (  # noqa: E402
    HuntingConfig,
    check_effort,
    count_reversals,
    is_hunting,
)


def _runner_source() -> str:
    """The runner's own source, for tests that assert on its structure.

    A plain ``open(...).read()`` leaks the handle and fills the test output with
    ResourceWarnings, which is how a real failure got buried once already.
    """
    import pid_experiment
    with open(pid_experiment.__file__.replace(".pyc", ".py")) as fh:
        return fh.read()



def _series(values, *, hz=50.0, t0=1000.0):
    return [(t0 + i / hz, v) for i, v in enumerate(values)]


class HuntingRuleTest(unittest.TestCase):
    def test_settling_monotonically_is_not_hunting(self) -> None:
        s = _series([10.0 - 3.0 * (0.7 ** i) for i in range(100)])
        self.assertIsNone(is_hunting(s, now=s[-1][0]))

    def test_single_overshoot_is_not_hunting(self) -> None:
        s = _series([0, 4, 8, 11, 12, 11.5, 11.0, 10.6, 10.3, 10.1] + [10.0] * 90)
        self.assertIsNone(is_hunting(s, now=s[-1][0]))

    def test_sustained_oscillation_is_hunting(self) -> None:
        vals = []
        for i in range(100):
            vals.append(10.0 + (1.0 if (i // 6) % 2 == 0 else -1.0))
        s = _series(vals)
        self.assertIsNotNone(is_hunting(s, now=s[-1][0]))

    def test_encoder_noise_below_the_threshold_is_ignored(self) -> None:
        vals = [10.0 + (0.05 if i % 2 else -0.05) for i in range(100)]
        s = _series(vals)
        self.assertIsNone(is_hunting(s, now=s[-1][0]))

    def test_too_few_samples_never_reports(self) -> None:
        self.assertIsNone(is_hunting(_series([0, 5, 0, 5]), now=2000.0))

    def test_only_the_recent_window_counts(self) -> None:
        old = [(900.0 + i * 0.02, 10.0 + (1 if (i // 6) % 2 else -1)) for i in range(100)]
        self.assertIsNone(is_hunting(old, now=1000.0))

    def test_reversal_counter(self) -> None:
        self.assertEqual(count_reversals([0, 1, 2, 3]), 0)
        self.assertEqual(count_reversals([0, 2, 0, 2, 0]), 3)


class EffortGuardTest(unittest.TestCase):
    def test_temperature_aborts(self) -> None:
        self.assertIsNotNone(check_effort([], 55, now=0.0))
        self.assertIsNone(check_effort([], 40, now=0.0))

    def test_sustained_high_pwm_aborts(self) -> None:
        s = [(1000.0 + i * 0.1, 700) for i in range(40)]
        self.assertIsNotNone(check_effort(s, 35, now=s[-1][0]))

    def test_brief_high_pwm_is_allowed(self) -> None:
        s = [(1000.0 + i * 0.1, 700) for i in range(5)]
        self.assertIsNone(check_effort(s, 35, now=s[-1][0]))

    def test_normal_pwm_is_allowed(self) -> None:
        s = [(1000.0 + i * 0.1, 120) for i in range(40)]
        self.assertIsNone(check_effort(s, 35, now=s[-1][0]))


class _FakeClient:
    """Reports whatever gain the fake motor holds, in the REAL envelope shape.

    ``MovementClient.read_instrumented_field`` returns
    ``{"present":…, "value": <snapshot>, "n_frames":…}`` — not the bare snapshot.
    Reading the wrapper as if it were the snapshot silently yields no data, which
    on the live robot meant the gains could not be read and, worse, the PWM and
    temperature guards saw nothing.
    """

    def __init__(self, gain=0, wrapped=True):
        self.gain = gain
        self.wrapped = wrapped

    def _snapshot(self):
        return {"ok": True, "motor_id": 10,
                "configuration": {"position_p_gain": 200,
                                  "position_i_gain": self.gain,
                                  "position_d_gain": 0},
                "dynamic": {"present_pwm_raw": 12, "present_temperature_c": 33,
                            "in_position": True,
                            "goal_present_error_shortest_deg": 0.0}}

    def read_instrumented_field(self, field, timeout_s=2.0):
        snap = self._snapshot()
        if not self.wrapped:
            return snap
        return {"present": True, "value": snap, "n_frames": 48}


class EnvelopeTest(unittest.TestCase):
    """The regression that stopped the first live attempt."""

    def test_unwraps_the_client_envelope(self) -> None:
        snap = pid_write.motor_snapshot(_FakeClient(0)._snapshot())
        self.assertIsNotNone(snap)
        wrapped = {"present": True, "value": _FakeClient(0)._snapshot(), "n_frames": 3}
        self.assertEqual(pid_write.motor_snapshot(wrapped), snap)

    def test_rejects_absent_or_failed_snapshots(self) -> None:
        self.assertIsNone(pid_write.motor_snapshot(None))
        self.assertIsNone(pid_write.motor_snapshot({"present": False, "value": None}))
        self.assertIsNone(pid_write.motor_snapshot({"ok": False, "error": "x"}))
        self.assertIsNone(pid_write.motor_snapshot(
            {"present": True, "value": {"ok": False}, "n_frames": 1}))

    def test_reads_gains_through_the_real_envelope(self) -> None:
        gains = pid_write.read_position_gains(_FakeClient(0))
        self.assertEqual(gains, {"position_p_gain": 200,
                                 "position_i_gain": 0, "position_d_gain": 0})


class WriteContractTest(unittest.TestCase):
    def test_only_the_i_gain_register_is_reachable(self) -> None:
        self.assertEqual(pid_write.POSITION_I_GAIN_ADDRESS, 82)
        self.assertEqual(pid_write.POSITION_I_GAIN_SIZE, 2)

    def test_out_of_range_gain_is_refused_before_any_packet(self) -> None:
        sent = []
        orig = pid_write._send_raw
        pid_write._send_raw = lambda *a, **k: sent.append(a) or b""
        try:
            with self.assertRaises(pid_write.PidWriteError):
                pid_write.write_position_i_gain("h", 1, 10, -1, client=_FakeClient())
            with self.assertRaises(pid_write.PidWriteError):
                pid_write.write_position_i_gain(
                    "h", 1, 10, pid_write.POSITION_I_GAIN_MAX + 1, client=_FakeClient())
        finally:
            pid_write._send_raw = orig
        self.assertEqual(sent, [], "a rejected value must never reach the wire")

    def test_write_is_not_believed_without_telemetry_confirmation(self) -> None:
        orig_send, orig_to = pid_write._send_raw, pid_write.VERIFY_TIMEOUT_S
        pid_write._send_raw = lambda *a, **k: b""
        pid_write.VERIFY_TIMEOUT_S = 0.4
        try:
            # the fake motor never changes, so verification must fail
            with self.assertRaises(pid_write.PidWriteError):
                pid_write.write_position_i_gain("h", 1, 10, 200, client=_FakeClient(0))
        finally:
            pid_write._send_raw, pid_write.VERIFY_TIMEOUT_S = orig_send, orig_to

    def test_session_restores_baseline_on_exception(self) -> None:
        client = _FakeClient(0)
        orig = pid_write._send_raw

        def fake_send(host, port, packet, timeout=5.0):
            client.gain = packet[10] | (packet[11] << 8)   # apply the write
            return b""

        pid_write._send_raw = fake_send
        try:
            with self.assertRaises(RuntimeError):
                with pid_write.PositionIGainSession(
                        "h", 1, 10, 200, client=client, log=lambda *a: None) as s:
                    self.assertEqual(client.gain, 200)
                    raise RuntimeError("move failed")
            self.assertEqual(client.gain, 0, "baseline must be restored on exception")
        finally:
            pid_write._send_raw = orig

    def test_restore_is_idempotent(self) -> None:
        client = _FakeClient(0)
        orig = pid_write._send_raw

        def fake_send(host, port, packet, timeout=5.0):
            client.gain = packet[10] | (packet[11] << 8)
            return b""

        pid_write._send_raw = fake_send
        try:
            with pid_write.PositionIGainSession(
                    "h", 1, 10, 150, client=client, log=lambda *a: None) as s:
                pass
            self.assertTrue(s.restored)
            self.assertEqual(client.gain, 0)
            self.assertTrue(s.restore())          # second call is a no-op
            self.assertEqual(client.gain, 0)
        finally:
            pid_write._send_raw = orig


class OvershootMetricTest(unittest.TestCase):
    """Endpoint-only measurement hid the body running past its target."""

    def _trace(self, values):
        return [(i * 0.02, v) for i, v in enumerate(values)]

    def test_overshoot_is_measured_even_when_it_settles_perfectly(self) -> None:
        from mdiag.hunting import settle_profile
        # ends exactly on target, but went 4 deg past on the way
        s = self._trace([0, 10, 25, 38, 44, 43, 41.5, 40.6, 40.1] + [40.0] * 40)
        p = settle_profile(s, 0, 40)
        self.assertAlmostEqual(p["overshoot_deg"], 4.0)
        self.assertGreaterEqual(p["crossings"], 1)

    def test_clean_approach_reports_no_overshoot(self) -> None:
        from mdiag.hunting import settle_profile
        s = self._trace([0, 10, 25, 35, 38.5, 39.5, 39.9] + [40.0] * 40)
        self.assertEqual(settle_profile(s, 0, 40)["overshoot_deg"], 0.0)
        self.assertEqual(settle_profile(s, 0, 40)["crossings"], 0)

    def test_undershoot_is_not_reported_as_overshoot(self) -> None:
        from mdiag.hunting import settle_profile
        s = self._trace([0, 10, 25, 34, 37, 37.4] + [37.5] * 40)
        self.assertEqual(settle_profile(s, 0, 40)["overshoot_deg"], 0.0)

    def test_works_for_negative_direction_moves(self) -> None:
        from mdiag.hunting import settle_profile
        s = self._trace([0, -10, -25, -38, -44, -42, -40.5] + [-40.0] * 40)
        self.assertAlmostEqual(settle_profile(s, 0, -40)["overshoot_deg"], 4.0)

    def test_empty_trace_is_safe(self) -> None:
        from mdiag.hunting import settle_profile
        self.assertEqual(settle_profile([], 0, 40)["overshoot_deg"], 0.0)


class MultiGainRestoreTest(unittest.TestCase):
    """Both I and D must come back, and a partial apply must still restore."""

    def _client_and_send(self):
        client = _FakeClient(0)
        client.dgain = 0

        def snapshot():
            return {"ok": True, "motor_id": 10,
                    "configuration": {"position_p_gain": 200,
                                      "position_i_gain": client.gain,
                                      "position_d_gain": client.dgain},
                    "dynamic": {"present_pwm_raw": 5, "present_temperature_c": 33}}

        client._snapshot = snapshot

        def fake_send(host, port, packet, timeout=5.0):
            address = packet[8] | (packet[9] << 8)
            value = packet[10] | (packet[11] << 8)
            if address == 82:
                client.gain = value
            elif address == 80:
                client.dgain = value
            return b""

        return client, fake_send

    def test_restores_both_gains(self) -> None:
        client, fake_send = self._client_and_send()
        orig = pid_write._send_raw
        pid_write._send_raw = fake_send
        try:
            with pid_write.PositionIGainSession(
                    "h", 1, 10, client=client, log=lambda *a: None,
                    gains={"position_i_gain": 200, "position_d_gain": 800}):
                self.assertEqual((client.gain, client.dgain), (200, 800))
            self.assertEqual((client.gain, client.dgain), (0, 0))
        finally:
            pid_write._send_raw = orig

    def test_partial_apply_still_restores_what_landed(self) -> None:
        client, fake_send = self._client_and_send()
        calls = {"n": 0}

        def flaky(host, port, packet, timeout=5.0):
            calls["n"] += 1
            if calls["n"] == 2:            # the second gain fails
                raise RuntimeError("bus error")
            return fake_send(host, port, packet, timeout)

        orig = pid_write._send_raw
        pid_write._send_raw = flaky
        try:
            with self.assertRaises(Exception):
                with pid_write.PositionIGainSession(
                        "h", 1, 10, client=client, log=lambda *a: None,
                        gains={"position_i_gain": 200, "position_d_gain": 800}):
                    pass
            pid_write._send_raw = fake_send      # let the restore succeed
            self.assertEqual((client.gain, client.dgain), (0, 0))
        finally:
            pid_write._send_raw = orig

    def test_only_i_and_d_are_writable(self) -> None:
        self.assertEqual(sorted(pid_write.WRITABLE_GAINS),
                         ["position_d_gain", "position_i_gain"])
        client, fake_send = self._client_and_send()
        orig = pid_write._send_raw
        pid_write._send_raw = fake_send
        try:
            with self.assertRaises(pid_write.PidWriteError):
                pid_write.write_gain("h", 1, 10, "position_p_gain", 400, client=client)
        finally:
            pid_write._send_raw = orig


class LadderSafetyTest(unittest.TestCase):
    """The ladder's bounds are the safety contract; pin them."""

    def setUp(self) -> None:
        import pid_experiment
        self.mod = pid_experiment

    def test_never_commands_beyond_90_deg(self) -> None:
        self.assertLessEqual(max(self.mod.LADDER_STAGES),
                             self.mod.LADDER_MAX_TARGET_DEG)
        self.assertLessEqual(self.mod.LADDER_MAX_TARGET_DEG, 90.0)

    def test_the_gain_that_jammed_the_robot_is_never_retried(self) -> None:
        self.assertIn(200, self.mod.BANNED_I_GAINS)
        for banned in self.mod.BANNED_I_GAINS:
            self.assertNotIn(banned, self.mod.LADDER_I_GAINS)

    def test_gains_descend_because_overshoot_scales_with_i(self) -> None:
        """Measured: I=25 -> 0.74 deg overshoot, I=200 -> 1.92 deg.

        I=25 already arrives (0.13 deg final error), so a stronger integrator can
        only add overshoot. The search is for the SMALLEST gain that still
        arrives, so the ladder must descend.
        """
        self.assertEqual(self.mod.LADDER_I_GAINS,
                         sorted(self.mod.LADDER_I_GAINS, reverse=True))
        self.assertLessEqual(max(self.mod.LADDER_I_GAINS), 25)

    def test_stages_ascend_so_small_moves_come_first(self) -> None:
        self.assertEqual(self.mod.LADDER_STAGES, sorted(self.mod.LADDER_STAGES))
        self.assertLessEqual(self.mod.LADDER_STAGES[0], 20.0)

    def test_damping_is_off_because_it_made_overshoot_worse(self) -> None:
        # measured: I=200 D=0 -> 1.92 deg overshoot; I=200 D=800 -> 2.7 deg
        self.assertEqual(self.mod.LADDER_D_GAIN, 0)

    def test_criteria_accept_the_measured_good_case_and_reject_the_bad_one(self) -> None:
        """Grounded in real measurements, not an invented threshold.

        I=25  : 0.74 deg peak, 1 crossing, settles to 0.13 deg  -> must PASS
        I=200 : 1.92 deg peak, 8 reversals at ~2 Hz             -> must FAIL
        """
        def verdict(overshoot, crossings, error):
            if crossings > self.mod.LADDER_MAX_CROSSINGS:
                return "reject"
            if overshoot > self.mod.LADDER_OVERSHOOT_REJECT_DEG:
                return "reject"
            if error > self.mod.LADDER_FINAL_ERROR_DEG:
                return "reject"
            return "accept"

        self.assertEqual(verdict(0.74, 1, 0.35), "accept", "I=25 must not be rejected")
        self.assertEqual(verdict(1.92, 8, 0.08), "reject", "I=200 hunts")
        self.assertEqual(verdict(2.72, 6, 0.09), "reject", "I=200 D=800 hunts worse")
        # the baseline is accurate-free but stable: it fails on error, not motion
        self.assertEqual(verdict(0.0, 0, 2.07), "reject", "I=0 does not arrive")

    def test_settling_past_the_target_is_not_confused_with_not_arriving(self) -> None:
        """The bug that sent the ladder the wrong way.

        I=25 at +-45 landed at +45.62 and -45.53 — PAST the target both times.
        That was reported as "does not arrive", so the ladder climbed to a
        stronger integrator, which can only make settling-past worse.
        """
        def classify(rows):
            past = max(r["error_deg"] * (1.0 if r["target_deg"] >= r["start_deg"]
                                         else -1.0) for r in rows)
            return "too strong" if past > 0 else "too weak"

        overshot = [{"target_deg": 45.0, "start_deg": 0.0, "error_deg": +0.62},
                    {"target_deg": -45.0, "start_deg": 0.0, "error_deg": -0.53}]
        self.assertEqual(classify(overshot), "too strong")

        undershot = [{"target_deg": 45.0, "start_deg": 0.0, "error_deg": -0.84},
                     {"target_deg": -45.0, "start_deg": 0.0, "error_deg": +2.07}]
        self.assertEqual(classify(undershot), "too weak")


class AuditRecordTest(unittest.TestCase):
    """An interrupted run must be verifiable from the artifact alone.

    After the session that took the robot off the network, the saved JSON did
    not record that the gains had been left applied — an independent reviewer
    had to ask. These are the fields that close that gap.
    """

    REQUIRED = ("restore_attempted", "restore_reported_ok", "restore_error",
                "final_gains", "gains_clean", "hardware_error_status",
                "final_temperature_c", "cleanup")

    def test_the_runner_populates_every_audit_field(self) -> None:
        import pid_experiment
        src = _runner_source()
        for field in self.REQUIRED:
            self.assertIn(f'audit["{field}"]', src,
                          f"audit record never sets {field!r}")

    def test_artifact_is_written_even_with_no_measurements(self) -> None:
        import pid_experiment
        src = _runner_source()
        saving = src.split("json.dump(")[1]
        self.assertIn('"audit": audit', saving)
        # the save must not sit behind "did we collect any rows"
        before = src.split("os.makedirs(a.results_dir")[0]
        self.assertNotIn("if baseline_rows:\n        os.makedirs", before)


class CharacterisationTest(unittest.TestCase):
    """Overshoot must be DATA here, never a stopping condition.

    The +-110 deg probe halted on overshoot while PWM was 1-68 of 885 — nothing
    was stressed — which left no measurements at all beyond +-110 deg.
    """

    def setUp(self) -> None:
        import pid_experiment
        self.mod = pid_experiment

    def test_covers_the_full_range_not_just_the_safe_part(self) -> None:
        self.assertGreaterEqual(max(self.mod.CHARACTERISE_MAGNITUDES), 150.0)
        self.assertLessEqual(min(self.mod.CHARACTERISE_MAGNITUDES), 30.0)

    def test_covers_the_speeds_the_app_actually_uses(self) -> None:
        # live A-goto p90 is 68 deg/s; anything below that is not a real test
        self.assertGreaterEqual(max(self.mod.CHARACTERISE_SPEEDS), 68.0)

    def test_overshoot_is_never_a_stopping_condition(self) -> None:
        src = _runner_source()
        body = src.split("def run_characterisation")[1].split("\ndef ")[0]
        for forbidden in ("VALIDATE_MAX_OVERSHOOT_DEG", "LADDER_OVERSHOOT_REJECT_DEG"):
            self.assertNotIn(forbidden, body,
                             "overshoot must be recorded, not used to stop")
        self.assertNotIn("break", body, "no early exit on a quality measure")

    def test_outward_and_inward_are_recorded_separately(self) -> None:
        src = _runner_source()
        body = src.split("def run_characterisation")[1].split("\ndef ")[0]
        self.assertIn('"outward"', body)
        self.assertIn('"inward"', body)

    def test_partial_results_survive_an_interruption(self) -> None:
        src = _runner_source()
        body = src.split("def run_characterisation")[1].split("\ndef ")[0]
        # published before the loop, so a dropped connection keeps what ran
        self.assertLess(body.index("monitor.characterisation = out"),
                        body.index("for magnitude"))


class _ExplodingClient:
    """Any attribute access is a failure: --dry-run must not touch the robot."""

    def __getattr__(self, name):
        raise AssertionError(f"dry run touched the client: .{name}")


class DryRunTest(unittest.TestCase):
    """--dry-run is rehearsed with no daemon connection at all."""

    def setUp(self) -> None:
        import contextlib
        import io
        import pid_experiment
        self.mod = pid_experiment
        # The rehearsal prints a full move listing; four of those buried a real
        # failure in the test output. Keep the run quiet.
        self._quiet = contextlib.redirect_stdout(io.StringIO())
        self._quiet.__enter__()
        self.addCleanup(lambda: self._quiet.__exit__(None, None, None))

    def test_rehearsal_never_touches_the_client(self) -> None:
        rows = self.mod.run_block(_ExplodingClient(), _ExplodingClient(),
                                  "rehearsal", dry_run=True)
        self.assertEqual(len(rows), len(self.mod.MOVES))
        self.assertTrue(all(r["dry_run"] for r in rows))

    def test_rehearsal_works_with_no_client_object(self) -> None:
        rows = self.mod.run_block(None, None, "rehearsal", dry_run=True)
        self.assertEqual(len(rows), len(self.mod.MOVES))

    def test_rehearsal_chains_positions_so_travel_is_realistic(self) -> None:
        rows = self.mod.run_block(None, None, "rehearsal", dry_run=True)
        # each move starts where the previous one ended, not always at zero
        for previous, row in zip(rows, rows[1:]):
            self.assertAlmostEqual(row["start_deg"], previous["final_deg"], places=6)

    def test_summary_survives_rehearsed_rows(self) -> None:
        rows = self.mod.run_block(None, None, "rehearsal", dry_run=True)
        self.mod.summarise(rows, rows, 200)      # must not raise


class _FakeCapture:
    """Stands in for TargetChainCapture: rows arrive by callback, not by polling."""

    def __init__(self, stale=0.0):
        self._stale = stale

    def staleness_s(self):
        return self._stale


def _capture_row(t, yaw_deg, pwm=12, temp=33):
    """A row in the exact shape mdiag.capture.sample_row produces."""
    return {
        "t_mono": t,
        "measured_body_yaw": math.radians(yaw_deg),
        "body_motor_diagnostics": {
            "ok": True,
            "dynamic": {"present_pwm_raw": pwm, "present_temperature_c": temp,
                        "in_position": True,
                        "goal_present_error_shortest_deg": 0.0},
            "health": {"last_poll_ok": True},
        },
    }


class BlindGuardTest(unittest.TestCase):
    """The monitor must refuse to continue if it cannot see the motor."""

    def setUp(self) -> None:
        import pid_experiment
        self.mod = pid_experiment

    def _monitor(self, capture=None):
        from mdiag.hunting import HuntingConfig
        return self.mod.Monitor(capture or _FakeCapture(), HuntingConfig())

    def test_settle_aborts_when_no_rows_arrive(self) -> None:
        m = self._monitor()
        with self.assertRaises(self.mod.Aborted):
            m.settle(0.1)

    def test_rows_in_the_real_capture_shape_reach_the_guards(self) -> None:
        """The regression: the monitor got its data in a shape it could not read.

        These rows are exactly what mdiag.capture.sample_row emits, so if that
        shape and the monitor ever diverge again this fails here, not on the robot.
        """
        m = self._monitor()
        t0 = time.monotonic()
        for i in range(30):
            m.ingest(_capture_row(t0 + i * 0.016, 10.0))
        m.settle(0.1)
        self.assertTrue(m.saw_motor_telemetry)
        self.assertTrue(m.pwm, "PWM samples must reach the effort guard")
        self.assertEqual(m.temperature, 33)
        self.assertTrue(m.yaw, "yaw samples must reach the hunting guard")

    def test_stale_stream_aborts(self) -> None:
        m = self._monitor(_FakeCapture(stale=3.0))
        m.ingest(_capture_row(time.monotonic(), 0.0))
        with self.assertRaises(self.mod.Aborted):
            m.sample()

    def test_rows_without_motor_data_do_not_count_as_telemetry(self) -> None:
        m = self._monitor()
        t0 = time.monotonic()
        for i in range(20):
            row = _capture_row(t0 + i * 0.016, 5.0)
            row["body_motor_diagnostics"] = {"ok": False, "error": "read failed"}
            m.ingest(row)
        self.assertFalse(m.saw_motor_telemetry)
        with self.assertRaises(self.mod.Aborted):
            m.settle(0.05)

    def test_hunting_is_non_fatal_but_effort_and_heat_are_fatal(self) -> None:
        """A sweep must survive a hunting gain set to test the next one.

        Hunting IS the measurement here; stopping the whole run on the first
        oscillating setting taught us nothing about the fix.
        """
        m = self._monitor()
        t0 = time.monotonic()
        for i in range(60):                      # 2 Hz oscillation, goal fixed
            m.ingest(_capture_row(t0 + i * 0.016, 10.0 + (1.0 if (i // 5) % 2 else -1.0)))
        m.armed = True
        with self.assertRaises(self.mod.Aborted) as ctx:
            m.sample()
        self.assertFalse(ctx.exception.fatal, "hunting must not kill the sweep")

        hot = self._monitor()
        for i in range(30):
            hot.ingest(_capture_row(t0 + i * 0.016, 0.0, temp=60))
        with self.assertRaises(self.mod.Aborted) as ctx:
            hot.sample()
        self.assertTrue(ctx.exception.fatal, "overheating must end the session")

    def test_out_of_bounds_yaw_is_fatal(self) -> None:
        m = self._monitor()
        m.ingest(_capture_row(time.monotonic(), 175.0))
        with self.assertRaises(self.mod.Aborted) as ctx:
            m.sample()
        self.assertTrue(ctx.exception.fatal)

    def test_overshoot_trace_comes_from_the_stream(self) -> None:
        m = self._monitor()
        m.mark()
        t0 = time.monotonic()
        for i, v in enumerate([0, 15, 32, 44, 41, 40.2, 40.0]):
            m.ingest(_capture_row(t0 + i * 0.016, v))
        from mdiag.hunting import settle_profile
        p = settle_profile(m.trace_since_mark(), 0.0, 40.0)
        self.assertAlmostEqual(p["overshoot_deg"], 4.0, places=1)


if __name__ == "__main__":
    unittest.main()
