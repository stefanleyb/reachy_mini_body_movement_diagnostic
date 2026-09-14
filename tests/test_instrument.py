"""The diagnostic-state shim: NumPy target types, applied auto-body-yaw, revert."""

from __future__ import annotations

import asyncio
import datetime
import os
import struct
import sys
import threading
import time
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                "instrument"))


def _state_router():
    from reachy_mini.daemon.app.routers import state as sr
    return sr


class _Kin:
    def __init__(self, automatic_body_yaw: bool) -> None:
        self.automatic_body_yaw = automatic_body_yaw

    def set_automatic_body_yaw(self, automatic_body_yaw: bool) -> None:
        self.automatic_body_yaw = automatic_body_yaw


class _FakeBackend:
    """Returns the daemon's real runtime types (NumPy) for the target fields,
    and a kinematics engine holding the applied automatic-body-yaw state."""

    def __init__(self, automatic_body_yaw: bool = True) -> None:
        self.head_kinematics = _Kin(automatic_body_yaw)
        self.c = _FakeMotorController()
        self.name2id = {"body_rotation": 10}

    def get_motor_control_mode(self):
        class M:
            value = "enabled"
        return M()

    def get_present_head_pose(self):
        return np.eye(4)

    def get_present_head_joint_positions(self):
        return [0.1] * 7

    def get_present_body_yaw(self):
        return 0.2

    def get_present_antenna_joint_positions(self):
        return (0.0, 0.0)

    target_body_yaw = np.float64(0.42)
    target_head_joint_positions = np.array([0.42, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])


class _FakeMotorController:
    def __init__(self) -> None:
        self.mem = bytearray(147)
        struct.pack_into("<H", self.mem, 0, 1240)
        self.mem[6] = 53
        self.mem[7] = 10
        self.mem[8] = 3
        self.mem[10] = 0
        self.mem[11] = 3
        struct.pack_into("<I", self.mem, 24, 10)
        struct.pack_into("<H", self.mem, 36, 885)
        struct.pack_into("<H", self.mem, 38, 910)
        struct.pack_into("<I", self.mem, 48, 4095)
        self.mem[63] = 52
        self.mem[64] = 1
        struct.pack_into("<H", self.mem, 80, 0)
        struct.pack_into("<H", self.mem, 82, 0)
        struct.pack_into("<H", self.mem, 84, 200)
        self.mem[98] = 0xFF
        struct.pack_into("<i", self.mem, 116, 2500)
        self.mem[122] = 0
        self.mem[123] = 0x39
        struct.pack_into("<h", self.mem, 124, 120)
        struct.pack_into("<h", self.mem, 126, 350)
        struct.pack_into("<i", self.mem, 128, 0)
        struct.pack_into("<i", self.mem, 132, 2450)
        struct.pack_into("<i", self.mem, 140, 2500)
        struct.pack_into("<H", self.mem, 144, 50)
        self.mem[146] = 31

    def async_read_raw_bytes(self, motor_id, address, length):
        assert motor_id == 10
        return list(self.mem[address:address + length])

    def get_motor_name_id(self):
        return {"body_rotation": 10}


class InstrumentTest(unittest.TestCase):
    def setUp(self) -> None:
        try:
            self.sr = _state_router()
        except Exception as e:  # noqa: BLE001
            self.skipTest(f"daemon state router not importable: {e}")
        import expose_targets

        self.expose = expose_targets
        self._orig = self.sr.FullState
        self.addCleanup(self.expose.revert)

    def _motor_snapshot(self, backend, timeout: float = 1.0):
        deadline = time.monotonic() + timeout
        motor = None
        while time.monotonic() < deadline:
            fs = asyncio.run(self.sr.get_full_state(backend=backend))
            motor = fs.model_dump()["body_motor_diagnostics"]
            if motor["health"]["poll_attempts"]:
                return motor
            time.sleep(0.01)
        self.fail(f"motor poll did not complete: {motor}")

    def test_model_dump_json_with_a_real_numpy_array(self) -> None:
        self.expose.apply()
        M = self.sr.FullState
        m = M.model_validate(
            {
                "body_yaw": 0.1,
                "target_body_yaw": np.float64(0.42),
                "target_head_joints": np.array([0.42, 1.0, 2.0, 3.0, 4.0, 5.0, 6.0]),
                "timestamp": datetime.datetime.now(),
            }
        )
        j = m.model_dump_json()  # the exact call ws_full_state makes
        self.assertIn('"target_body_yaw":0.42', j)
        self.assertIn('"target_head_joints":[0.42,1.0,2.0', j)

    def test_full_state_response_path_with_numpy_targets(self) -> None:
        self.expose.apply()
        fs = asyncio.run(
            self.sr.get_full_state(
                with_target_body_yaw=True,
                with_target_head_joints=True,
                with_antenna_positions=True,
                backend=_FakeBackend(automatic_body_yaw=True),
            )
        )
        j = fs.model_dump_json()
        self.assertIn('"target_body_yaw":0.42', j)
        self.assertIn('"target_head_joints":[0.42,0.0', j)
        self.assertIn('"automatic_body_yaw_enabled":true', j)

    def test_auto_body_yaw_field_reflects_applied_kinematics_state(self) -> None:
        self.expose.apply()
        be = _FakeBackend(automatic_body_yaw=True)

        def _dump():
            fs = asyncio.run(self.sr.get_full_state(backend=be))
            return fs.model_dump()

        self.assertIs(_dump()["automatic_body_yaw_enabled"], True)
        # the applied state changes (as Backend.set_automatic_body_yaw would do it)
        be.head_kinematics.set_automatic_body_yaw(False)
        self.assertIs(_dump()["automatic_body_yaw_enabled"], False)
        # not an echo: there is no "requested" input here at all — it is read
        # straight from head_kinematics.automatic_body_yaw
        self.assertEqual(
            self.expose.read_applied_auto_body_yaw(be), be.head_kinematics.automatic_body_yaw
        )

    def test_body_motor_control_table_is_decoded_and_exposed(self) -> None:
        self.expose.apply()
        motor = self._motor_snapshot(_FakeBackend())
        self.assertTrue(motor["ok"])
        self.assertEqual(motor["motor_id_source"], "backend.name2id")
        self.assertEqual(motor["configuration"]["model_number"], 1240)
        self.assertEqual(motor["configuration"]["model_name"], "XC330-M288")
        self.assertEqual(motor["configuration"]["position_p_gain"], 200)
        self.assertEqual(motor["dynamic"]["goal_position_pulses"], 2500)
        self.assertEqual(motor["dynamic"]["present_position_pulses"], 2450)
        self.assertEqual(motor["dynamic"]["bus_watchdog_raw"], -1)
        self.assertEqual(motor["dynamic"]["velocity_profile"], "trapezoidal")
        self.assertTrue(motor["dynamic"]["following_error"])
        self.assertTrue(motor["dynamic"]["in_position"])
        self.assertEqual(motor["dynamic"]["goal_present_error_raw_pulses"], 50)
        self.assertAlmostEqual(
            motor["dynamic"]["goal_present_error_shortest_deg"], 4.39453125
        )

    def test_failed_reads_are_background_rate_limited(self) -> None:
        self.expose.apply()
        be = _FakeBackend()
        attempts = 0

        def fail(*_args):
            nonlocal attempts
            attempts += 1
            raise RuntimeError("serial read failed")

        be.c.async_read_raw_bytes = fail
        for _ in range(60):
            asyncio.run(self.sr.get_full_state(backend=be))
        time.sleep(0.23)
        motor = asyncio.run(self.sr.get_full_state(backend=be)).model_dump()[
            "body_motor_diagnostics"
        ]
        self.assertFalse(motor["ok"])
        self.assertLessEqual(attempts, 3)
        self.assertGreaterEqual(motor["health"]["poll_failures"], 1)

    def test_configuration_change_is_fingerprinted(self) -> None:
        be = _FakeBackend()
        poller = self.expose._MotorPoller(be)
        poller._poll_once()
        first = poller.snapshot()
        be.c.mem[84] = 201
        poller._next_configuration_poll = 0.0
        poller._poll_once()
        second = poller.snapshot()
        self.assertNotEqual(
            first["configuration_fingerprint"], second["configuration_fingerprint"]
        )
        self.assertEqual(second["configuration_revision"], 1)
        self.assertEqual(second["configuration_changed_at_poll"], 2)

    def test_controller_replacement_does_not_join_on_event_loop_path(self) -> None:
        self.expose.apply()
        old_backend = _FakeBackend()
        entered = threading.Event()
        release = threading.Event()
        original_read = old_backend.c.async_read_raw_bytes

        def slow_read(*args):
            entered.set()
            release.wait(3.0)
            return original_read(*args)

        old_backend.c.async_read_raw_bytes = slow_read
        old_poller = self.expose._get_or_start_poller(old_backend)
        self.addCleanup(old_poller.stop)
        self.addCleanup(release.set)
        self.assertTrue(entered.wait(1.0))

        started = time.monotonic()
        replacement = self.expose._get_or_start_poller(_FakeBackend())
        elapsed = time.monotonic() - started
        self.assertLess(elapsed, 0.1)
        self.assertIsNot(replacement, old_poller)
        self.assertTrue(old_poller._stop.is_set())
        release.set()

    def test_auto_body_yaw_field_is_null_not_omitted_when_backend_cannot_report(self) -> None:
        self.expose.apply()

        class _Bare(_FakeBackend):
            def __init__(self):
                pass  # no head_kinematics or controller

        bare = _Bare()
        fs = asyncio.run(self.sr.get_full_state(backend=bare))
        time.sleep(0.02)
        fs = asyncio.run(self.sr.get_full_state(backend=bare))
        d = fs.model_dump()
        self.assertIn("automatic_body_yaw_enabled", d)          # key IS present
        self.assertIsNone(d["automatic_body_yaw_enabled"])      # serialised as null
        self.assertIn('"automatic_body_yaw_enabled":null', fs.model_dump_json())
        self.assertFalse(d["body_motor_diagnostics"]["ok"])

    def test_stock_model_still_drops_the_fields(self) -> None:
        stock = self._orig.model_validate({"body_yaw": 0.1, "target_body_yaw": 0.5})
        d = stock.model_dump()
        self.assertNotIn("target_body_yaw", d)
        self.assertNotIn("automatic_body_yaw_enabled", d)

    def test_apply_is_idempotent_and_revert_restores(self) -> None:
        orig_gfs = self.sr.get_full_state
        self.expose.apply()
        first = self.sr.FullState
        self.expose.apply()
        self.assertIs(first, self.sr.FullState)
        self.assertTrue(self.expose.is_applied())
        self.assertIsNot(self.sr.get_full_state, orig_gfs)  # wrapped
        self.expose.revert()
        self.assertFalse(self.expose.is_applied())
        self.assertIs(self.sr.FullState, self._orig)
        self.assertIs(self.sr.get_full_state, orig_gfs)  # unwrapped


if __name__ == "__main__":
    unittest.main()
