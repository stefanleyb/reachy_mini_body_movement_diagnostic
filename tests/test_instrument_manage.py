"""`manage.sh install` (non-dry-run, fully mocked) — proves the corrected overlay
resolves through the composed PYTHONPATH, and that a genuine mismatch rolls back.

The daemon is mocked: a stub `systemctl` computes the effective PYTHONPATH from
the drop-in files (systemd's "last filename wins"), a stub `curl` makes the
health wait succeed, and a tiny local WebSocket server answers
`/api/state/ws/full` with both target fields. `reachy_mini` is a throwaway
package placed where `frame_pose_sync.conf` points; the whole point of the
`verify_live()` fix is that it is only importable from there when
`verify_overlay.py` runs with the *effective* PYTHONPATH.
"""

from __future__ import annotations

import json
import os
import socket
import subprocess
import sys
import tempfile
import textwrap
import threading
import time
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
INSTR = os.path.join(os.path.dirname(HERE), "instrument")


def _free_port() -> int:
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


class _FullStateWS:
    """Minimal WS server: every connection gets frames carrying both target fields."""

    def __init__(self) -> None:
        from websockets.sync.server import serve

        self.port = _free_port()
        self._server = serve(self._handler, "127.0.0.1", self.port)
        self._t = threading.Thread(target=self._server.serve_forever, daemon=True)

    # subclasses override this to drop a field
    FIELDS = ("target_body_yaw", "target_head_joints", "automatic_body_yaw_enabled",
              "body_motor_diagnostics")
    _VALUES = {
        "target_body_yaw": 0.42,
        "target_head_joints": [0.42, 0, 0, 0, 0, 0, 0],
        "automatic_body_yaw_enabled": False,
        "body_motor_diagnostics": {
            "ok": True,
            "motor_id": 10,
            "configuration": {"model_number": 1240},
            "configuration_fingerprint": "abc123",
            "poll_period_s": 0.2,
            "dynamic": {"goal_position_pulses": 2048, "present_position_pulses": 2048},
            "health": {"poll_sequence": 1, "last_poll_ok": True},
            "sample_age_s": 0.0,
        },
    }

    def _poll_sequence(self, frame_index: int) -> int:
        return 1 + frame_index // 7

    def _poll_ok(self, sequence: int, configured: bool) -> bool:
        return configured

    def _handler(self, conn) -> None:  # noqa: ANN001
        frame_d = {"body_yaw": 0.1, "timestamp": "2026-09-09T00:00:00Z"}
        try:
            for i in range(200):
                for k in self.FIELDS:
                    frame_d[k] = self._VALUES[k]
                motor = frame_d.get("body_motor_diagnostics")
                if isinstance(motor, dict):
                    sequence = self._poll_sequence(i)
                    poll_ok = self._poll_ok(sequence, bool(motor.get("ok")))
                    motor = {**motor, "health": {
                        **motor["health"], "poll_sequence": sequence,
                        "last_poll_ok": poll_ok,
                    }, "ok": poll_ok}
                    frame_d["body_motor_diagnostics"] = motor
                conn.send(json.dumps(frame_d))
                time.sleep(0.03)
        except Exception:  # noqa: BLE001
            pass

    def __enter__(self) -> "_FullStateWS":
        self._t.start()
        time.sleep(0.2)
        return self

    def __exit__(self, *exc: object) -> None:
        try:
            self._server.shutdown()
        except Exception:  # noqa: BLE001
            pass


class _FullStateWSNoAutoYaw(_FullStateWS):
    FIELDS = ("target_body_yaw", "target_head_joints")   # shim field absent


class _FullStateWSNullAutoYaw(_FullStateWS):
    # shim active but the applied state could not be read -> field is null
    _VALUES = {**_FullStateWS._VALUES, "automatic_body_yaw_enabled": None}


class _FullStateWSNoMotor(_FullStateWS):
    FIELDS = ("target_body_yaw", "target_head_joints", "automatic_body_yaw_enabled")


class _FullStateWSFailingMotor(_FullStateWS):
    _VALUES = {
        **_FullStateWS._VALUES,
        "body_motor_diagnostics": {
            **_FullStateWS._VALUES["body_motor_diagnostics"],
            "ok": False,
            "health": {"poll_sequence": 1, "last_poll_ok": False},
            "sample_age_s": 0.0,
        },
    }


class _FullStateWSSingleGoodMotorPoll(_FullStateWS):
    def _poll_sequence(self, frame_index: int) -> int:
        return 1


def _fake_reachy_mini(root: str) -> None:
    os.makedirs(os.path.join(root, "reachy_mini", "media"))
    open(os.path.join(root, "reachy_mini", "__init__.py"), "w").close()
    open(os.path.join(root, "reachy_mini", "media", "__init__.py"), "w").close()
    open(os.path.join(root, "reachy_mini", "media", "camera_timestamps.py"), "w").close()


class ManageInstallTest(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.mkdtemp()
        self.dropin = os.path.join(self.tmp, "reachy-mini-daemon.service.d")
        self.shim = os.path.join(self.tmp, "opt-shim")
        os.makedirs(self.dropin)
        # the corrected-daemon overlay: name must contain "frame_pose_sync"
        self.fps = os.path.join(self.tmp, "frame_pose_sync_08d9e40ca")
        _fake_reachy_mini(self.fps)
        with open(os.path.join(self.dropin, "frame_pose_sync.conf"), "w") as f:
            f.write(f"[Service]\nEnvironment=PYTHONPATH={self.fps}\n")

        self.bindir = os.path.join(self.tmp, "bin")
        os.makedirs(self.bindir)
        self._stub("curl", "#!/usr/bin/env bash\nexit 0\n")
        self._stub("systemctl", textwrap.dedent(f"""\
            #!/usr/bin/env bash
            case "$1" in
              cat) exit 0 ;;
              show)
                last=""
                for f in $(ls "{self.dropin}"/*.conf 2>/dev/null | sort); do
                  v="$(sed -n 's/^Environment=PYTHONPATH=//p' "$f")"
                  [ -n "$v" ] && last="$v"
                done
                echo "Environment=PYTHONPATH=$last"
                ;;
              *) exit 0 ;;
            esac
        """))

    def _stub(self, name: str, body: str) -> None:
        p = os.path.join(self.bindir, name)
        with open(p, "w") as f:
            f.write(body)
        os.chmod(p, 0o755)

    def _manage(self, action: str, ws_port: int):
        env = dict(os.environ)
        env["PATH"] = self.bindir + os.pathsep + env["PATH"]
        env["SYSTEMCTL"] = os.path.join(self.bindir, "systemctl")
        return subprocess.run(
            ["bash", os.path.join(INSTR, "manage.sh"), action,
             "--unit", "reachy-mini-daemon.service",
             "--dropin-dir", self.dropin,
             "--install-dir", self.shim,
             "--daemon-python", sys.executable,
             "--host", "127.0.0.1", "--port", str(ws_port)],
            capture_output=True, text=True, env=env, timeout=120,
        )

    def _run_install(self, ws_port: int, extra_env=None):
        return self._manage("install", ws_port)

    # -- 1. correct install -------------------------------------------

    def test_install_verifies_overlay_through_effective_pythonpath(self) -> None:
        with _FullStateWS() as ws:
            r = self._run_install(ws.port)
        out = r.stdout + r.stderr
        self.assertEqual(r.returncode, 0, out)
        self.assertIn("installed and verified", out)
        self.assertNotIn("ROLLING BACK", out)

        # the drop-in was written, sorts after frame_pose_sync.conf, and its
        # PYTHONPATH composes the shim dir in front of the overlay dir.
        conf = os.path.join(self.dropin, "zz-movement-diagnostic-targets.conf")
        self.assertTrue(os.path.isfile(conf))
        with open(conf) as fh:
            body = fh.read()
        self.assertIn(f"Environment=PYTHONPATH={self.shim}:{self.fps}", body)
        self.assertTrue(os.path.isfile(os.path.join(self.dropin, "frame_pose_sync.conf")))

        # verify_overlay.py, run with the effective PYTHONPATH + the venv python
        # (which ALSO has a real reachy_mini in site-packages), still resolved
        # reachy_mini from the overlay dir — that only works because verify_live
        # sets PYTHONPATH.
        self.assertIn(
            f'"reachy_mini_file": "{os.path.join(self.fps, "reachy_mini", "__init__.py")}"',
            out,
        )
        self.assertIn('"ok": true', out)

    # -- 2. genuine mismatch -> rollback ----------------------------

    def test_install_rolls_back_when_overlay_is_shadowed(self) -> None:
        # a later-sorting drop-in shadows reachy_mini with a DIFFERENT package,
        # so verify_overlay (run with the effective PYTHONPATH) sees reachy_mini
        # resolve outside the corrected overlay.
        shadow = os.path.join(self.tmp, "shadow")
        _fake_reachy_mini(shadow)
        with open(os.path.join(self.dropin, "zzz-shadow.conf"), "w") as f:
            f.write(f"[Service]\nEnvironment=PYTHONPATH={shadow}:{self.shim}:{self.fps}\n")

        with _FullStateWS() as ws:
            r = self._run_install(ws.port)
        out = r.stdout + r.stderr
        self.assertNotEqual(r.returncode, 0, out)
        self.assertIn("ROLLING BACK", out)
        self.assertIn("install failed and was rolled back", out)
        # the mismatch was caught by verify_live() (run with the effective
        # PYTHONPATH), not by the earlier dropin_plan check
        self.assertIn("verify_overlay.py did not confirm", out)
        self.assertIn("reachy_mini resolves outside the corrected overlay", out)

        # our drop-in and install dir are gone; the overlay and the shadow
        # drop-in are untouched.
        self.assertFalse(os.path.exists(
            os.path.join(self.dropin, "zz-movement-diagnostic-targets.conf")))
        self.assertFalse(os.path.isdir(self.shim))
        self.assertTrue(os.path.isfile(os.path.join(self.dropin, "frame_pose_sync.conf")))
        self.assertTrue(os.path.isfile(os.path.join(self.dropin, "zzz-shadow.conf")))

    # -- 3. missing instrumented field -> rollback -----------------

    def test_install_rolls_back_when_auto_body_yaw_field_missing(self) -> None:
        with _FullStateWSNoAutoYaw() as ws:
            r = self._run_install(ws.port)
        out = r.stdout + r.stderr
        self.assertNotEqual(r.returncode, 0, out)
        self.assertIn("ROLLING BACK", out)
        self.assertIn("verify_overlay.py did not confirm", out)
        self.assertIn("automatic_body_yaw_enabled", out)  # named as the bad field
        self.assertFalse(os.path.exists(
            os.path.join(self.dropin, "zz-movement-diagnostic-targets.conf")))
        self.assertFalse(os.path.isdir(self.shim))
        self.assertTrue(os.path.isfile(os.path.join(self.dropin, "frame_pose_sync.conf")))

    def test_install_rolls_back_when_auto_body_yaw_field_is_null(self) -> None:
        # regression: a serialised `null` (shim active, applied state unreadable)
        # must also fail verification and roll back — not just a missing key.
        with _FullStateWSNullAutoYaw() as ws:
            r = self._run_install(ws.port)
        out = r.stdout + r.stderr
        self.assertNotEqual(r.returncode, 0, out)
        self.assertIn("ROLLING BACK", out)
        self.assertIn("must be a real boolean", out)
        self.assertFalse(os.path.exists(
            os.path.join(self.dropin, "zz-movement-diagnostic-targets.conf")))
        self.assertFalse(os.path.isdir(self.shim))
        self.assertTrue(os.path.isfile(os.path.join(self.dropin, "frame_pose_sync.conf")))

    def test_install_rolls_back_when_motor_field_missing(self) -> None:
        with _FullStateWSNoMotor() as ws:
            r = self._run_install(ws.port)
        out = r.stdout + r.stderr
        self.assertNotEqual(r.returncode, 0, out)
        self.assertIn("ROLLING BACK", out)
        self.assertIn("motor poll health", out)

    def test_install_rolls_back_when_motor_reads_fail(self) -> None:
        with _FullStateWSFailingMotor() as ws:
            r = self._run_install(ws.port)
        out = r.stdout + r.stderr
        self.assertNotEqual(r.returncode, 0, out)
        self.assertIn("ROLLING BACK", out)
        self.assertIn("motor poll health", out)

    def test_install_rejects_one_repeated_good_motor_poll(self) -> None:
        with _FullStateWSSingleGoodMotorPoll() as ws:
            r = self._run_install(ws.port)
        out = r.stdout + r.stderr
        self.assertNotEqual(r.returncode, 0, out)
        self.assertIn("ROLLING BACK", out)
        self.assertIn("at least 5 distinct polls", out)

    # -- 4. uninstall removes only the diagnostic instrumentation ----

    def test_uninstall_removes_only_the_shim_and_preserves_everything_else(self) -> None:
        # an unrelated service drop-in that install/uninstall must not touch
        unrelated = os.path.join(self.dropin, "10-unrelated.conf")
        with open(unrelated, "w") as f:
            f.write("[Service]\nEnvironment=SOME_OTHER_VAR=1\n")

        with _FullStateWS() as ws:
            self.assertEqual(self._manage("install", ws.port).returncode, 0)
            self.assertTrue(os.path.isfile(
                os.path.join(self.dropin, "zz-movement-diagnostic-targets.conf")))
            r = self._manage("uninstall", ws.port)
        out = r.stdout + r.stderr
        self.assertEqual(r.returncode, 0, out)

        # gone: our drop-in + our install dir
        self.assertFalse(os.path.exists(
            os.path.join(self.dropin, "zz-movement-diagnostic-targets.conf")))
        self.assertFalse(os.path.isdir(self.shim))
        # preserved: corrected overlay + unrelated service config
        self.assertTrue(os.path.isfile(os.path.join(self.dropin, "frame_pose_sync.conf")))
        self.assertEqual(
            open(os.path.join(self.dropin, "frame_pose_sync.conf")).read(),
            f"[Service]\nEnvironment=PYTHONPATH={self.fps}\n",
        )
        self.assertTrue(os.path.isfile(unrelated))
        self.assertEqual(open(unrelated).read(),
                         "[Service]\nEnvironment=SOME_OTHER_VAR=1\n")


if __name__ == "__main__":
    unittest.main()
