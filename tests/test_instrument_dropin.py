"""systemd drop-in ordering + PYTHONPATH composition vs the existing
`frame_pose_sync.conf` corrected-daemon overlay."""

from __future__ import annotations

import os
import subprocess
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
INSTR = os.path.join(os.path.dirname(HERE), "instrument")
sys.path.insert(0, INSTR)

import dropin_plan as D  # noqa: E402

FPS_DIR = "/home/pollen/frame_pose_sync_08d9e40ca"
SHIM_DIR = "/opt/movement-diagnostic-instrument"


class DropinPlanTest(unittest.TestCase):
    def test_our_dropin_sorts_after_frame_pose_sync(self) -> None:
        self.assertTrue(D.sorts_after(D.DROPIN_BASENAME, "frame_pose_sync.conf"))
        # and after any NN-prefixed drop-in
        self.assertTrue(D.sorts_after(D.DROPIN_BASENAME, "90-anything.conf"))

    def test_compose_preserves_the_overlay_dir(self) -> None:
        composed = D.compose_pythonpath(FPS_DIR, SHIM_DIR)
        self.assertEqual(composed, f"{SHIM_DIR}:{FPS_DIR}")
        self.assertIn(FPS_DIR, composed.split(":"))
        self.assertIn(SHIM_DIR, composed.split(":"))

    def test_compose_dedups_and_drops_empties(self) -> None:
        self.assertEqual(
            D.compose_pythonpath(f"{SHIM_DIR}::{FPS_DIR}:", SHIM_DIR),
            f"{SHIM_DIR}:{FPS_DIR}",
        )

    def test_effective_resolution_keeps_our_composed_value(self) -> None:
        composed = D.compose_pythonpath(FPS_DIR, SHIM_DIR)
        eff = D.effective_after_last_wins(
            [("frame_pose_sync.conf", FPS_DIR), (D.DROPIN_BASENAME, composed)]
        )
        self.assertEqual(eff, composed)
        ok, missing = D.verify_effective(eff, SHIM_DIR, FPS_DIR)
        self.assertTrue(ok, missing)

    def test_the_old_20_prefix_name_would_have_been_shadowed(self) -> None:
        # regression: "20-...conf" sorts BEFORE frame_pose_sync.conf, so the
        # overlay's PYTHONPATH would win and the shim dir would be lost.
        composed = D.compose_pythonpath(FPS_DIR, SHIM_DIR)
        eff = D.effective_after_last_wins(
            [("20-movement-diagnostic-targets.conf", composed),
             ("frame_pose_sync.conf", FPS_DIR)]
        )
        self.assertEqual(eff, FPS_DIR)
        ok, missing = D.verify_effective(eff, SHIM_DIR, FPS_DIR)
        self.assertFalse(ok)
        self.assertIn(SHIM_DIR, missing)

    def test_verify_effective_flags_a_dropped_overlay(self) -> None:
        ok, missing = D.verify_effective(SHIM_DIR, SHIM_DIR, FPS_DIR)
        self.assertFalse(ok)
        self.assertEqual(missing, [FPS_DIR])


class ManageShDryRunTest(unittest.TestCase):
    """`manage.sh install --dry-run` composes correctly next to frame_pose_sync.conf."""

    def test_dry_run_install_composes_with_existing_overlay(self) -> None:
        tmp = tempfile.mkdtemp()
        dropin_dir = os.path.join(tmp, "reachy-mini-daemon.service.d")
        os.makedirs(dropin_dir)
        with open(os.path.join(dropin_dir, "frame_pose_sync.conf"), "w") as f:
            f.write(f"[Service]\nEnvironment=PYTHONPATH={FPS_DIR}\n")

        stub = os.path.join(tmp, "systemctl")
        with open(stub, "w") as f:
            f.write(
                "#!/usr/bin/env bash\n"
                'case "$1" in\n'
                "  cat) exit 0 ;;\n"
                '  show) echo "Environment=PYTHONPATH='
                + FPS_DIR + '" ;;\n'
                "  *) exit 0 ;;\n"
                "esac\n"
            )
        os.chmod(stub, 0o755)

        env = dict(os.environ, SYSTEMCTL=stub)
        r = subprocess.run(
            ["bash", os.path.join(INSTR, "manage.sh"), "install", "--dry-run",
             "--unit", "reachy-mini-daemon.service",
             "--dropin-dir", dropin_dir,
             "--install-dir", os.path.join(tmp, "shim"),
             "--daemon-python", "/usr/bin/true"],
            capture_output=True, text=True, env=env,
        )
        self.assertEqual(r.returncode, 0, r.stderr + r.stdout)
        out = r.stdout
        self.assertIn("zz-movement-diagnostic-targets.conf", out)
        self.assertIn("sorts after frame_pose_sync.conf: True", out)
        # the composed PYTHONPATH keeps the overlay dir
        line = next(ln for ln in out.splitlines() if "composed PYTHONPATH:" in ln)
        self.assertIn(FPS_DIR, line)
        self.assertIn(os.path.join(tmp, "shim"), line)
        # nothing was written in dry-run
        self.assertFalse(os.path.exists(os.path.join(dropin_dir,
                                                     "zz-movement-diagnostic-targets.conf")))


if __name__ == "__main__":
    unittest.main()
