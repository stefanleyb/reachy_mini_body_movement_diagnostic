"""Offline proof: the canonical coordinated head pose keeps the head upright.

These run against the *real* ``AnalyticalKinematics`` / ``GotoMove`` from the
installed ``reachy_mini`` (same engine the daemon uses). If that import is
unavailable the invariant tests skip — the runner then refuses to move (see
``verify_planned_trajectories_or_fail``), which is tested separately with the
fake.
"""

from __future__ import annotations

import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from mdiag import kinematics_check as KC  # noqa: E402


class PureHelpersTest(unittest.TestCase):
    def test_canonical_xyzrpy_is_pure_yaw(self) -> None:
        p = KC.canonical_head_pose_xyzrpy(0.5)
        self.assertEqual(p["x"], 0.0)
        self.assertEqual(p["y"], 0.0)
        self.assertEqual(p["z"], 0.0)
        self.assertEqual(p["roll"], 0.0)
        self.assertEqual(p["pitch"], 0.0)
        self.assertAlmostEqual(p["yaw"], 0.5)

    def test_neutral_stewart_literal_has_six_values(self) -> None:
        self.assertEqual(len(KC.NEUTRAL_STEWART_JOINTS), 6)


try:  # the invariant proof needs the real kinematics engine
    KC._kin()
    _HAVE_KIN = True
except KC.KinematicsUnavailable:
    _HAVE_KIN = False


@unittest.skipUnless(_HAVE_KIN, "reachy_mini AnalyticalKinematics not importable")
class RealInvariantTest(unittest.TestCase):
    def test_live_neutral_matches_the_literal(self) -> None:
        live = KC.neutral_stewart_joints()  # raises if it drifted from the literal
        for a, b in zip(live, KC.NEUTRAL_STEWART_JOINTS):
            self.assertAlmostEqual(a, b, places=6)

    def test_canonical_invariant_across_every_matrix_yaw(self) -> None:
        yaws = [d / 2.0 for d in range(-104, 105)]  # -52..52 deg, 0.5 deg step
        res = KC.verify_canonical_invariant(yaws)
        self.assertTrue(res["ok"], res["violations"])
        self.assertLess(res["worst_joint0_err_deg"], 0.01)
        self.assertLess(res["worst_stewart_dev_deg"], 0.06)

    def test_full_planned_trajectory_is_head_safe(self) -> None:
        """Every setup / measured / streamed-step / hold / return command the
        matrix and the canaries will issue — including intermediate ``GotoMove``
        trajectory points — keeps joint 0 == body yaw and joints 1..6 neutral."""
        res = KC.verify_matrix_trajectories()
        self.assertTrue(res["ok"], res["violations"])
        self.assertGreater(res["n_trajectory_points"], 2000)
        self.assertLess(res["worst_joint0_err_deg"], 0.01)
        self.assertLess(res["worst_stewart_dev_deg"], 0.06)


if __name__ == "__main__":
    unittest.main()
