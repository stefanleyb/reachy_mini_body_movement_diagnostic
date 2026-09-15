"""Trial-matrix structure: families, repetitions, variants, mirroring, order."""

from __future__ import annotations

import os
import sys
import unittest
from collections import Counter

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from mdiag import trials as TR  # noqa: E402


class MatrixTest(unittest.TestCase):
    def setUp(self) -> None:
        self.blocks = TR.build_blocks()
        self.trials = [t for b in self.blocks for t in b.trials]

    def test_three_blocks_in_order(self) -> None:
        self.assertEqual([b.name for b in self.blocks],
                         ["central", "direction", "correction"])

    def test_no_target_beyond_50_deg_and_no_edge_phase(self) -> None:
        for t in self.trials:
            self.assertLessEqual(abs(t.target_deg), 50.0 + 1e-9, t.trial_id)
            self.assertLessEqual(abs(t.start_deg), 50.0 + 1e-9, t.trial_id)
        # nothing in the +-70..80 band
        self.assertFalse(any(abs(t.target_deg) >= 60 for t in self.trials))

    def test_central_variants_and_methods(self) -> None:
        central = [t for t in self.trials if t.block == "central"]
        # 2 sides * 3 variants * 3 methods
        self.assertEqual(len(central), 18)
        pos = sorted({t.target_deg for t in central if t.direction == "pos"})
        self.assertEqual(pos, [28.0, 30.0, 32.0])
        neg = sorted({t.target_deg for t in central if t.direction == "neg"})
        self.assertEqual(neg, [-32.0, -30.0, -28.0])
        for t in central:
            self.assertEqual(t.start_deg, 0.0)
        methods = Counter(t.method for t in central)
        self.assertEqual(methods, Counter({"A_GOTO": 6, "B_STEP": 6, "B_STREAM": 6}))

    def test_central_counterbalance_rotation(self) -> None:
        by_pair = {}
        for t in self.trials:
            if t.block != "central":
                continue
            by_pair.setdefault(t.pair_id, []).append(t)
        for pid, ts in by_pair.items():
            order = [x.method for x in sorted(ts, key=lambda z: z.order_in_pair)]
            self.assertIn(
                order,
                [
                    ["A_GOTO", "B_STEP", "B_STREAM"],
                    ["B_STEP", "B_STREAM", "A_GOTO"],
                    ["B_STREAM", "A_GOTO", "B_STEP"],
                ],
                pid,
            )
        # all three rotations are used on each side
        for direction in ("pos", "neg"):
            orders = set()
            for pid, ts in by_pair.items():
                if ts[0].direction != direction:
                    continue
                orders.add(tuple(x.method for x in sorted(ts, key=lambda z: z.order_in_pair)))
            self.assertEqual(len(orders), 3, direction)

    def test_direction_block_approaches_and_starts(self) -> None:
        d = [t for t in self.trials if t.block == "direction"]
        # 2 sides * 2 approaches * 3 occ * 2 methods
        self.assertEqual(len(d), 24)
        below = sorted({abs(t.start_deg) for t in d
                        if "from_below" in t.family_key})
        above = sorted({abs(t.start_deg) for t in d
                        if "from_above" in t.family_key})
        self.assertEqual(below, [13.0, 15.0, 17.0])
        self.assertEqual(above, [47.0, 49.0, 50.0])
        for t in d:
            self.assertEqual(abs(t.target_deg), 45.0)
            self.assertIn(t.method, ("A_GOTO", "B_STEP"))

    def test_two_method_order_alternates_and_mirrors(self) -> None:
        # occurrence 1: pos = [A,B]; neg = reversed = [B,A]
        for block in ("direction", "correction"):
            for occ in (1, 2, 3):
                pos = self._order(block, "pos", occ)
                neg = self._order(block, "neg", occ)
                self.assertEqual(pos, list(reversed(neg)), f"{block} occ{occ}")
            self.assertNotEqual(self._order(block, "pos", 1),
                                self._order(block, "pos", 2))

    def _order(self, block: str, direction: str, occ: int) -> list[str]:
        ts = [t for t in self.trials
              if t.block == block and t.direction == direction and t.occurrence == occ]
        ts = sorted(ts, key=lambda z: (z.pair_id, z.order_in_pair))
        # every pair in that (block,direction,occ) uses the same method order
        pid = ts[0].pair_id
        return [t.method for t in ts if t.pair_id == pid]

    def test_correction_block_sizes(self) -> None:
        s = [t for t in self.trials if t.block == "correction"]
        self.assertEqual(len(s), 12)  # 2 sides * 3 occ * 2 methods
        pairs = sorted({(abs(t.start_deg), abs(t.target_deg)) for t in s})
        self.assertEqual(pairs, [(43.0, 46.0), (44.0, 48.0), (45.0, 50.0)])

    def test_every_family_has_at_least_three_matched_occurrences(self) -> None:
        fam: dict[str, set[int]] = {}
        for t in self.trials:
            fam.setdefault(t.family_key, set()).add(t.occurrence)
        for key, occ in fam.items():
            self.assertGreaterEqual(len(occ), 3, key)

    def test_every_family_mirrored_pos_neg(self) -> None:
        stems: dict[str, set[str]] = {}
        for t in self.trials:
            stem = t.family_key.replace("|pos|", "|*|").replace("|neg|", "|*|")
            stems.setdefault(stem, set()).add(t.direction)
        for stem, dirs in stems.items():
            self.assertEqual(dirs, {"pos", "neg"}, stem)

    def test_identical_start_target_across_methods_in_a_pair(self) -> None:
        pairs: dict[str, list[TR.Trial]] = {}
        for t in self.trials:
            pairs.setdefault(t.pair_id, []).append(t)
        for pid, ts in pairs.items():
            self.assertEqual(len({round(x.start_deg, 6) for x in ts}), 1, pid)
            self.assertEqual(len({round(x.target_deg, 6) for x in ts}), 1, pid)
            orders = sorted(x.order_in_pair for x in ts)
            self.assertEqual(orders, list(range(1, len(ts) + 1)), pid)

    def test_total_trial_count(self) -> None:
        self.assertEqual(len(self.trials), 54)
        self.assertEqual(len(TR.build_matrix()), 54)

    def test_matrix_summary_serialisable(self) -> None:
        import json

        s = TR.matrix_summary()
        json.dumps(s)
        self.assertEqual(s["n_trials"], 54)


class EndRangeProfileTest(unittest.TestCase):
    def test_small_mirrored_repeated_profile(self) -> None:
        trials = TR.build_end_range_matrix()
        self.assertEqual(len(trials), 12)
        self.assertTrue(all(t.method == "A_GOTO" for t in trials))
        self.assertTrue(all(t.start_deg == 0.0 for t in trials))
        for target in (70.0, 80.0, 90.0, -70.0, -80.0, -90.0):
            self.assertEqual(sum(t.target_deg == target for t in trials), 2)

    def test_profile_summary_is_separate_from_legacy_matrix(self) -> None:
        summary = TR.matrix_summary(TR.build_end_range_blocks())
        self.assertEqual(summary["n_trials"], 12)
        self.assertEqual(summary["n_pairs"], 12)
        self.assertEqual(
            [b["name"] for b in summary["blocks"]],
            ["end_range_70", "end_range_80", "end_range_90"],
        )
        self.assertEqual([b["n_trials"] for b in summary["blocks"]], [4, 4, 4])


class CalibrationProfileTest(unittest.TestCase):
    def test_centred_mirrored_ten_degree_sweep(self) -> None:
        trials = TR.build_calibration_matrix()
        self.assertEqual(len(trials), 20)
        self.assertTrue(all(t.method == "A_GOTO" for t in trials))
        self.assertTrue(all(t.start_deg == 0.0 for t in trials))
        self.assertEqual(
            sorted(t.target_deg for t in trials),
            [float(x) for x in range(-100, 0, 10)]
            + [float(x) for x in range(10, 101, 10)],
        )
        self.assertEqual(len(TR.build_calibration_blocks()), 10)

    def test_calibration_profile_never_overrides_logical_target(self) -> None:
        trials = TR.build_calibration_matrix()
        self.assertTrue(all(t.command_target_deg is None for t in trials))
        self.assertTrue(all(t.command_deg == t.target_deg for t in trials))


class CommandResponseProfileTest(unittest.TestCase):
    def setUp(self) -> None:
        self.blocks = TR.build_command_response_blocks()
        self.trials = TR.build_command_response_matrix()

    def test_three_one_factor_blocks_and_18_trials(self) -> None:
        self.assertEqual(
            [b.name for b in self.blocks],
            ["command_response_distance", "command_response_velocity",
             "command_response_origin"],
        )
        self.assertEqual(len(self.trials), 18)
        self.assertTrue(all(t.method == "A_GOTO" for t in self.trials))

    def test_distance_block_fixes_origin_and_speed(self) -> None:
        ts = [t for t in self.trials if t.block == "command_response_distance"]
        self.assertEqual({t.start_deg for t in ts}, {0.0})
        self.assertEqual({t.size_deg for t in ts}, {10.0, 30.0, 60.0})
        self.assertEqual({round(t.size_deg / t.duration_s, 6) for t in ts}, {20.0})
        self.assertEqual({t.direction for t in ts}, {"pos", "neg"})

    def test_velocity_block_fixes_origin_and_distance(self) -> None:
        ts = [t for t in self.trials if t.block == "command_response_velocity"]
        self.assertEqual({t.start_deg for t in ts}, {0.0})
        self.assertEqual({t.size_deg for t in ts}, {30.0})
        self.assertEqual(
            {round(t.size_deg / t.duration_s, 6) for t in ts},
            set(TR.COMMAND_RESPONSE_SPEED_DPS),
        )

    def test_origin_block_fixes_distance_and_speed(self) -> None:
        ts = [t for t in self.trials if t.block == "command_response_origin"]
        self.assertEqual({t.start_deg for t in ts}, {-40.0, 0.0, 40.0})
        self.assertEqual({t.size_deg for t in ts}, {20.0})
        self.assertEqual({round(t.size_deg / t.duration_s, 6) for t in ts}, {20.0})
        self.assertEqual({t.direction for t in ts}, {"pos", "neg"})

    def test_profile_is_bounded_and_has_explicit_duration(self) -> None:
        self.assertTrue(all(abs(t.start_deg) <= 40.0 for t in self.trials))
        self.assertTrue(all(abs(t.target_deg) <= 60.0 for t in self.trials))
        self.assertTrue(all(t.duration_s is not None and t.duration_s > 0
                            for t in self.trials))


class HysteresisProfileTest(unittest.TestCase):
    """The calibration-fit profile: both approach branches at every target."""

    def setUp(self) -> None:
        self.trials = TR.build_hysteresis_matrix()

    def test_shape_and_bounds(self) -> None:
        self.assertEqual(len(self.trials), 102)
        self.assertTrue(all(t.method == "A_GOTO" for t in self.trials))
        self.assertLessEqual(max(abs(t.start_deg) for t in self.trials), 100.0)
        self.assertLessEqual(max(abs(t.target_deg) for t in self.trials), 80.0)

    def test_every_target_is_measured_from_both_directions(self) -> None:
        seen: dict[float, set[str]] = {}
        for t in self.trials:
            seen.setdefault(t.target_deg, set()).add(t.direction)
        self.assertEqual(len(seen), len(TR.HYSTERESIS_TARGETS_DEG))
        for target, dirs in seen.items():
            self.assertEqual(dirs, {"pos", "neg"}, f"target {target} one-sided")

    def test_three_independent_sweeps(self) -> None:
        blocks = TR.build_hysteresis_blocks()
        self.assertEqual(len(blocks), 3)
        per_sweep = [{(t.target_deg, t.direction) for t in b.trials} for b in blocks]
        self.assertEqual(per_sweep[0], per_sweep[1])
        self.assertEqual(per_sweep[1], per_sweep[2])

    def test_approach_order_alternates(self) -> None:
        # a systematic first-move effect must not land on one branch only
        first = [b.trials[0].direction for b in TR.build_hysteresis_blocks()]
        self.assertGreater(len(set(first)), 1)

    def test_travel_is_the_fixed_approach_distance(self) -> None:
        self.assertEqual({t.size_deg for t in self.trials},
                         {TR.HYSTERESIS_APPROACH_DEG})


class HysteresisOuterProfileTest(unittest.TestCase):
    """The +-90..160 deg band: the range the inner fit must not extrapolate into."""

    def setUp(self) -> None:
        self.trials = TR.build_hysteresis_outer_matrix()

    def test_never_commands_past_the_160_deg_convention(self) -> None:
        self.assertLessEqual(max(abs(t.start_deg) for t in self.trials), 160.0)
        self.assertLessEqual(max(abs(t.target_deg) for t in self.trials), 160.0)

    def test_both_branches_except_at_the_true_limit(self) -> None:
        seen: dict[float, set[str]] = {}
        for t in self.trials:
            seen.setdefault(t.target_deg, set()).add(t.direction)
        one_sided = sorted(k for k, v in seen.items() if len(v) == 1)
        # only +-160 may be one-sided: it cannot be approached from beyond the
        # limit on the robot either, so that branch does not exist in service.
        self.assertEqual(one_sided, [-160.0, 160.0])

    def test_shortens_the_approach_rather_than_dropping_a_branch(self) -> None:
        self.assertEqual(sorted({t.size_deg for t in self.trials}),
                         [TR.HYSTERESIS_APPROACH_DEG / 2.0, TR.HYSTERESIS_APPROACH_DEG])

    def test_does_not_overlap_the_inner_band(self) -> None:
        inner = {t.target_deg for t in TR.build_hysteresis_matrix()}
        outer = {t.target_deg for t in self.trials}
        self.assertEqual(inner & outer, set())

    def test_inner_profile_is_unchanged_by_the_shared_builder(self) -> None:
        inner = TR.build_hysteresis_matrix()
        self.assertEqual(len(inner), 102)
        self.assertLessEqual(max(abs(t.start_deg) for t in inner), 100.0)
        self.assertEqual({t.size_deg for t in inner}, {TR.HYSTERESIS_APPROACH_DEG})


class BlindspotProfileTest(unittest.TestCase):
    """Each block must vary exactly ONE factor, or the result is uninterpretable."""

    def setUp(self) -> None:
        self.trials = TR.build_blindspot_matrix()

    def _block(self, name):
        return [t for t in self.trials if name in t.block]

    def test_distance_block_holds_speed_constant(self) -> None:
        speeds = {round(t.size_deg / t.duration_s, 3) for t in self._block("distance")}
        self.assertEqual(len(speeds), 1, f"distance block confounded by speed: {speeds}")
        self.assertEqual({t.size_deg for t in self._block("distance")},
                         set(TR.BLINDSPOT_DISTANCES_DEG))

    def test_micro_block_holds_speed_constant(self) -> None:
        speeds = {round(t.size_deg / t.duration_s, 3) for t in self._block("micro")}
        self.assertEqual(len(speeds), 1, f"micro block confounded by speed: {speeds}")
        self.assertEqual({t.size_deg for t in self._block("micro")},
                         set(TR.BLINDSPOT_MICRO_SIZES_DEG))

    def test_speed_block_holds_travel_constant(self) -> None:
        self.assertEqual({t.size_deg for t in self._block("speed")},
                         {TR.BLINDSPOT_SPEED_TRAVEL_DEG})
        self.assertEqual({round(t.size_deg / t.duration_s) for t in self._block("speed")},
                         {int(s) for s in TR.BLINDSPOT_SPEEDS_DPS})

    def test_never_exceeds_the_range(self) -> None:
        for t in self.trials:
            self.assertLessEqual(abs(t.start_deg), TR.BLINDSPOT_MAX_EXCURSION_DEG)
            self.assertLessEqual(abs(t.target_deg), TR.BLINDSPOT_MAX_EXCURSION_DEG)

    def test_every_cell_is_mirrored_and_bidirectional(self) -> None:
        for name in ("distance", "micro", "speed"):
            dirs = {t.direction for t in self._block(name)}
            self.assertEqual(dirs, {"pos", "neg"}, name)
            signs = {t.target_deg > 0 for t in self._block(name) if t.target_deg != 0}
            self.assertEqual(signs, {True, False}, name)

    def test_covers_beyond_the_fitted_band(self) -> None:
        far = [t for t in self.trials if abs(t.target_deg) > 80.0]
        self.assertGreater(len(far), 0)


if __name__ == "__main__":
    unittest.main()
