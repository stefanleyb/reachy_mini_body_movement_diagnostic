"""Recorder output: manifest / events / trials JSON, plus Markdown + CSV."""

from __future__ import annotations

import csv
import json
import math
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from mdiag import trials as TR  # noqa: E402
from mdiag.metrics import TrialContext, derive_trial_metrics  # noqa: E402
from mdiag.report import Recorder  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from test_metrics import ctx, synth_trial  # noqa: E402


class ReportTest(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.mkdtemp()
        self.rec = Recorder(self.tmp, {"dry_run": True})

    def _add_family(self, family_key: str, undershoots: list[float]) -> None:
        real = [t for t in TR.build_matrix() if t.family_key == family_key]
        real.sort(key=lambda z: z.occurrence)
        for t, u in zip(real, undershoots):
            cx = TrialContext(
                trial_id=t.trial_id, method=t.method, block=t.block,
                family_key=t.family_key, direction=t.direction,
                start_deg=t.start_deg, target_deg=t.target_deg,
                occurrence=t.occurrence, pair_id=t.pair_id, t_cmd_mono=1.0,
                requested_target_deg=t.target_deg,
            )
            m = derive_trial_metrics(
                synth_trial(t.start_deg, t.target_deg, undershoot_deg=u), cx
            )
            m["family_label"] = t.family_label
            self.rec.add_trial(m)

    def test_writes_all_files_and_lists_every_occurrence(self) -> None:
        self._add_family("central|pos|B_STEP", [3.0, 4.0, 5.0])
        self.rec.event("trial_start", trial_id="x")
        matrix = TR.build_matrix()
        summary = self.rec.finish(
            matrix=matrix, abort=None, cleanup={"body_yaw_after_return_deg": 0.2,
                                                "return_duration_s": 2.0},
            operator_notes=["a note"],
            capture_stats={"n_rows": 100, "target_fields_ever_present": True},
        )
        for p in (self.rec.manifest_path, self.rec.events_path, self.rec.trials_path,
                  self.rec.summary_md_path, self.rec.summary_csv_path):
            self.assertTrue(os.path.isfile(p), p)

        # trials preserved individually
        doc = json.loads(open(self.rec.trials_path).read())
        self.assertEqual(len(doc["trials"]), 3)

        # markdown lists all three occurrence errors + a range + a median
        md = open(self.rec.summary_md_path).read()
        self.assertIn("range", md)
        self.assertIn("median", md)
        self.assertIn("a note", md)
        roll = next(r for r in summary["family_rollups"]
                    if r["family_key"] == "central|pos|B_STEP")
        self.assertEqual(len(roll["endpoint_error_at_still_deg"]["values"]), 3)

        # csv has one row per measured trial
        rows = list(csv.DictReader(open(self.rec.summary_csv_path)))
        self.assertEqual(len(rows), 3)
        self.assertIn("endpoint_error_at_still_deg", rows[0])

    def test_missing_trials_reported_not_hidden(self) -> None:
        self._add_family("central|pos|B_STEP", [3.0, 4.0, 5.0])
        summary = self.rec.finish(
            matrix=TR.build_matrix(), abort={"reason": "operator interruption",
                                             "trial_id": "D_pos_from_below_13_A_GOTO",
                                             "phase": "move"},
            cleanup=None, operator_notes=[],
            capture_stats={"n_rows": 10, "target_fields_ever_present": False},
        )
        self.assertEqual(summary["n_measured_trials"], 3)
        self.assertEqual(len(summary["missing_trials"]), 54 - 3)
        md = open(self.rec.summary_md_path).read()
        self.assertIn("Session aborted", md)
        self.assertIn("Target chain not captured", md)  # target-fields warning

    def test_interpretation_gates_are_observations_only(self) -> None:
        self._add_family("central|pos|B_STEP", [3.0, 4.0, 5.0])
        summary = self.rec.finish(
            matrix=TR.build_matrix(), abort=None, cleanup=None, operator_notes=[],
            capture_stats={"n_rows": 10, "target_fields_ever_present": True},
        )
        g = summary["interpretation_gates_observed"]
        self.assertIn("reminder", g)
        self.assertIn("Do not pick a new B relief", g["reminder"])
        self.assertIn("record the source layer first", g["reminder"])
        self.assertIn("B_STEP", g["endpoint_error_median_by_method_deg"])


if __name__ == "__main__":
    unittest.main()
