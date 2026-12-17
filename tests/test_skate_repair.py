import json
from pathlib import Path
import tempfile
import unittest

from benchmarks.skate_repair import propose, ribs, run
from benchmarks.powered_skate import plan
from tripo_prod.design_plan import DesignPlan


def _row(g, current, displacement, height=None):
    return dict(added_g=g, bus_a=current, max_mm=displacement, rib_mm=height)


class WebRepairTests(unittest.TestCase):
    def setUp(self):
        self.seed = [_row(0, 19.24, 1.48), _row(10.79, 20.67, .34)]

    def test_budget_changes_the_first_geometry(self):
        nominal = propose(self.seed)
        self.assertLess(propose(self.seed, bus_limit_a=19.6)["rib_mm"], nominal["rib_mm"])
        self.assertLess(propose(self.seed, added_limit_g=3.)["rib_mm"], nominal["rib_mm"])
        self.assertEqual(5*nominal["rib_mm"], round(5*nominal["rib_mm"]))

    def test_failures_narrow_the_bracket(self):
        low = _row(2.4, 19.61, 1.1, 6.2)
        high = _row(5.6, 20.01, .63, 10.)
        self.assertGreater(propose(self.seed+[low])["rib_mm"], 6.2)
        next_web = propose(self.seed+[low, high])
        self.assertTrue(6.2 < next_web["rib_mm"] < 10.)
        self.assertIsNone(propose(self.seed + [low, dict(high, rib_mm=6.4)]))

    def test_resolved_or_exhausted(self):
        self.assertIsNone(propose(self.seed+[_row(3.5, 19.72, .78, 7.8)]))
        self.assertIsNone(propose(self.seed, bus_limit_a=19.))
        self.assertIsNone(propose(self.seed, max_mm=2.))
        with self.assertRaises(ValueError):
            propose(self.seed+[_row(4., 19.8, float("nan"), 8.)])

    def test_ribs_preserve_motor_holes_locks_motion_and_removals(self):
        original = plan("a"*64)
        for height in (4., 7.8, 10.):
            proposed = ribs("a"*64, height)
            DesignPlan.model_validate(proposed)
            steps = proposed["operations"]
            first = next(i for i, op in enumerate(steps) if op["op"] == "pivot")-4
            extra = steps[first:first+4]
            self.assertTrue(all(op["op"] == "feature" and op["mode"] == "add" for op in extra))
            del steps[first:first+4]
            proposed["title"] = original["title"]
            self.assertEqual(proposed, original)
        for height in (3.8, 7.9, 10.2):
            with self.assertRaises(ValueError):
                ribs("a"*64, height)

    def test_missing_evidence_never_yields_a_pass(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp)/"air"
            with self.assertRaises(FileNotFoundError):
                run(Path(tmp)/"missing", out)
            report = json.loads((out/"history.json").read_bytes())
            self.assertEqual(report["status"], "unverified")
            self.assertNotIn("accepted", report)
