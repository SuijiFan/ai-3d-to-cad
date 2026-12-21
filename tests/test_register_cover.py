import csv
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from benchmarks.cover_demo import build_fixture
from benchmarks.register_cover import run, SITES
from tripo_prod.pattern_fit import review_csv


class RegisterCoverTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        temp = TemporaryDirectory()
        cls.addClassCleanup(temp.cleanup)
        source = cls.source = Path(temp.name)
        build_fixture(source)

    def _data(self, dx, **changes):
        with (self.source/"bottom_nominal.csv").open(encoding="utf-8-sig") as stream:
            rows = list(csv.DictReader(stream))
        for r in rows:
            for k in ("bore_x_mm", "counter_x_mm"):
                r[k] = float(r[k])+dx
        rows[0].update(changes)
        path = self.source/"trial.csv"
        with path.open("w", newline="") as stream:
            writer = csv.DictWriter(stream, list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
        return path

    def test_lugs_limit_travel_before_shell(self):
        path, out = self._data(.5), self.source/"ok"
        result = run(self.source, path, out, .6)
        pairs = result["holes_only_pose"]["pairs"]
        self.assertTrue(pairs["upper"]["ok"])
        self.assertGreater(pairs["lug_1"]["overlap_mm3"], .1)
        self.assertTrue(result["assembly_verified"])
        self.assertTrue(result["stroke"]["passed"])
        self.assertAlmostEqual(result["constrained"]["shift_mm"][0], -.275, places=5)
        self.assertAlmostEqual(result["constrained"]["joint_margin_mm"], .175, places=5)
        replay = review_csv(path, SITES, .6, stops_csv=out/"stops.csv")
        self.assertEqual(replay["stops_sha256"], result["stops_sha256"])
        self.assertEqual(replay["shift_mm"], result["constrained"]["shift_mm"])
        checks = json.loads((out/"checks.json").read_bytes())
        self.assertEqual((checks["pair_count"], checks["contacts"]), (136, 25))
        self.assertFalse(result["ready_for_production"])

    def test_impossible_trial_never_exports_an_assembly(self):
        out = self.source/"blocked"
        report = run(self.source, self._data(.9), out, .7)
        self.assertTrue(report["holes_only"]["fit_with_translation"])
        self.assertFalse(report["constrained"]["fit_with_translation"])
        self.assertFalse(report["assembly_verified"])
        self.assertFalse((out/"assembly.step").exists())
        self.assertTrue((out/"registration.json").exists())

    def test_refuse_changed_hardware_and_cut_through_edge(self):
        with self.assertRaisesRegex(ValueError, "Fixed assembly"):
            run(self.source, self._data(0., gap_mm=.1), self.source/"gap", .3)
        with self.assertRaisesRegex(ValueError, "incomplete"):
            run(self.source, self._data(30.), self.source/"off", .3)

    def test_sub_resolution_clearance_is_not_a_verified_assembly(self):
        out = self.source/"uncertain"
        result = run(self.source, self._data(.8499994), out, .7)
        self.assertTrue(result["constrained"]["fit_with_translation"])
        self.assertLess(result["constrained"]["joint_margin_mm"], result["profile_resolution_mm"])
        self.assertFalse(result["assembly_verified"])
        self.assertFalse((out/"assembly.step").exists())
