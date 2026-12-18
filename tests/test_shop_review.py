import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import cadquery as cq

from tripo_prod.shop_review import read_part, compare_stage, turning_review, radial_stack


class ShopReviewTest(unittest.TestCase):
    def test_turned_part_with_flat_and_bad_axis(self):
        s = cq.Solid.makeCylinder(4, 10, (3, 0, 1))
        for axis in [(0, 0, 0), (1, float("nan"), 0)]:
            with self.assertRaises(ValueError):
                turning_review(s, axis, [3, 0, 0])
        self.assertTrue(turning_review(s, (0, 0, 2), [3, 0, 0])["rotation_invariant_at_probes"])
        self.assertFalse(turning_review(s, (0, 0, 1), [0, 0, 0])["rotation_invariant_at_probes"])
        flat = s.cut(cq.Solid.makeBox(5, 10, 12, (6, -5, 0)))
        self.assertGreater(turning_review(flat, [0, 0, 1], [3, 0, 0])["max_difference_mm3"], 1)

    def test_fourfold_symmetry_cannot_pass(self):
        block = cq.Solid.makeBox(10, 10, 2, (-5, -5, 0))
        self.assertFalse(turning_review(block, [0, 0, 1], [0, 0, 0])["rotation_invariant_at_probes"])

    def test_single_valid_solid_only(self):
        with TemporaryDirectory() as d:
            path = Path(d)/"thing.step"
            s = cq.Solid.makeCylinder(4, 10)
            cq.Compound.makeCompound([s, s.translate((20, 0, 0))]).exportStep(str(path))
            with self.assertRaises(ValueError):
                read_part(path)
            s.exportStep(str(path))
            self.assertAlmostEqual(read_part(path).Volume(), s.Volume())

    def test_registration_and_cut_order_matter(self):
        blank = cq.Solid.makeBox(20, 20, 4)
        tool = cq.Solid.makeCylinder(2, 6, (6, 10, -1))
        final = blank.cut(tool)
        row = compare_stage(blank, [tool], final)
        self.assertAlmostEqual(row["removed_mm3"][0], blank.Volume()-final.Volume())
        with self.assertRaises(ValueError):
            compare_stage(blank, [tool.translate((5, 0, 0))], final)
        with self.assertRaises(ValueError):
            compare_stage(blank, [tool, tool], final)

    def test_fit_includes_location_and_coating_per_side(self):
        row = radial_stack(7.2, 6.4, .10, .04, .20, .03)
        self.assertAlmostEqual(row["min_radial_mm"], .10)
        self.assertAlmostEqual(radial_stack(7.2, 6.4, .10, .04, .31, .03)["min_radial_mm"], -.01)
        for bad in [-1, float("inf"), True]:
            with self.assertRaises(ValueError):
                radial_stack(7.2, 6.4, .10, .04, bad, .03)
