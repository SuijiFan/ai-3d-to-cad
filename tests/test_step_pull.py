import json
import math
import unittest

import cadquery as cq
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.IntCurvesFace import IntCurvesFace_ShapeIntersector
from OCP.gp import gp_Dir, gp_Lin, gp_Pnt

from tripo_prod.step_pull import _intervals, pull_review


class PullTests(unittest.TestCase):
    def test_box_draft_is_independent_of_obstruction(self):
        box = cq.Solid.makeBox(30, 10, 5)
        report = pull_review(box, (0, 0, 4), 1)
        self.assertEqual(report["axis"], [0, 0, 1])
        self.assertGreater(report["tested_lines"], 0)
        self.assertEqual(report["obstructed_lines"], 0)
        self.assertAlmostEqual(report["low_draft_area_mm2"], 400)
        self.assertAlmostEqual(report["planar_projection"]["excess_mm2"], 0)
        self.assertAlmostEqual(report["planar_projection"]["footprint_mm2"], 300)
        json.dumps(report, allow_nan=False)

    def test_small_inclined_bore_and_corrected_draw(self):
        block = cq.Solid.makeBox(220, 100, 12)
        tool = cq.Solid.makeCylinder(.4, 20, (10, 9, -2), (.2, 0, 1))
        body = block.cut(tool)
        self.assertIsNone(pull_review(body, (0, 0, 1), 1)["planar_projection"])
        self.assertEqual(pull_review(body, (.2, 0, 1), 1)["obstructed_lines"], 0)
        for sign in (1, -1):
            result = pull_review(body, (0, 0, sign), 1)
            self.assertGreater(result["obstructed_lines"], 0)
            for example in result["examples"]:
                x, y, z = example["origin_mm"]
                a, b = example["solid_intervals_mm"]
                self.assertLess(a[1], b[0])
                self.assertAlmostEqual(b[1] - a[0], 12)
                self.assertFalse(body.isInside((x, y, z + sign * (a[1]+b[0])/2)))

    def test_undercut_and_open_slot(self):
        box = cq.Solid.makeBox(30, 10, 10)
        slot = cq.Solid.makeBox(8, 12, 1, (-1, -1, 3))
        cut = box.cut(slot)
        self.assertEqual(pull_review(cut, (1, 0, 0), 1)["obstructed_lines"], 0)
        review = pull_review(cut, (0, 0, 1), 1)
        self.assertGreater(review["obstructed_lines"], 0)
        self.assertAlmostEqual(review["planar_projection"]["excess_mm2"], 70)
        a, b = review["examples"][0]["solid_intervals_mm"]
        self.assertAlmostEqual(b[0] - a[1], 1)

    def test_tangent_and_shared_edge_are_not_witnesses(self):
        block = cq.Solid.makeBox(20, 20, 20)
        body = block.cut(cq.Solid.makeCylinder(2, 24, (-2, 10, 10), (1, 0, 0)))
        hits = IntCurvesFace_ShapeIntersector()
        hits.Load(body.wrapped, 1e-7)
        classifier = BRepClass3d_SolidClassifier(body.wrapped)
        for y in (0, 12):
            line = gp_Lin(gp_Pnt(6, y, 0), gp_Dir(0, 0, 1))
            self.assertIsNone(_intervals(line, 25, hits, classifier))

    def test_cone_at_minimum_draft(self):
        radius = 10 - 50*math.tan(math.radians(2))
        cone = cq.Solid.makeCone(10, radius, 50)
        self.assertEqual(pull_review(cone, (0, 0, 1), 2)["low_draft_area_mm2"], 0)
        area = math.pi*(10+radius)*math.hypot(10-radius, 50)
        self.assertAlmostEqual(pull_review(cone, (0, 0, 1), 2.01)["low_draft_area_mm2"], area)

    def test_conflicting_geometry_or_settings(self):
        body = cq.Solid.makeBox(10, 10, 10)
        for axis, draft in [((0, 0, 0), 1), ((math.nan, 0, 1), 1),
                            ((1, 0), 1), ((0, 0, 1), -1), ((0, 0, 1), math.nan)]:
            with self.assertRaises(ValueError):
                pull_review(body, axis, draft)
        with self.assertRaises(ValueError):
            pull_review(body.fuse(body.translate((0, 0, 12))), (0, 0, 1), 1)
