import json
import unittest

import trimesh

from tripo_prod.exterior_audit import audit_exterior


def tool(x=0):
    return trimesh.creation.cylinder(2, 4, sections=64).apply_translation((x, 0, 4))


class ExteriorTests(unittest.TestCase):
    def setUp(self):
        self.plate = trimesh.creation.box((20, 20, 8))

    def test_identical_and_hidden_cavity(self):
        hollow = self.plate.difference(trimesh.creation.box((16, 16, 4)))
        for other in (self.plate, hollow):
            audit = audit_exterior(self.plate, other)
            self.assertTrue(audit["passed"])
            self.assertEqual(audit["regions"], [])
            self.assertEqual(len(audit["views"]), 6)
            json.dumps(audit, allow_nan=False)

    def test_raise_and_dent_are_separate(self):
        modified = self.plate.union(tool(-5)).difference(tool(5))
        report = audit_exterior(self.plate, modified)
        self.assertFalse(report["passed"])
        above = {r["kind"]:r for r in report["regions"] if r["view"] == "+Z"}
        for kind, x in (("protrusion", -5), ("recess", 5)):
            region = above[kind]
            self.assertTrue(region["actionable"])
            self.assertAlmostEqual(region["area_mm2"], 12.57, delta=.5)
            self.assertAlmostEqual(region["peak_mm"], 2, places=5)
            self.assertLess(abs(region["point_mm"][0]-x), 2.)
        self.assertGreater(report["views"]["+X"]["silhouette_gain_mm2"], 0.)
        self.assertTrue(any(r["kind"] == "silhouette_gain" for r in report["regions"]))
        json.dumps(report, allow_nan=False)

    def test_disocclusion_is_not_a_deep_defect(self):
        original, shifted = (self.plate.union(tool(x)) for x in (0, .25))
        report = audit_exterior(original, shifted)
        self.assertTrue(report["passed"])
        self.assertGreater(report["views"]["+Z"]["depth_only_rays"], 0)

    def test_declaration_retains_error_and_does_not_mask_another_hole(self):
        zone = dict(name="pilot", center_mm=[5, 0, 4], normal=[0, 0, 1],
                    radius_mm=2, axial_mm=[-2, 0], views=["+Z"])
        pocket = self.plate.difference(tool(5))
        report = audit_exterior(self.plate, pocket, declared=[zone])
        self.assertTrue(report["passed"])
        self.assertEqual(report["regions"][0]["declared"], "pilot")
        self.assertAlmostEqual(report["regions"][0]["peak_mm"], 2.)
        extra = audit_exterior(self.plate, pocket.difference(tool(-5)), declared=[zone])
        self.assertFalse(extra["passed"])
        self.assertEqual(extra["actionable_regions"], 1)
        self.assertEqual(extra["significant_regions"], 2)

    def test_reversed_capture_and_invalid_pitch(self):
        report = audit_exterior(self.plate.union(tool()), self.plate)
        self.assertTrue(any(r["kind"] == "silhouette_loss" for r in report["regions"]))
        self.assertTrue(any(r["kind"] == "recess" and r["view"] == "+Z" for r in report["regions"]))
        with self.assertRaises(ValueError):
            audit_exterior(self.plate, self.plate, pitch_mm=0.)
