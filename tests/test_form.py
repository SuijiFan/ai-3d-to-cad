"""Geometric regressions independent of specific robot or airframe topology."""
import math
import unittest

import manifold3d as m3d
import numpy as np

from benchmarks.mechanism_suite import quad_plan
from tripo_prod.design_plan import Cylinder, DesignPlan, Extract, Feature
from tripo_prod.design_studio import _apply
from tripo_prod.mechanism import _packing, _tool, verify_mechanism


class FormTests(unittest.TestCase):
    def test_tools_share_an_origin_and_preserve_gap_under_rotation(self):
        for angle in (-30, 60, 150):
            part = m3d.Manifold.cube([20, 6, 6], center=True).rotate([0, 0, angle])
            parts = {"body": part}
            box = dict(min_mm=[2, -4, -4], max_mm=[11, 4, 4], rotate_z_deg=angle)
            op = Extract(op="extract", part="body", name="blade", **box, radius_mm=.25, gap_mm=.4)
            row = _apply(parts, op)
            self.assertAlmostEqual(row["kerf_mm3"], .4*36, places=5)
            self.assertAlmostEqual(parts["body"].min_gap(parts["blade"], 1), .4, places=6)
            feature = Feature(op="feature", part="body", mode="add", geometry=dict(kind="box", **box))
            self.assertAlmostEqual(_tool(feature.geometry).min_gap(parts["body"], 1), .4, places=6)

    def test_swept_cylinder_covers_radius_between_vertices(self):
        shape = Cylinder(kind="cylinder", start_mm=[0, 0, -1], end_mm=[0, 0, 1], radius_mm=80)
        angle = math.pi/64
        probe = m3d.Manifold.cube([.002]*3, center=True).translate(
            [79.99*math.cos(angle), 79.99*math.sin(angle), 0])
        self.assertGreater(probe.min_gap(_tool(shape), 1), .05)
        self.assertAlmostEqual(probe.min_gap(_tool(shape, envelope=True), 1), 0)

    def test_intermediate_angle_fits_but_endpoints_do_not(self):
        cube = m3d.Manifold.cube([2]*3, center=True)
        parts = dict(base=cube, blade=cube.translate([10, 0, 0]))
        joints = [dict(kind="revolute", name="r", parent="base", child="blade",
                       origin_mm=[0, 0, 0], axis=[0, 0, 1], limits=[0, 90])]
        result = _packing(parts, joints, [{"r": 90}], [10, 10, 3])
        self.assertFalse(result["passed"])
        self.assertEqual(result["suggested_waypoint"], {"r": 45})
        self.assertTrue(result["suggestion_requires_recheck"])
        fit = _packing(parts, joints, [result["suggested_waypoint"]], [10, 10, 3])
        self.assertTrue(fit["passed"])
        np.testing.assert_allclose(fit["target_mm"], result["suggested_mm"])
        impossible = _packing(parts, joints, [{"r": 90}], [10, 10, 1])
        self.assertIsNone(impossible["suggested_waypoint"])

    def test_box_validation_and_missing_payload_link(self):
        for problem in (dict(target_box_mm=[1, 2, 0]), dict(target_box_mm=[1, 2]),
                        dict(support=dict(density_g_cm3=1., min_margin_mm=2, masses=[
                            dict(part="lock_east", mass_g=2, point_mm=[0, 0, 0])])),
                        dict(workspace=dict(min_mm=[1, 0, 0], max_mm=[1, 8, 9]))):
            plan = quad_plan("a"*64)
            plan["mechanism"].update(problem)
            with self.assertRaises(ValueError):
                DesignPlan.model_validate(plan)

    def test_workspace_includes_the_fixed_root(self):
        from benchmarks.mechanism_suite import _quad
        plan = quad_plan("a"*64)
        plan["mechanism"]["workspace"] = dict(min_mm=[-5]*3, max_mm=[5]*3)
        spec = DesignPlan.model_validate(plan)
        parts = {"body": _quad()}
        for op in spec.operations:
            _apply(parts, op)
        with self.assertRaisesRegex(ValueError, "body: insufficient workspace"):
            verify_mechanism(parts, {}, spec, {})
