"""Integrated mechanism controls, including physical conditions a motion graph alone cannot prove."""

from copy import deepcopy
import unittest

import manifold3d as m3d

from benchmarks.mechanism_suite import quad_plan, robot_plan
from tripo_prod.design_plan import DesignPlan
from tripo_prod.mechanism import feature, verify_mechanism, _guide
from tripo_prod.design_studio import _apply
from tripo_prod.design_plan import Feature, Joint


class MechanismTests(unittest.TestCase):
    def test_bad_links_and_lock_order(self):
        for defect in ("cycle", "orphan", "unbound", "overtravel", "permission", "missing_axis"):
            plan = quad_plan("a"*64)
            m = plan["mechanism"]
            if defect == "cycle":
                m["joints"][0]["parent"] = "arm_east"
            if defect == "orphan":
                m["joints"].pop()
            if defect == "unbound":
                m["joints"][1]["parent"] = "arm_north"
            if defect == "overtravel":
                m["waypoints"][0]["east"] = 76
            if defect == "permission":
                plan["removals"].reverse()
            if defect == "missing_axis":
                del m["waypoints"][0]["east"]
            with self.subTest(defect=defect), self.assertRaises(ValueError):
                DesignPlan.model_validate(plan)

    def test_features_respect_existing_material(self):
        parts = {"body": m3d.Manifold.cube([3, 3, 3])}
        spec = dict(op="feature", part="body", mode="cut",
                    geometry=dict(kind="cylinder", start_mm=[-1, 1, 1], end_mm=[4, 1, 1], radius_mm=0.4))
        original = parts["body"].volume()
        record = feature(parts, Feature.model_validate(spec))
        self.assertLess(record["volume_change_mm3"], 0)
        self.assertLess(parts["body"].volume(), original)
        spec["geometry"]["start_mm"] = spec["geometry"]["end_mm"]
        with self.assertRaises(ValueError):
            feature(parts, Feature.model_validate(spec))

    def test_free_floating_jaw_fails(self):
        parts = {"palm": m3d.Manifold.cube([5, 5, 5]),
                 "finger": m3d.Manifold.cube([2, 2, 2]).translate([8, 0, 0])}
        slide = Joint(name="jaw", parent="palm", child="finger", kind="prismatic",
                      limits=[0, 3], guide_play_mm=0.4)
        with self.assertRaisesRegex(ValueError, "unrestrained"):
            _guide(parts, slide)

    def test_motor_limits_and_wrong_axis(self):
        from benchmarks.mechanism_suite import _robot
        plan = DesignPlan.model_validate(robot_plan("a"*64))
        parts = {"body": _robot()}
        for op in plan.operations:
            _apply(parts, op)
        bad = deepcopy(plan)
        bad.mechanism.joints[0].origin_mm[1] += 2
        with self.assertRaisesRegex(ValueError, "coaxial"):
            verify_mechanism(parts, {}, bad, {})
        plan.mechanism.loads.capacities["shoulder"] = .1
        audit = {}
        with self.assertRaisesRegex(ValueError, "capacity"):
            verify_mechanism(parts, {}, plan, audit)
        self.assertEqual(audit["loads"]["failures"][0]["joint"], "shoulder")
        self.assertAlmostEqual(audit["gauges"][0]["distance_mm"], 10)
        self.assertTrue(audit["motion"]["passed"])
