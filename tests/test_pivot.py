"""Geometric checks for a removable headed pivot pin."""

from io import BytesIO
import json
import unittest

import manifold3d as m3d
import numpy as np
import trimesh

from tripo_prod.pivot import add_pivot, verify_pivot
from tripo_prod.preprocess import from_manifold, to_manifold


M = m3d.Manifold


def _spec(**overrides):
    spec = dict(base="base", mate="link", name="axle", start_mm=[0, 0, -11], end_mm=[0, 0, 10],
                radius_mm=2.5, clearance_mm=0.35, head_radius_mm=4.5, head_height_mm=2,
                min_wall_mm=1.5, min_bearing_mm=3)
    return {**spec, **overrides}


def _stack():
    plate = M.cube([20, 20, 8], center=True)
    return {"base": plate.translate([0, 0, -6.5]), "link": plate.translate([0, 0, 5.5])}


def _fork():
    ear = M.cube([20, 20, 4], center=True)
    bridge = M.cube([3, 20, 20], center=True).translate([-8.5, 0, -0.5])
    return {"base": bridge + ear.translate([0, 0, -8.5]) + ear.translate([0, 0, 7.5]),
            "link": M.cube([12, 12, 9], center=True).translate([0, 0, -0.5])}


class PivotTests(unittest.TestCase):
    def test_through_pin_with_stop_and_single_sided_gap(self):
        parts = _stack()
        info = add_pivot(parts, _spec())
        json.dumps(info, allow_nan=False)
        pin = parts["axle"]
        self.assertAlmostEqual(pin.bounding_box()[2], -13)
        self.assertAlmostEqual(pin.bounding_box()[5], 10)
        self.assertAlmostEqual(info["head_gap_mm"], 0.5)
        self.assertTrue(info["passed"] and info["retention_verified"] and info["disassembly_verified"])
        self.assertEqual(info["withdrawal_axis"], [0, 0, -1])
        self.assertLess(10 - info["withdrawal_mm"], -10.5)
        self.assertGreater((pin.translate([0, 0, 0.6]) ^ parts["base"]).volume(), 0)
        for name in ("base", "link"):
            self.assertGreaterEqual(pin.min_gap(parts[name], 1), 0.35 - 1e-6)
            self.assertAlmostEqual(info["bearings"][name][0]["length_mm"], 8)

    def test_oblique_fork_stl_readback(self):
        frame = trimesh.transformations.rotation_matrix(0.83, [0.5, -1, 3])
        frame[:3, 3] = [141, 12.5, -20]
        parts = {k: v.transform(frame[:3]) for k, v in _fork().items()}
        spec = _spec()
        for point in ("start_mm", "end_mm"):
            spec[point] = (frame[:3] @ [*spec[point], 1]).tolist()
        add_pivot(parts, spec)
        for name, solid in parts.items():
            mesh = trimesh.load_mesh(BytesIO(from_manifold(solid).export(file_type="stl")), file_type="stl")
            parts[name] = to_manifold(mesh)
        report = verify_pivot(parts, spec)
        json.dumps(report, allow_nan=False)
        self.assertEqual(len(report["bearings"]["base"]), 2)
        self.assertEqual(len(report["bearings"]["link"]), 1)
        np.testing.assert_allclose(report["axis"], frame[:3, 2])
        self.assertGreaterEqual(report["radial_clearance_mm"], 0.3499)
        self.assertAlmostEqual(report["head_gap_mm"], 0.5, places=4)

    def test_invalid_inputs_or_insufficient_material_leave_parts_intact(self):
        for spec in (_spec(name="link"), _spec(mate="base"), _spec(head_radius_mm=2.8),
                     _spec(start_mm=[0, 0, 10]), _spec(start_mm=[0, 0, -10]),
                     _spec(end_mm=[0, 0, 9]), _spec(min_bearing_mm=8.1),
                     _spec(clearance_mm=0), _spec(radius_mm=float("nan")),
                     _spec(start_mm=[6, 0, -11], end_mm=[6, 0, 10])):
            with self.subTest(spec=spec):
                parts = _stack()
                original = parts.copy()
                with self.assertRaises(ValueError):
                    add_pivot(parts, spec)
                self.assertEqual(parts, original)

    def test_withdrawal_blocked_behind_head(self):
        parts = _stack()
        rear = M.cube([20, 20, 2], center=True).translate([0, 0, -18])
        rib = M.cube([2, 20, 10], center=True).translate([9, 0, -13])
        parts["base"] += rib + rear
        with self.assertRaises(ValueError):
            add_pivot(parts, _spec())

    def test_other_parts_checked_at_rest_only(self):
        parts = _stack()
        obstacle = M.cube([1, 1, 1], center=True)
        parts["stop"] = obstacle
        with self.assertRaises(ValueError):
            add_pivot(parts, _spec())
        parts["stop"] = obstacle.translate([0, 0, -20])
        self.assertTrue(add_pivot(parts, _spec())["passed"])

    def test_recheck_rejects_damaged_pin_hole_and_second_ear(self):
        parts = _fork()
        add_pivot(parts, _spec())
        for name, changed in (
            ("axle", parts["axle"].trim_by_plane([0, 0, 1], -11)),
            ("axle", parts["axle"].translate([0.01, 0, 0])),
            ("link", parts["link"] - M.cylinder(12, 3.1, 3.1, 64, center=True)),
            ("link", parts["link"] + M.cube([1, 1, 1], center=True).translate([2.9, 0, 0])),
            ("base", parts["base"] - M.cube([2, 2, 6], center=True).translate([5, 0, 7.5])),
            ("base", parts["base"] - M.cylinder(6, 3.1, 3.1, 64).translate([0, 0, 5])),
        ):
            with self.subTest(part=name), self.assertRaises(ValueError):
                verify_pivot({**parts, name: changed}, _spec())
