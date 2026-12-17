"""Geometry regression tests for shell registration in local coordinates."""

import json
import unittest

import manifold3d as m3d

from tripo_prod.fit_features import add_locators


M = m3d.Manifold


def _shells(z=0, depth=5.5, thickness=2.5):
    outside = M.cube([64, 42, 2 * (depth + thickness)], center=True)
    cavity = M.cube([60, 38, 2 * depth], center=True)
    top, bottom = (outside - cavity).translate([0, 0, z]).split_by_plane([0, 0, 1], z)
    return {"rear": bottom, "front": top}


def _spec(**changes):
    return dict(dict(base="rear", mate="front", centers_mm=[[-18, 0], [18, 0]], z_mm=0,
                     radius_mm=2, height_mm=3, clearance_mm=0.25, wall_mm=1.6), **changes)


class LocatorTests(unittest.TestCase):
    def test_seated_fit_and_vertical_removal(self):
        parts = _shells(z=12)
        before = parts.copy()
        report = add_locators(parts, _spec(z_mm=12))
        json.dumps(report, allow_nan=False)
        self.assertEqual(report["count"], 2)
        self.assertTrue(report["disassembly_verified"])
        for key, part in parts.items():
            self.assertEqual(part.status(), m3d.Error.NoError)
            self.assertEqual(len(part.decompose()), 1)
            self.assertGreater(part.volume(), before[key].volume())
            self.assertAlmostEqual((before[key] - part).volume(), 0.0)
            delta = part - before[key]
            self.assertAlmostEqual((delta - M.cube([60, 38, 11], center=True).translate([0, 0, 12])).volume(), 0)
        for shift in [0, 0.1, 1, 2.75, 3.1]:
            front = parts["front"].translate([0, 0, shift])
            self.assertAlmostEqual((front ^ parts["rear"]).volume(), 0)
        self.assertEqual(len(parts["rear"].slice(13).decompose()), 2)
        for row in report["locators"]:
            self.assertGreaterEqual(row["radial_clearance_mm"], 0.25 - 1e-6)
            self.assertAlmostEqual(row["axial_clearance_mm"], 2.5)

    def test_invalid_request_is_atomic(self):
        for spec in [
            _spec(centers_mm=[[0, 0], [31, 0]]), _spec(centers_mm=[[0, 0], [5, 0]]),
            _spec(centers_mm=[[0, 0], [32, 99]]), _spec(centers_mm=[]),
            _spec(centers_mm=[[0, float("nan")]]), _spec(z_mm=1), _spec(wall_mm=0),
            _spec(height_mm=5.4), _spec(height_mm=0.15), _spec(clearance_mm=-0.05),
            _spec(radius_mm=float("inf")), _spec(base="front"), _spec(chamfer_mm=2),
        ]:
            with self.subTest(spec=spec):
                parts = _shells()
                original = parts.copy()
                with self.assertRaises(ValueError):
                    add_locators(parts, spec)
                self.assertEqual(parts, original)

    def test_curved_skin_with_lead_in(self):
        outer = M.sphere(25, 48).scale([2.0, 1.5, 0.35])
        cavity = M.sphere(20, 48).scale([2.0, 1.5, 0.35])
        top, bottom = (outer - cavity).split_by_plane([0, 0, 1], 0)
        parts = {"front": top, "rear": bottom}
        report = add_locators(parts, _spec(chamfer_mm=0.4))
        for part in parts.values():
            self.assertAlmostEqual((part - outer).volume(), 0)
        self.assertEqual(report["chamfer_mm"], 0.4)
        root = parts["rear"].slice(2.4).area()
        tip = parts["rear"].slice(2.8).area()
        self.assertAlmostEqual(tip / root, (1.8 / 2) ** 2, places=5)

    def test_missing_or_insufficient_support(self):
        pierced = _shells()
        # An off-axis vent escapes a single ray test at the second centre.
        pierced["front"] -= M.cylinder(6, 0.35).translate([21, 0, 4])
        island = _shells()
        island["rear"] += M.cube([2, 2, 2]).translate([80, 80, -5])
        conflict = _shells()
        conflict["pcb"] = M.cube([50, 12, 1], center=True)
        for parts in [pierced, island, conflict, _shells(thickness=0.25), _shells(depth=2.8)]:
            original = parts.copy()
            with self.assertRaises(ValueError):
                add_locators(parts, _spec())
            self.assertEqual(parts, original)
