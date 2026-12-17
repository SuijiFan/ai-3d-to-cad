"""Kinematic and shape checks for the captured push button."""

import json
from io import BytesIO
import unittest

import manifold3d as m3d
import trimesh

from tripo_prod.button import add_button, verify_button
from tripo_prod.preprocess import from_manifold, to_manifold


M = m3d.Manifold


def _spec(**changes):
    spec = dict(part="front", name="key", center_mm=[4, -2], inner_z_mm=5, radius_mm=5.05,
                clearance_mm=0.35, lip_radius_mm=6.3, lip_height_mm=1.4, axial_gap_mm=0.3, travel_mm=1.2)
    return {**spec, **changes}


def _parts():
    box = M.cube([50, 40, 16], center=True)
    cavity = M.cube([46, 36, 10], center=True)
    top, lower = (box - cavity).split_by_plane([0, 0, 1], -2)
    raised = M.sphere(4.5, 48).scale([1, 1, 0.45]).translate([4, -2, 8])
    return {"front": top + raised, "rear": lower}


class ButtonTests(unittest.TestCase):
    def test_real_surface_retention_and_inward_removal(self):
        parts = _parts()
        before = parts["front"]
        info = add_button(parts, _spec())
        json.dumps(info, allow_nan=False)
        key, shell = parts["key"], parts["front"]
        self.assertEqual(len(key.decompose()), 1)
        self.assertEqual(len(shell.decompose()), 1)
        self.assertTrue(info["press_verified"] and info["retention_verified"] and info["disassembly_verified"])
        self.assertFalse(info["return_spring"])
        self.assertIn("rear", info["remove_first"])
        self.assertGreaterEqual(info["radial_clearance_mm"], 0.35 - 1e-6)
        # The entire original relief at Z>8 belongs to the button.
        relief = before.trim_by_plane([0, 0, 1], 8)
        self.assertAlmostEqual((relief - key).volume(), 0)
        self.assertAlmostEqual((shell ^ relief).volume(), 0)
        for dz in [-1.2, -0.6, 0.0, 0.3]:
            moved = key.translate([0, 0, dz])
            for fixed in (shell, parts["rear"]):
                self.assertAlmostEqual((moved ^ fixed).volume(), 0)
        self.assertGreater((shell ^ key.translate([0, 0, 0.4])).volume(), 0)
        self.assertLess(key.bounding_box()[5] - info["withdrawal_mm"], shell.bounding_box()[2])

    def test_reject_wrong_face_edge_or_unretained_lip(self):
        for spec in [_spec(inner_z_mm=4), _spec(inner_z_mm=5.1), _spec(center_mm=[20, 0]),
                     _spec(name="rear"), _spec(lip_radius_mm=5.3), _spec(travel_mm=12),
                     _spec(clearance_mm=0), _spec(axial_gap_mm=float("nan"))]:
            with self.subTest(spec=spec):
                parts = _parts()
                original = parts.copy()
                with self.assertRaises(ValueError):
                    add_button(parts, spec)
                self.assertEqual(parts, original)

    def test_midstroke_collision_is_not_missed(self):
        parts = _parts()
        # A thin stop enters the path of the lip between two collision-free poses.
        parts["stop"] = M.cube([0.25, 0.25, 0.2], center=True).translate([9.9, -2, 4])
        original = parts.copy()
        with self.assertRaises(ValueError):
            add_button(parts, _spec(lip_height_mm=0.3, travel_mm=1.4))
        self.assertEqual(parts, original)


def _move(name, dz=-1):
    return dict(part=name, direction=[0, 0, dz], distance_mm=40, step_mm=40)


class ReadbackTests(unittest.TestCase):
    def setUp(self):
        parts = _parts()
        add_button(parts, _spec())
        self.parts = {}
        for name, solid in parts.items():
            data = from_manifold(solid).export(file_type="stl")
            self.parts[name] = to_manifold(trimesh.load_mesh(BytesIO(data), file_type="stl"))
        self.moves = [_move("rear"), _move("key")]

    def test_valid_relative_removal_directions(self):
        for moves in (self.moves, [_move("front", 1), _move("rear")]):
            report = verify_button(self.parts, _spec(), [], moves)
            self.assertTrue(report["passed"] and report["retention_verified"])
            self.assertGreater(report["stop_area_mm2"], 30)
            json.dumps(report, allow_nan=False)

    def test_cannot_jump_through_lip_or_rear(self):
        for moves in ([_move("key", 1), _move("rear")], [_move("key"), _move("rear")],
                      [_move("front"), _move("rear")]):
            with self.assertRaises(ValueError):
                verify_button(self.parts, _spec(), [], moves)

    def test_removed_lip_invalidates_prior_check(self):
        self.parts["key"] = self.parts["key"].trim_by_plane([0, 0, 1], 4.7)
        with self.assertRaises(ValueError):
            verify_button(self.parts, _spec(), [], self.moves)

    def test_recessed_seat_cannot_claim_the_original_release_limit(self):
        # There is still contact at 0.475 mm, but the lip no longer stops at 0.3 mm.
        self.parts["front"] -= M.cylinder(0.2, 7, 7, 64).translate([4, -2, 4.9])
        with self.assertRaises(ValueError):
            verify_button(self.parts, _spec(), [], self.moves)

    def test_press_sweep_respects_reserved_space(self):
        box = dict(name="pcb", min_mm=[3, -3, 2.2], max_mm=[5, -1, 3.1])
        with self.assertRaisesRegex(ValueError, "pcb"):
            verify_button(self.parts, _spec(), [box], self.moves)
