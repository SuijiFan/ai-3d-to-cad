import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import trimesh

from tripo_prod import contact_repair, freeform_scan
from tripo_prod.contact_scan import intersections
from tests.test_puncture import dent


def coupon(crease=False):
    # The two rings are intact. Only the central sample is pushed through the floor.
    points = [[0, 0, -.008]]
    for radius in (.5, 1., 1.):
        for i in range(8):
            x, y = radius*np.array([np.cos(i*np.pi/4), np.sin(i*np.pi/4)])
            z = .36+.05*x+.07*x*y+.08*x*x-.03*y*y
            if crease:
                z = .36+.8*abs(y)
            points.append([x, y, z if len(points) <= 16 else 0.])
    faces = []
    for i in range(8):
        a, b = 1+i, 1+(i+1) % 8
        faces.append([0, a, b])
        for offset in (0, 8):
            c, d = a+offset, b+offset
            faces.extend([[d, c, c+8], [d, c+8, d+8]])
    faces.extend([[17, i+1, i] for i in range(18, 24)])
    return trimesh.Trimesh(points, faces, process=False)


class ReconstructionTests(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)

    def solve(self, mesh, name, **options):
        source = self.root/(name+".stl")
        self.assertTrue(mesh.is_volume)
        mesh.export(source)
        inputs = dict(size_mm=float(mesh.extents.max()), contact_budget_mm=.6,
                      puncture_gap_mm=.02, reconstruct_punctures=True)
        inputs.update(options)
        report = contact_repair.run(source, self.root/name, **inputs)
        self.assertFalse(report["ready_for_production"])
        if not report["passed"]:
            self.assertEqual(list((self.root/name).iterdir()), [self.root/name/"audit.json"])
        return report

    def test_curvature_recovery_in_rotated_frame(self):
        mesh = coupon()
        rotation = trimesh.transformations.rotation_matrix(.91, [1., 2., -1.])
        mesh.apply_transform(rotation)
        result = self.solve(mesh, "rotated")
        self.assertTrue(result["passed"], result)
        edit, = result["contacts"]["edits"]
        self.assertLess(edit["reconstruction"]["fit_rms_mm"], 1e-6)
        self.assertGreater(edit["neighbor_turn_deg"], 20.)
        self.assertAlmostEqual(edit["move_mm"], .368, places=5)
        self.assertGreaterEqual(edit["min_gap_mm"], .02)
        expected = mesh.vertices-mesh.bounds.mean(axis=0)
        expected[0] += .368*rotation[:3, 2]
        dst = self.root/"rotated"/"product.stl"
        got = trimesh.load_mesh(dst, process=False)
        np.testing.assert_allclose(got.triangles, expected[mesh.faces], atol=4e-7)
        other = trimesh.load_mesh(dst)
        self.assertEqual(intersections(other.vertices, other.faces), [])

    def test_straight_groove_and_narrow_rib(self):
        for name in ("groove", "rib"):
            mesh = coupon()
            y = abs(mesh.vertices[1:17, 1])
            mesh.vertices[1:17, 2] = .32+(.15*y if name == "groove" else -.12*np.minimum(y, .36))
            result = self.solve(mesh, name)
            self.assertTrue(result["passed"], result)
            edit, = result["contacts"]["edits"]
            self.assertEqual(edit["reconstruction"]["model"], "crease")
            self.assertAlmostEqual(edit["move_mm"], .328, places=5)

    def test_competing_predictions_do_not_fill_a_bent_channel(self):
        mesh = coupon()
        x, y = mesh.vertices[1:17, :2].T
        mesh.vertices[1:17, 2] = .32+.12*abs(y+.26*abs(x))
        result = self.solve(mesh, "bent")
        self.assertEqual(result["reason"], "ambiguous_reconstruction_crease")

    def test_unresolved_crossing_ribs_withhold_geometry(self):
        mesh = coupon()
        x, y = mesh.vertices[1:17, :2].T
        mesh.vertices[1:17, 2] = .116-.09*np.minimum(abs(x), abs(y))
        result = self.solve(mesh, "crossing")
        self.assertEqual(result["reason"], "uncertain_reconstruction_gain")

    def test_no_clipping_or_silent_fallback(self):
        self.assertEqual(self.solve(coupon(), "budget", contact_budget_mm=.05)["reason"],
                         "contact_budget")
        box = [[[-.05, -.05, .08], [.05, .05, .18]]]
        self.assertEqual(self.solve(coupon(), "pinned", protected_boxes_mm=box)["reason"],
                         "protected_contact")
        for mesh, name in [(coupon(True), "crease"), (dent(), "no_collar")]:
            result = self.solve(mesh, name)
            self.assertFalse(result["passed"], result)
            self.assertIn("reconstruction", result["reason"])

    def test_combined_export_requires_stationary_support(self):
        mesh = coupon()
        editable = np.zeros(len(mesh.vertices), bool)
        editable[10] = True  # Second ring, outside all damaged triangles.
        with self.assertRaisesRegex(ValueError, "moving_reconstruction_collar"):
            contact_repair.checked_export(
                self.root/"source.stl", mesh, self.root, {}, np.zeros_like(mesh.vertices),
                editable, np.zeros((len(mesh.faces), 3)), [], .6, .02, True)
        self.assertFalse((self.root/"product.stl").exists())

    def test_opt_in_and_clean_control(self):
        with self.assertRaisesRegex(ValueError, "invalid_puncture_gap"):
            self.solve(coupon(), "missing", puncture_gap_mm=None)
        with self.assertRaisesRegex(ValueError, "invalid_puncture_gap"):
            freeform_scan.run(None, None, size_mm=2., max_move_mm=.6,
                              contact_budget_mm=.6, reconstruct_punctures=True)
        old = self.solve(coupon(), "old", reconstruct_punctures=False)
        edit, = old["contacts"]["edits"]
        self.assertAlmostEqual(edit["move_mm"], .028, places=5)
        self.assertNotIn("reconstruction", edit)
        mesh = coupon()
        mesh.vertices[0, 2] = .36
        control = self.solve(mesh, "clean")
        self.assertEqual(control["contacts"]["edits"], [])
