import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import trimesh

from tripo_prod import contact_repair, freeform_scan
from tripo_prod.contact_scan import _triangle_gap, intersections


def dent(x=.35, depth=.008):
    # The four top faces pierce the floor of the same closed shell.
    points = [[x, 0, -depth]]
    for z in (.5, 0.):
        points.extend([[-1, -1, z], [1, -1, z], [1, 1, z], [-1, 1, z]])
    faces = [[5, 7, 6], [5, 8, 7]]
    for a in range(1, 5):
        b = a % 4+1
        faces.extend([[0, a, b], [b, a, a+4], [b, a+4, b+4]])
    return trimesh.Trimesh(points, faces, process=False)


class PunctureTests(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)

    def solve(self, mesh, name, **options):
        source = self.root/(name+".stl")
        mesh.export(source)
        inputs = dict(size_mm=2., contact_budget_mm=.05, puncture_gap_mm=.02)
        inputs.update(options)
        report = contact_repair.run(source, self.root/name, **inputs)
        self.assertFalse(report["ready_for_production"])
        if not report["passed"]:
            self.assertEqual(list((self.root/name).iterdir()), [self.root/name/"audit.json"])
        return report

    def test_clearance_on_one_and_two_target_triangles(self):
        for x, count in [(.35, 1), (0., 2)]:
            name = str(count)
            src = dent(x)
            self.assertTrue(src.is_volume)
            a = self.solve(src, name)
            self.assertTrue(a["passed"], a)
            edit, = a["contacts"]["edits"]
            self.assertEqual(len(edit["target_faces"]), count)
            self.assertEqual(edit["side"], "inside")
            self.assertGreaterEqual(edit["min_gap_mm"], .02)
            self.assertAlmostEqual(edit["move_mm"], .028, places=5)
            dst = self.root/name/"product.stl"
            mesh = trimesh.load_mesh(dst)
            self.assertTrue(mesh.is_volume)
            self.assertEqual(intersections(mesh.vertices, mesh.faces), [])
            orig = (src.triangles-src.bounds.mean(axis=0)).astype('f')
            got = trimesh.load_mesh(dst, process=False).triangles
            fixed = src.faces != 0
            np.testing.assert_allclose(got[fixed], orig[fixed], atol=1e-7)
            self.assertGreaterEqual(got[~fixed, 2].min()-got[0, 0, 2], .02)

    def test_requires_explicit_margin_and_enforces_budget(self):
        self.assertFalse(self.solve(dent(), "old", puncture_gap_mm=None)["passed"])
        for name, mesh, budget in [("small", dent(), .01), ("deep", dent(depth=.13), .05)]:
            result = self.solve(mesh, name, contact_budget_mm=budget)
            self.assertEqual(result["reason"], "contact_budget")
        for gap in (0., -.02, np.nan, np.inf):
            with self.assertRaisesRegex(ValueError, "invalid_puncture_gap"):
                self.solve(dent(), "bad", puncture_gap_mm=gap)
        with self.assertRaisesRegex(ValueError, "invalid_puncture_gap"):
            freeform_scan.run(None, None, size_mm=20., max_move_mm=.1, puncture_gap_mm=.01)

    def test_tip_keepout_and_no_change_when_clear(self):
        box = [[[.3, -.04, -.27], [.4, .04, -.24]]]
        result = self.solve(dent(), "pinned", protected_boxes_mm=box)
        self.assertEqual(result["reason"], "protected_contact")
        clean = self.solve(dent(depth=-.04), "clean")
        self.assertTrue(clean["passed"], clean)
        self.assertEqual(clean["contacts"]["edits"], [])

    def test_minimum_can_be_between_two_edge_interiors(self):
        a = np.array([[-1, 0, 0], [1, 0, 0], [0, -1, -1.]])
        b = np.array([[0, -1, .01], [0, 1, .01], [0, 0, 1.]])
        self.assertAlmostEqual(_triangle_gap(a, b), .01)

    def test_nearby_third_face_fails_even_with_no_intersection(self):
        block = trimesh.creation.box([.008, .008, .01])
        block.apply_translation([.35, 0, .038])
        pair = trimesh.util.concatenate([dent(), block])
        self.assertEqual(self.solve(pair, "close")["reason"], "puncture_clearance")
        block.apply_translation([0, 0, .18])
        pair = trimesh.util.concatenate([dent(), block])
        self.assertTrue(self.solve(pair, "far")["passed"])

    def test_interference_between_parts_is_not_a_puncture(self):
        block = trimesh.creation.box([2., 2., .5]).apply_translation([0., 0., -.25])
        cone = trimesh.convex.convex_hull(np.array([
            [.3, 0, -.008], [-.25, -.3, .3], [.65, -.2, .3], [.3, .5, .3]]))
        pair = trimesh.util.concatenate([cone, block])
        result = self.solve(pair, "assembly")
        self.assertEqual(result["reason"], "separate_puncture_shells")
