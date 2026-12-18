import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import trimesh

from tripo_prod import contact_repair, wall_repair, wall_scan


class WallRepairTests(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        plate = trimesh.creation.box(extents=[10., 10., 1.05])
        for _ in range(4):
            plate = plate.subdivide()
        source = self.root/"plate.stl"
        plate.export(source)
        self.folder = self.root/"checked"
        result = contact_repair.run(source, self.folder, size_mm=10.)
        self.assertTrue(result["passed"], result.get("reason"))
        self.mesh = trimesh.load_mesh(self.folder/"product.stl")
        self.face = int(np.linalg.norm(self.mesh.triangles_center-[0., 0., .525], axis=1).argmin())

    def solve(self, name, **kw):
        spec = dict(face=self.face, center_mm=[0., 0., .525], radius_mm=1.3, blend_mm=2.,
                    offset_mm=.2, min_wall_mm=1.2)
        spec.update(kw)
        report = wall_repair.run(self.folder, self.root/name, **spec)
        self.assertFalse(report["ready_for_production"])
        if not report["passed"]:
            self.assertEqual(list((self.root/name).iterdir()), [self.root/name/"audit.json"])
        return report

    def test_single_side_and_stationary_back(self):
        r = self.solve("new", blend_mm=3.)
        self.assertTrue(r["passed"], r.get("reason"))
        self.assertAlmostEqual(r["review"]["seed_chord_before_mm"], 1.05, places=5)
        self.assertAlmostEqual(r["review"]["seed_chord_after_mm"], 1.25, places=5)
        out = trimesh.load_mesh(self.root/"new/product.stl")
        fixed = np.ones(len(out.faces), bool)
        fixed[r["wall"]["affected_faces"]] = False
        np.testing.assert_array_equal(out.triangles[fixed], self.mesh.triangles[fixed])
        self.assertTrue((self.mesh.triangles[~fixed, :, 2] > 0).all())

    def test_scan_detects_a_thin_plate_and_keeps_the_measurement(self):
        thin = wall_scan.run(self.folder, self.root/"thin", min_wall_mm=1.2,
                             dense_box_mm=[-1., -1., .4, 1., 1., .6])
        self.assertEqual(thin["invalid_samples"], 0)
        self.assertGreater(thin["short_opposed"], 20000)
        self.assertAlmostEqual(thin["witnesses"][0]["chord_mm"], 1.05, places=5)
        self.assertEqual(thin["edited_samples"], 0)
        self.assertGreater(thin["dense_faces"], 0)
        self.assertEqual(thin["dense_short_opposed"], 7*thin["dense_faces"])
        with self.assertRaisesRegex(ValueError, "empty_wall_box"):
            wall_scan.run(self.folder, self.root/"missing", min_wall_mm=1.2,
                          dense_box_mm=[8., 8., 8., 9., 9., 9.])
        healthy = wall_scan.run(self.folder, self.root/"ok", min_wall_mm=.9)
        self.assertEqual(healthy["short_opposed"], 0)
        self.assertFalse(healthy["ready_for_production"])

    def test_refuse_insufficient_offset_and_unnecessary_motion(self):
        # The centre reaches the target, but the outer triangles already
        # enter the taper on this deliberately coarse plate.
        self.assertEqual(self.solve("narrow")["reason"], "wall_separation_not_verified")
        self.assertEqual(self.solve("small", offset_mm=.04)["reason"], "wall_separation_not_verified")
        self.assertEqual(self.solve("healthy", min_wall_mm=.8)["reason"], "missing_wall_witness")
        self.assertEqual(self.solve("wrong", center_mm=[4., 0., 0.])["reason"], "wall_seed_outside")

    def test_keepout_and_changed_input(self):
        path = self.folder/"audit.json"
        audit = json.loads(path.read_bytes())
        audit["plan"]["protected_boxes_mm"] = [[[-.2, -.2, .61], [.2, .2, .7]]]
        path.write_text(json.dumps(audit), encoding="utf8")
        self.assertEqual(self.solve("locked")["reason"], "protected_wall")
        with (self.folder/"product.stl").open("ab") as f:
            f.write(b"x")
        with self.assertRaisesRegex(ValueError, "unverified_wall_input"):
            self.solve("tamper")

    def test_crossed_edges_require_surface_test(self):
        # All cross-sheet vertex pairs are far apart, but the faces overlap in XY.
        left = np.array([[[-4., -1., 1.], [4., -1., 1.], [0., 1., 1.]]])
        right = np.array([[[-1., -4., 0.], [0., 4., 0.], [1., -4., 0.]]])
        with self.assertRaisesRegex(ValueError, "wall_separation_not_verified"):
            wall_repair._separation(left, right, 1.2)
        self.assertEqual(wall_repair._separation(left, right, .99), 1)
