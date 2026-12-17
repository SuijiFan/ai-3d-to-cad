import hashlib
import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import cadquery as cq
import numpy as np
import trimesh
from OCP.BRepAdaptor import BRepAdaptor_Surface

from tripo_prod.panel_step import export_panel


def panel():
    # Nonuniform spacing, unequal knot counts and a rotated, translated graph.
    u = np.r_[np.zeros(4), .21, .68, np.ones(4)]
    v = np.r_[np.zeros(4), .47, np.ones(4)]
    x, y = np.meshgrid(*[np.convolve(t, np.ones(3)/3, mode="valid")[1:-1]
                         for t in (u, v)], indexing="ij")
    z = 6*np.sin(3*x)*np.cos(2*y)+7*x
    axes = np.array([[.6, 0., -.8], [0., 1., 0.], [.8, 0., .6]])
    p = np.stack([x*50, y*32, z], axis=-1) @ axes + [25., 30., 45.]
    return dict(poles=p, knots_u=u, knots_v=v, thickness_mm=2.4, normal=axes[2])


def at_center(face):
    return np.asarray(BRepAdaptor_Surface(face.wrapped).Value(.5, .5).Coord())


class PanelExportTests(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)

    def test_rotated_coupon_and_editable_control_heights(self):
        spec = panel()
        output = export_panel(self.root, **spec)
        self.assertLess(output["panel"]["max_error_mm"], 1e-6)
        self.assertEqual(output["panel"]["control_shape"], [6, 5])
        self.assertEqual(output["panel"]["samples"], 70)
        self.assertAlmostEqual(output["coupon"]["volume_mm3"], 50*32*2.4, places=5)
        normal = spec["normal"]
        np.testing.assert_allclose(output["coupon"]["axis"], -normal)
        self.assertTrue(trimesh.load_mesh(self.root/"coupon.stl").is_volume)
        for name, sha in output["sha256"].items():
            self.assertEqual(sha, hashlib.sha256((self.root/name).read_bytes()).hexdigest())
        center = at_center(cq.importers.importStep(str(self.root/"panel.step")).val().Faces()[0])
        solid = cq.importers.importStep(str(self.root/"coupon.step")).val()
        centers = [at_center(f) for f in solid.Faces() if f.geomType() == "BSPLINE"]
        for expected in (center, center-2.4*normal):
            self.assertTrue(any(np.linalg.norm(expected-p) < 1e-6 for p in centers))
        edited = json.loads((self.root/"controls.json").read_bytes())
        edited["poles"][2][2] = (spec["poles"][2, 2]+normal).tolist()
        export_panel(self.root/"changed", **edited)
        face = cq.importers.importStep(str(self.root/"changed/panel.step")).val().Faces()[0]
        delta = at_center(face) - center
        self.assertGreater(delta @ normal, .05)
        np.testing.assert_allclose(np.cross(delta, normal), np.zeros(3), atol=1e-6)

    def test_invalid_direction_or_control_net(self):
        spec = panel()
        bad = spec["poles"].copy()
        bad[2, 2] = bad[0, 2]
        for key, value in [("normal", -spec["normal"]), ("poles", bad), ("thickness_mm", 0),
                           ("thickness_mm", None), ("thickness_mm", True),
                           ("knots_u", np.r_[np.zeros(4), .5, .5, np.ones(4)])]:
            with self.subTest(key=key), self.assertRaises(ValueError):
                export_panel(self.root, **{**spec, key: value})
        self.assertFalse(list(self.root.iterdir()))

    def test_corrupt_stl_cannot_release_step(self):
        with patch("tripo_prod.panel_step.trimesh.load_mesh", return_value=trimesh.Trimesh()):
            with self.assertRaisesRegex(ValueError, "STL"):
                export_panel(self.root, **panel())
        self.assertFalse(list(self.root.iterdir()))


if __name__ == "__main__":
    unittest.main()
