import tempfile
import unittest
from pathlib import Path

import numpy as np
import trimesh

from tripo_prod.revolve_rebuild import _surface, rebuild, rotation_profile


class SkinTests(unittest.TestCase):
    def test_common_axis_on_a_translated_cylinder(self):
        mesh = trimesh.creation.cylinder(radius=20, height=80, sections=96)
        mesh.apply_translation([8, -11, 40])
        report = rotation_profile(mesh)
        self.assertTrue(report["accepted"])
        np.testing.assert_allclose(report["center_xy_mm"], [8, -11], atol=.01)
        np.testing.assert_allclose(np.array(report["stations"])[:, 1], 20, atol=.02)
        np.testing.assert_allclose(np.array(report["stations"])[:, 2], 0, atol=.001)

    def test_lobed_section_rejects_revolution(self):
        mesh = trimesh.creation.cylinder(radius=20, height=80, sections=96)
        xy = mesh.vertices[:, :2]
        xy *= (1 + .12*np.sin(3*np.arctan2(xy[:, 1], xy[:, 0])))[:, None]
        report = rotation_profile(mesh)
        self.assertFalse(report["accepted"])
        self.assertGreater(report["p95_mm"], 2)

    def test_closed_solid_cannot_be_silently_hollowed(self):
        mesh = trimesh.creation.icosphere(radius=25, subdivisions=2)
        mesh.apply_translation([0, 0, 25])
        with tempfile.TemporaryDirectory() as d:
            with self.assertRaisesRegex(ValueError, "ported shell"):
                rebuild(mesh, Path(d))
            self.assertFalse((Path(d)/"assembly.step").exists())

    def test_periodic_bspline_is_a_single_face(self):
        u = np.linspace(0, 2*np.pi, 24, endpoint=False)[:, None]
        v = np.linspace(-np.pi/2, np.pi/2, 17)
        xyz = np.stack(np.broadcast_arrays(np.cos(u)*np.cos(v), np.sin(u)*np.cos(v), np.sin(v)), axis=2)
        shape = _surface(xyz * [20, 30, 10])
        self.assertTrue(shape.isValid())
        self.assertEqual([face.geomType() for face in shape.Faces()], ["BSPLINE"])
        self.assertAlmostEqual(shape.Volume() / (8000*np.pi), 1, delta=.005)


if __name__ == "__main__":
    unittest.main()
