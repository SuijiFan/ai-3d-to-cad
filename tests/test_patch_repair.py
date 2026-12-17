"""Recover curved, creased and grooved surfaces whose central samples were damaged."""

import unittest

import numpy as np
import trimesh

from tripo_prod.patch_repair import repair_patch


def sheet(kind, amplitude, angle=.41):
    x, y = np.meshgrid(np.linspace(-20, 20, 81), np.linspace(-20, 20, 81))
    x, y = x.ravel(), y.ravel()
    i = np.arange(len(x)).reshape(81, 81)[:-1, :-1].ravel()
    faces = np.vstack((np.column_stack((i, i+1, i+82)), np.column_stack((i, i+82, i+81))))
    u, v = x*np.cos(angle)+y*np.sin(angle), -x*np.sin(angle)+y*np.cos(angle)
    z = .013*x**2 - .008*y**2 + .0002*x**2*y + .08*np.sin(.21*x)*np.cos(.14*y)
    if kind == "crease":
        z += .34*np.abs(u-1.4-.008*v**2)
    if kind == "groove":
        z -= 1.2*np.exp(-.5*((u+1.9+.009*v**2)/1.65)**2)
    error = amplitude*np.maximum(0., 1.-(x*x+y*y)/49)**3
    return trimesh.Trimesh(np.column_stack((x, y, z+error)), faces, process=False), z


def recover(mesh):
    return repair_patch(mesh, [0, 0, 0], [0, 0, 1], 10.)


class RepairTests(unittest.TestCase):
    def test_linear_and_curved_features_crossing_the_damage(self):
        for kind in ["smooth", "crease", "groove"]:
            with self.subTest(kind=kind):
                mesh, ref = sheet(kind, -1.7)
                fixed, audit = recover(mesh)
                self.assertTrue(audit["applied"], audit)
                outside = np.linalg.norm(mesh.vertices[:, :2], axis=1) >= 10
                np.testing.assert_array_equal(fixed.vertices[outside], mesh.vertices[outside])
                np.testing.assert_array_equal(fixed.faces, mesh.faces)
                self.assertLess(np.abs(fixed.vertices[:, 2]-ref).max(), .12)
                self.assertTrue((np.sum(mesh.face_normals*fixed.face_normals, axis=1) > 0).all())
                self.assertGreater(np.abs(mesh.vertices[:, 2]-ref).max(), 1.6)

    def test_leave_intact_features_unchanged(self):
        for kind in ["smooth", "crease", "groove"]:
            mesh, _ = sheet(kind, 0.)
            unchanged, audit = recover(mesh)
            self.assertFalse(audit["applied"], audit)
            self.assertIs(unchanged, mesh)

    def test_stop_at_a_real_hole(self):
        mesh, _ = sheet("smooth", 1.)
        mesh.update_faces(np.linalg.norm(mesh.triangles_center[:, :2]-[2, 0], axis=1) > 1.)
        self.assertEqual(recover(mesh)[1]["reason"], "hole_or_nonmanifold")

    def test_cannot_cross_another_sheet(self):
        mesh, _ = sheet("smooth", -1.5)
        for width in (2., 80.):
            plate = trimesh.creation.box([width, width, .1]).apply_translation([0., 0., -.5])
            _, audit = recover(trimesh.util.concatenate([mesh, plate]))
            self.assertFalse(audit["applied"], audit)

    def test_reject_invalid_normal_or_incomplete_collar(self):
        mesh, _ = sheet("smooth", 1.5)
        with self.assertRaises(ValueError):
            repair_patch(mesh, np.zeros(3), np.zeros(3), 10.)
        self.assertFalse(repair_patch(mesh, [16., 0., 0.], [0., 0., 1.], 10.)[1]["applied"])


if __name__ == "__main__":
    unittest.main()
