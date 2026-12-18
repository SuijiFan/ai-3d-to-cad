import json
import unittest

import numpy as np
import trimesh

from tripo_prod.collinear import retriangulate


def _tetra():
    # Point 2 subdivides edge 0-1 on only one side of a closed tetrahedron.
    return trimesh.Trimesh([[0, 0, 0], [2, 0, 0], [.75, 0, 0], [0, 1, 0], [0, 0, 1]],
                           [[2, 0, 1], [0, 3, 1], [0, 2, 4], [2, 1, 4], [0, 4, 3], [1, 3, 4]],
                           process=False)


class CollinearTests(unittest.TestCase):
    def test_closed_surface_preserves_coordinates_and_order(self):
        mesh = _tetra()
        self.assertTrue(mesh.is_volume)
        vertices, faces = mesh.vertices.copy(), mesh.faces.copy()
        volume, area = mesh.volume, mesh.area
        fixed = np.zeros(5, bool)
        changes = retriangulate(mesh, fixed)
        self.assertEqual(json.loads(json.dumps(changes)), [
            dict(faces=[0, 1], before=faces[:2].tolist(), after=[[0, 3, 2], [2, 3, 1]])])
        np.testing.assert_array_equal(mesh.vertices, vertices)
        np.testing.assert_array_equal(mesh.faces[2:], faces[2:])
        self.assertTrue(mesh.is_volume)
        self.assertTrue((mesh.area_faces > 0).all())
        self.assertEqual(mesh.euler_number, 2)
        self.assertAlmostEqual(mesh.volume, volume)
        self.assertAlmostEqual(mesh.area, area)
        self.assertEqual(retriangulate(mesh, fixed), [])

    def test_nearly_flat_is_not_collinear(self):
        mesh = _tetra()
        mesh.vertices[2, 1] = 1e-14
        self.assertEqual(retriangulate(mesh, np.zeros(5, bool)), [])

    def test_later_refusal_does_not_apply_first_flip(self):
        mesh = _tetra() + _tetra().apply_translation([4, 0, 0])
        before = mesh.faces.copy()
        for point in range(5, 9):
            fixed = np.zeros(10, bool)
            fixed[point] = True
            with self.assertRaisesRegex(ValueError, "protected_collinear_face"):
                retriangulate(mesh, fixed)
            np.testing.assert_array_equal(mesh.faces, before)
        self.assertEqual(len(retriangulate(mesh, np.zeros(10, bool))), 2)

    def test_invalid_neighbours_and_existing_diagonal(self):
        for other, reason in [
                ([], "ambiguous_collinear_neighbor"),
                ([[1, 0, 3], [1, 0, 4]], "ambiguous_collinear_neighbor"),
                ([[0, 1, 3]], "invalid_collinear_neighbor"),
                ([[1, 0, 2]], "invalid_collinear_neighbor"),
                ([[1, 0, 3], [3, 2, 4]], "conflicting_collinear_flip")]:
            with self.subTest(other=other):
                mesh = _tetra()
                mesh.faces = [[0, 1, 2], *other]
                before = mesh.faces.copy()
                with self.assertRaisesRegex(ValueError, reason):
                    retriangulate(mesh, np.zeros(5, bool))
                np.testing.assert_array_equal(mesh.faces, before)
        mesh = _tetra()
        mesh.vertices[3] = [1.5, 0., 0.]
        with self.assertRaisesRegex(ValueError, "degenerate_collinear_neighbor"):
            retriangulate(mesh, np.zeros(5, bool))
