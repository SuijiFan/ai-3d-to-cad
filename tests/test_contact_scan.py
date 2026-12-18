import unittest

import numpy as np

from tripo_prod.contact_scan import _exact, intersections


class ContactScanTests(unittest.TestCase):
    def pairs(self, points, faces):
        return intersections(np.array(points, float), np.array(faces, int))

    def test_disjoint_indices_include_coplanar_overlap_and_touches(self):
        a = [[0, 0, 0], [2, 0, 0], [0, 2, 0]]
        for b, hit in [
            ([[1, 0, 0], [2, 0, 0], [2, -1, 0]], True),
            ([[.2, .2, 0], [.3, .2, 0], [.2, .3, 0]], True),
            ([[1.1, 1, 0], [2, 1, 0], [2, 2, 0]], False),
            ([[.5, .5, -1], [.5, .5, 1], [1, .5, 1]], True),
            ([[.5, .5, 1e-14], [.5, .5, 1], [1, .5, 1]], False),
        ]:
            self.assertEqual(self.pairs(a+b, [[0, 1, 2], [3, 4, 5]]), [(0, 1)] if hit else [])

    def test_legal_shared_boundary_vs_extra_intersection(self):
        a = [[0, 0, 0], [2, 0, 0], [0, 2, 0]]
        for b, hit in [([1, -1, 0], False), ([1, 1, 0], True), ([1, 1, 1e-14], False)]:
            self.assertEqual(self.pairs(a+[b], [[0, 1, 2], [3, 1, 0]]), [(0, 1)] if hit else [])
        for b, hit in [([[-1, 0, 0], [0, -1, 0]], False), ([[1, 1, 0], [0, -1, 0]], True),
                       ([[1, 1, -1], [1, 1, 1]], True), ([[-1, 1, -1], [-1, 1, 1]], False)]:
            self.assertEqual(self.pairs(a+b, [[0, 1, 2], [3, 0, 4]]), [(0, 1)] if hit else [])

    def test_precision_change_and_degenerate_face(self):
        v = np.array([[0, 0, 10], [2, 0, 10], [0, 2, 10],
                      [.5, .5, 10+1e-8], [.5, .5, 11], [1, .5, 11]])
        faces = np.arange(6).reshape(2, 3)
        self.assertEqual(intersections(v, faces), [])
        self.assertEqual(intersections(v.astype('f'), faces), [(0, 1)])
        with self.assertRaisesRegex(ValueError, "degenerate"):
            self.pairs([[0, 0, 0], [1, 0, 0], [2, 0, 0]], [[0, 1, 2]])

    def test_projection_filter_matches_integer_pairs(self):
        # Coplanarity, shared edges, true overlaps, and almost flat creases.
        rng = np.random.default_rng(611)
        points = np.array([(x, y, 2*x-3*y) for x in range(6) for y in range(5)], float)
        faces = np.array([rng.choice(len(points), 3, replace=False) for _ in range(70)])
        a, b, c = points[faces].transpose(1, 0, 2)
        faces = faces[np.any(np.cross(b-a, c-a) != 0, axis=1)]
        for tilt in (0., 1e-12, .25):
            v = points.copy()
            v[::3, 2] += tilt
            expected = [(i, j) for i, left in enumerate(faces) for j in range(i+1, len(faces))
                        if _exact(v, left.tolist(), faces[j].tolist())]
            self.assertEqual(intersections(v, faces), expected)
