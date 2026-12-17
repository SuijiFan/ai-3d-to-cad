import unittest

import numpy as np
import trimesh

from tripo_prod.patch_scan import scan_patches


def sheet(z, hole=None):
    x, y = np.meshgrid(np.linspace(-14., 14., 141), np.linspace(-14., 14., 141))
    vertices = np.stack([x, y, z(x, y)], axis=-1).reshape(-1, 3)
    ids = np.arange(x.size).reshape(x.shape)[:-1, :-1].reshape(-1, 1)
    f = np.vstack([ids + [0, 1, 142], ids + [0, 142, 141]])
    if hole is not None:
        f = f[~hole(x, y).ravel()[f].any(axis=1)]
    return trimesh.Trimesh(vertices, f, process=False)


def relief(x, y):
    return .55*np.clip(1.-((x-5)**2+y*y)/6, 0., 1.)**2 - .48*np.clip(1.-((x+5)**2+y*y)/6, 0., 1.)**2


class PatchScanTests(unittest.TestCase):
    def test_compact_relief_on_curved_sheet(self):
        mesh = sheet(lambda x, y: .01*x*x + .003*x*y + relief(x, y))
        before = mesh.vertices.copy()
        rows = scan_patches(mesh, 3.)
        np.testing.assert_array_equal(mesh.vertices, before)
        self.assertEqual([r["kind"] for r in rows], ["bump", "dent"])
        for r, x, h in zip(rows, [5., -5.], [.55, .48]):
            np.testing.assert_allclose(r["center_mm"][:2], [x, 0], atol=.2)
            self.assertAlmostEqual(r["score_mm"], h, delta=.01)
            self.assertLess(r["ring_rms_mm"], .01)
            self.assertGreater(r["normal"][2], .95)

    def test_radius_scaled_with_part(self):
        m = sheet(relief)
        m.apply_scale(.1)
        rows = scan_patches(m, .3, limit=1)
        self.assertEqual(len(rows), 1)
        self.assertAlmostEqual(rows[0]["score_mm"], .055, delta=.003)

    def test_step_crease_and_open_hole(self):
        for mesh in [
            sheet(lambda x, y: np.where(x*x+y*y < 4., .55, 0.)),
            sheet(lambda x, y: .2*np.abs(x)),
            sheet(lambda x, y: -.12*np.clip(1.-x*x/.35**2, 0., 1.)**2),
            sheet(lambda x, y: .55*np.clip(1.-(x*x+y*y)/6, 0., 1.)**2,
                  hole=lambda x, y: x*x+y*y < .04),
        ]:
            self.assertEqual(scan_patches(mesh, 3.), [])

    def test_invalid_or_sparse_input(self):
        small = trimesh.creation.box()
        self.assertEqual(scan_patches(small, 2.), [])
        for radius, limit in [(0, 1), (np.nan, 1), (1, 0)]:
            with self.assertRaises(ValueError):
                scan_patches(small, radius, limit)


if __name__ == "__main__":
    unittest.main()
