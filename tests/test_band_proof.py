import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import numpy as np
import trimesh

from tripo_prod.band_fit import fit_band
from tripo_prod.band_proof import export_proof


class BandProofTests(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.path = Path(temp.name)
        self.spec = fit_band(np.broadcast_to(np.linspace(25., 35., 50), (180, 50)), 24., .1)[:3]

    def test_open_bore_known_volume(self):
        band = self.path/"band.step"
        band.write_bytes(b"world coordinates")
        r = export_proof(self.path, *self.spec)
        json.dumps(r, allow_nan=False)
        self.assertEqual(band.read_bytes(), b"world coordinates")
        self.assertAlmostEqual(r["sampled_min_radial_mm"], 2.4)
        self.assertAlmostEqual(r["sampled_max_radial_mm"], 3.36, places=3)
        expected = np.pi*24*(25**2+25*35+35**2)/3*(1-(1-2.4/25)**2)
        self.assertLess(abs(r["volume_mm3"]/expected-1), .0001)
        mesh = trimesh.load_mesh(self.path/"parts/proof.stl")
        self.assertEqual(mesh.euler_number, 0)
        self.assertTrue(mesh.is_volume)
        np.testing.assert_allclose(mesh.bounds[:, 2], [0., 24.], atol=1e-5)

    def test_reject_closed_bore_and_nonplanar_end(self):
        panels, ku, kv = self.spec
        too_small = np.array(panels)*[.05, .05, 1.]
        tilted = np.array(panels)
        tilted[1, 3, -1, 2] += .1
        for data in (too_small, tilted):
            with self.assertRaises(ValueError):
                export_proof(self.path, data, ku, kv)
            self.assertFalse(list(self.path.iterdir()))

    def test_stl_corruption_cannot_release_step(self):
        with patch("tripo_prod.band_proof.trimesh.load_mesh", return_value=trimesh.creation.box()):
            with self.assertRaisesRegex(ValueError, "STL"):
                export_proof(self.path, *self.spec)
        self.assertFalse(list(self.path.iterdir()))


if __name__ == "__main__":
    unittest.main()
