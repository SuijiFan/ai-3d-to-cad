import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np
import trimesh

from tripo_prod.band_fit import fit_band
from tripo_prod.band_tool import _review, run
from tripo_prod.patch_tool import digest


class BandToolTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.source = self.root/"drum.stl"
        self.plan = self.root/"bands.json"
        z = np.linspace(-28, 28, 161)
        r = 20-.003*z*z+.04*np.cos(1.6*z)
        r[abs(z) < 2] -= 2.
        profile = np.vstack([[0.,-28], np.column_stack([r,z]), [0.,28]])
        drum = trimesh.creation.revolve(profile, sections=144)
        drum.apply_transform(trimesh.transformations.rotation_matrix(np.pi/2, [0,1,0]))
        drum.export(self.source)
        self.spec = dict(source_sha256=digest(self.source), size_mm=56, center_mm=[0,0,0],
                         normal=[1,0,0], u_axis=[0,1,0], bands_mm=[[-24,-5],[5,24]], max_move_mm=.2)

    def rebuild(self, name, **overrides):
        self.plan.write_text(json.dumps(dict(self.spec, **overrides)))
        return run(self.source, self.plan, self.root/name)

    def test_two_bands_keep_groove_and_export_shells(self):
        result = self.rebuild("ok")
        self.assertTrue(result["passed"], result)
        self.assertFalse(result["ready_for_production"])
        self.assertEqual(len(result["bands"]), 2)
        for band in result["bands"]:
            self.assertEqual(band["band"]["seams"], 4)
            self.assertTrue(band["proof"]["stl_closed"])
            self.assertEqual(band["motion"]["reversed_after"], 0)
        orig = trimesh.load_mesh(self.source)
        final = trimesh.load_mesh(self.root/"ok/product.stl")
        for m in (orig,final):
            self.assertTrue(m.is_volume)
        fixed = orig.triangles[np.any(abs(orig.triangles[:,:,0]) <= 5, axis=1)]
        same = final.triangles[np.any(abs(final.triangles[:,:,0]) <= 5, axis=1)]
        np.testing.assert_array_equal(fixed, same)

    def test_no_models_when_second_band_or_proof_fails(self):
        for name, intervals, reason in [("cross", [[-24,-8],[-6,24]], "steep"),
                                        ("overlap", [[-15,-7],[-9,5]], "dimensions"),
                                        ("empty", [], "dimensions")]:
            self.assertIn(reason, self.rebuild(name,bands_mm=intervals)["reason"])
            self.assertEqual([p.name for p in (self.root/name).iterdir()], ["audit.json"])
        with patch("tripo_prod.band_tool.export_proof", side_effect=ValueError("bad proof")):
            self.assertEqual(self.rebuild("cad")["reason"], "bad proof")
        self.assertEqual([p.name for p in (self.root/"cad").iterdir()], ["audit.json"])
        with self.assertRaisesRegex(ValueError,"source_mismatch"):
            self.rebuild("bad", source_sha256="unknown")

    def test_local_seam_regression_hidden_by_global_improvement(self):
        before = np.full((640,96),36.)
        before[40:120] += .05*(-1.)**np.arange(96)
        after = np.full_like(before,36.)
        after[-6:] += .04*(-1.)**np.arange(96)
        with self.assertRaisesRegex(ValueError,"ripple"):
            _review(before, after, 36, .3)

    def test_missing_negative_and_incomplete_samples(self):
        for x in (np.nan, 0., -1., np.inf):
            r = np.full((240,64), 28.)
            r[2,3] = x
            with self.assertRaisesRegex(ValueError,"invalid_band_samples"):
                fit_band(r, 25, .35)
        with self.assertRaisesRegex(ValueError,"invalid_band_samples"):
            fit_band(np.ones((40,50)), 25, .35)
