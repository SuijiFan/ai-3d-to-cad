import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import trimesh

from tripo_prod.feature_fit import fit_features
from tripo_prod.feature_tool import _protect, _review, run
from tripo_prod.patch_tool import digest


class FeatureTests(unittest.TestCase):
    def test_locked_ray_inside_wide_face(self):
        vertices = np.array([[21.,0.,1.],[21.,2.,2.],[21.,-2.,2.],[0.,21.,1.]])
        mask = np.zeros((128, 41), bool)
        mask[0,15] = True
        fixed = _protect(vertices, np.array([[0,1,2]]), np.linspace(0,4,41),
                         mask, np.zeros_like(mask,int))
        np.testing.assert_array_equal(fixed,[True,True,True,False])

    def test_angular_origin_does_not_change_protection(self):
        a = np.arange(480)[:,None]*2*np.pi/480
        h = np.linspace(0, 36, 101)
        r = 26-4*np.exp(-((52*np.sin(a/2))**2+(h-14)**2)/6)
        r += .028*np.cos(59*a+2*h)
        t, mask = fit_features(r,36,.35)
        self.assertTrue(mask[0,39] and mask[-1,39] and not mask[240,39])
        shifted, other = fit_features(np.roll(r,93,axis=0),36,.35)
        np.testing.assert_array_equal(other, np.roll(mask,93,axis=0))
        np.testing.assert_allclose(shifted,np.roll(t,93,axis=0),atol=1e-10)

    def test_bad_grid_and_small_or_unimproved_review(self):
        flat = np.full((240,91), 15.)
        for bad in (0., -3., np.nan, np.inf):
            with self.assertRaisesRegex(ValueError,"invalid_feature_samples"):
                fit_features(flat,30,bad)
        with self.assertRaisesRegex(ValueError,"resolution"):
            fit_features(flat,200,.35)
        for flag, reason in [(True,"insufficient"),(False,"no_ripple")]:
            with self.assertRaisesRegex(ValueError,reason):
                _review(flat,flat,np.full((240,92),flag),30,.35)

    def test_whole_band_crosses_a_groove(self):
        with TemporaryDirectory() as folder:
            d = Path(folder)
            source, plan = d/"in.stl", d/"plan.json"
            z = np.linspace(-30,30,201)
            r = 22-.002*z*z+.02*np.cos(1.8*z)
            r[abs(z)<2] -= 3
            section = np.vstack([[0,-30],np.column_stack([r,z]),[0,30]])
            mesh = trimesh.creation.revolve(section,sections=180)
            mesh.export(source)
            spec = dict(source_sha256=digest(source),size_mm=60,normal=[0,0,1],
                        center_mm=[0,0,0],u_axis=[1,0,0],bands_mm=[[-24,24]],max_move_mm=.35)
            plan.write_text(json.dumps(spec))
            result = run(source,plan,d/"ok")
            self.assertTrue(result["passed"], result)
            self.assertFalse(result["ready_for_production"])
            old, new = (trimesh.load_mesh(p).triangles for p in (source,d/"ok/product.stl"))
            core = (abs(old[:,:,2])<=2.2).any(axis=1)
            np.testing.assert_array_equal(old[core],new[core])
            self.assertTrue(np.any(old!=new))
            # No fitted STEP should silently run through the retained groove.
            self.assertFalse(list((d/"ok").glob("*.step")))
            spec["max_move_mm"] = .0001
            plan.write_text(json.dumps(spec))
            refused = run(source,plan,d/"reject")
            self.assertFalse(refused["passed"])
            self.assertEqual([p.name for p in (d/"reject").iterdir()], ["audit.json"])
