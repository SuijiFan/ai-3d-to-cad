import json
import tempfile
import unittest
from pathlib import Path

import numpy as np
import trimesh

from tripo_prod.patch_tool import digest
from tripo_prod.skin_fit import basis, fit_skin, greville
from tripo_prod.skin_tool import _align, frame_of, run


class FitTests(unittest.TestCase):
    def test_tilted_cubic_and_linear_coordinates(self):
        x, y = np.meshgrid(np.linspace(0,1,110), np.linspace(0,1,70), indexing="ij")
        z = 2*x**3-.8*y**3+4*x*y-.01
        p, ku, kv, audit = fit_skin(z, 70., 51., .2)
        self.assertEqual(audit["selected"]["controls"], [4,4])
        u, v = basis(x[:,0], ku), basis(y[0], kv)
        np.testing.assert_allclose(u @ greville(ku), x[:,0], atol=1e-10)
        np.testing.assert_allclose(u @ p @ v.T, z, atol=1e-10)

    def test_refuse_missing_and_discontinuous_data(self):
        z = np.zeros((76,81))
        z[28,37] = np.nan
        with self.assertRaisesRegex(ValueError, "missing"):
            fit_skin(z, 36, 40, .2)
        z[28:] = 4.
        with self.assertRaisesRegex(ValueError, "steep"):
            fit_skin(z, 36, 40, .2)
        with self.assertRaisesRegex(ValueError, "invalid_panel_frame"):
            frame_of(dict(center_mm=[0,0,0], u_axis=[0,0,1], normal=[0,0,1]))

    def test_chart_sliver_moves_inside_while_anchors_remain(self):
        p = np.array([[0.,0.,0.],[1.,0.,0.],[.6,-.0001,0.],[0.,1.,0.]])
        f = np.array([[0,1,2],[0,2,3],[2,1,3]])
        locked = np.array([True,True,False,True])
        frozen = p[locked].copy()
        _align(p, f, locked)
        np.testing.assert_array_equal(p[locked], frozen)
        self.assertGreater(p[2,1], 0.)
        with self.assertRaisesRegex(ValueError, "not_a_height_chart"):
            _align(p, f[:,::-1], locked)

    def test_archive_gate_and_locked_frame(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            raw = root/"box.stl"
            plan = root/"region.json"
            solid = trimesh.creation.box([40.,40.,14.])
            for _ in range(6):
                solid = solid.subdivide()
            v = solid.vertices
            face = v[:,2] == 7.
            v[face,2] += .06*np.sin(v[face,0]*1.3)*np.cos(v[face,1]*1.1)
            solid.export(raw)
            job = dict(source_sha256=digest(raw), size_mm=40., center_mm=[0.,0.,7.],
                       normal=[0,0,1], u_axis=[1,0,0], width_mm=28., height_mm=24.,
                       max_move_mm=.2, thickness_mm=2.)
            plan.write_text(json.dumps(job))
            result = run(raw, plan, root/"ok")
            self.assertTrue(result["passed"], result)
            self.assertGreater(result["motion"]["locked_perimeter_vertices"], 0)
            self.assertLess(result["review"]["ripple_after_mm"], result["review"]["ripple_before_mm"])
            self.assertTrue((root/"ok/parts/coupon.stl").is_file())
            job["max_move_mm"] = .001
            plan.write_text(json.dumps(job))
            refused = run(raw, plan, root/"refuse")
            self.assertFalse(refused["passed"])
            self.assertEqual([x.name for x in (root/"refuse").iterdir()], ["audit.json"])
            job["source_sha256"] = "wrong"
            plan.write_text(json.dumps(job))
            with self.assertRaisesRegex(ValueError,"source_mismatch"):
                run(raw, plan, root/"wrong")
            self.assertFalse((root/"wrong").exists())
