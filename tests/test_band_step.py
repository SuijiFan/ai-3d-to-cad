import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import cadquery as cq
import numpy as np
from scipy.interpolate import BSpline

from tripo_prod.band_step import export_band


def band():
    # Exact Bernstein extraction from a periodic cubic control polygon,
    # followed by knot insertion. Neither the axis nor the radii are canonical.
    a = np.arange(6)[:, None] * np.pi / 3
    h = np.array([-20., -15., -8., 10., 14., 20.])
    p = np.stack([np.cos(a)*(26+h*.1), np.sin(a)*(21+h*.2), np.broadcast_to(h, (6, 6))], -1)
    p = p @ np.array([[.6, 0., .8], [0., 1., 0.], [-.8, 0., .6]]) + [10, 60, 3]
    bezier = np.array([[1, 4, 1, 0], [0, 4, 2, 0], [0, 2, 4, 0], [0, 1, 4, 1]])/6
    panels = []
    for i in range(6):
        net = np.einsum('ij,jkl->ikl', bezier, np.roll(p, -i, axis=0)[:4])
        spline = BSpline(np.repeat([0., 1.], 4), net, 3).insert_knot(.33)
        panels.append(spline.c)
    return panels, spline.t, np.r_[np.zeros(4), .24, .75, np.ones(4)]


class BandTests(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.path = Path(temp.name)

    def test_closed_ring_on_tilted_axis(self):
        result = export_band(self.path, *band())
        json.dumps(result, allow_nan=False)
        self.assertEqual(result["faces"], 6)
        self.assertEqual(result["seams"], 6)
        self.assertLess(result["max_gap_mm"], 1e-6)
        self.assertLess(result["max_normal_deg"], 1e-5)
        self.assertLess(result["max_d1_mm"], 1e-5)
        self.assertLess(result["max_d2_mm"], 1e-4)
        model = cq.importers.importStep(str(self.path/"band.step")).val()
        self.assertEqual(len(model.Shells()), 1)
        self.assertEqual(len(model.Solids()), 0)
        self.assertEqual(len(model.Edges()), 18)

    def test_reject_open_kink_or_curvature_jump_on_last_seam(self):
        for row, reason in [(0, "shell"), (1, "C2"), (2, "C2")]:
            p, ku, kv = band()
            p[0][row, 3, 0] += .05
            with self.subTest(row=row), self.assertRaisesRegex(ValueError, reason):
                export_band(self.path, p, ku, kv)
            self.assertFalse(list(self.path.iterdir()))

    def test_reject_unsewn_faces_and_wrong_geometry_on_readback(self):
        spec = band()
        export_band(self.path, *spec)
        model = cq.importers.importStep(str(self.path/"band.step")).val()
        for forged in (cq.Compound.makeCompound(model.Faces()), model.translate((0., .1, 0.))):
            out = self.path/"bad"
            with patch("tripo_prod.band_step.cq.importers.importStep", return_value=cq.Workplane(obj=forged)):
                with self.assertRaises(ValueError):
                    export_band(out, *spec)
            self.assertFalse((out/"band.step").exists())


if __name__ == "__main__":
    unittest.main()
