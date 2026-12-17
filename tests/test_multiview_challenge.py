import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import trimesh

from benchmarks.multiview_challenge import evaluate, run


class MultiviewChallengeTests(unittest.TestCase):
    def test_two_views_and_hidden_geometry(self):
        with TemporaryDirectory() as temp:
            out = Path(temp)/"challenge"
            report = run(out)
            self.assertTrue(report["passed"], report)
            self.assertEqual(set(report["views"]), {"roof", "front"})
            for view in report["views"].values():
                self.assertGreater(view["samples"], 1000)
                self.assertLessEqual(view["after_rms_mm"], .5*view["before_rms_mm"])
            for name in ("port", "recess", "interior", "corner", "roof", "front"):
                self.assertGreater(report["protected"][name]["faces"], 0)
                self.assertEqual(report["protected"][name]["changed"], 0)

            # Damage only the recessed floor. Both exterior RMS scores survive,
            # but the mesh must fail even with the original passing audit on disk.
            source = out/"source.stl"
            center = trimesh.load_mesh(source, process=False).bounds.mean(axis=0)
            product = trimesh.load_mesh(out/"result"/"product.stl")
            x, y, z = (product.vertices+center).T
            floor = np.isclose(y, -23.3) & (abs(x+17) < 10) & (abs(z-1) < 8)
            self.assertTrue(floor.any())
            product.vertices[floor, 1] += .02
            product.export(out/"damaged.stl")
            damaged = evaluate(source, out/"damaged.stl")
            self.assertFalse(damaged["passed"])
            self.assertTrue(damaged["single_closed_body_with_one_tunnel"])
            self.assertGreater(damaged["protected"]["recess"]["changed"], 0)
            self.assertEqual(damaged["views"], report["views"])
