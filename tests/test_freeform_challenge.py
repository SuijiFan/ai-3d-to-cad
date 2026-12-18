import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import trimesh

from benchmarks.freeform_challenge import GROOVE, ROTATION, _shell, evaluate, fixture, run


class FreeformChallengeTests(unittest.TestCase):
    def test_no_change_fails_despite_intact_shell(self):
        with TemporaryDirectory() as temp:
            root = Path(temp)
            source, _ = fixture(root/"fixture")
            raw = trimesh.load_mesh(source, process=False)
            raw.apply_translation(-raw.bounds.mean(axis=0))
            raw.export(root/"unchanged.stl")
            result = evaluate(source, root/"unchanged.stl")
            self.assertTrue(result["single_closed_shell"])
            self.assertEqual(result["max_move_mm"], 0.)
            self.assertFalse(result["passed"])

    def test_four_quadrants_and_fixed_features(self):
        with TemporaryDirectory() as temp:
            root = Path(temp)/"saddle"
            report = run(root)
            self.assertTrue(report["passed"], report)
            self.assertEqual(set(report["regions"]), {"sw", "se", "nw", "ne"})
            for window in report["regions"].values():
                self.assertGreater(window["samples"], 4000)
                self.assertGreaterEqual(window["rms_drop"], .30)
            for group in ("inner", "boundary", "groove", "mount"):
                self.assertGreater(report["protected"][group]["faces"], 100)
                self.assertEqual(report["protected"][group]["changed"], 0)

            # Lift one channel floor vertex beyond the four scoring windows.
            # All four RMS scores and the topology stay unchanged.
            source = root/"source.stl"
            mesh, _, x, y = _shell()
            vertex = np.argmin((x-GROOVE)**2+(y-16.)**2)
            product = trimesh.load_mesh(root/"result"/"product.stl", process=False)
            product.vertices[mesh.faces.ravel() == vertex] += .025*ROTATION[:, 2]
            product.export(root/"damaged.stl")
            damaged = evaluate(source, root/"damaged.stl")
            self.assertTrue(damaged["single_closed_shell"])
            self.assertEqual(report["regions"], damaged["regions"])
            self.assertGreater(damaged["protected"]["groove"]["changed"], 0)
            self.assertFalse(damaged["passed"])
