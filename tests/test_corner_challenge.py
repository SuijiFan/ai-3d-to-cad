import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import trimesh

from benchmarks.corner_challenge import evaluate, fixture, run
from tripo_prod.multiview_tool import run as separate_panels


class CornerChallengeTests(unittest.TestCase):
    def test_separate_panels_reject_overlap(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            source, plan = fixture(root/"bend")
            spec = json.loads(plan.read_bytes())
            center = np.asarray(spec["center_mm"])
            # Each projection reaches the other wall, sharing the full bend.
            panels = [dict(center_mm=(center+offset).tolist(), normal=normal, u_axis=[1, 0, 0],
                           width_mm=72, height_mm=32)
                      for offset, normal in [([0, 5, 11], [0, 0, 1]), ([0, -11, -5], [0, -1, 0])]]
            legacy = {key: spec[key] for key in
                      ("source_sha256", "size_mm", "max_move_mm", "protected_boxes_mm")}
            path = root/"separate.json"
            path.write_text(json.dumps(dict(legacy, panels=panels)), encoding="utf8")
            result = separate_panels(source, path, root/"result")
            self.assertFalse(result["passed"])
            self.assertEqual(result["reason"], "overlapping_views")
            self.assertEqual(list((root/"result").iterdir()), [root/"result"/"audit.json"])

    def test_both_tangencies_and_hidden_wall(self):
        with TemporaryDirectory() as tmp:
            out = Path(tmp)/"bend"
            report = run(out)
            self.assertTrue(report["passed"], report)
            self.assertEqual(set(report["regions"]),
                             {"roof", "first_tangent", "arc", "second_tangent", "front"})
            for region in report["regions"].values():
                self.assertGreater(region["samples"], 500)
                self.assertLessEqual(region["after_rms_mm"], .55*region["before_rms_mm"])
            for name in ("inner", "perimeter", "rib", "mount"):
                self.assertGreater(report["protected"][name]["faces"], 0)
                self.assertEqual(report["protected"][name]["changed"], 0)

            # Moving a small inside patch preserves topology and the five
            # external scores. Independent verification must still reject it.
            source = out/"source.stl"
            center = trimesh.load_mesh(source, process=False).bounds.mean(axis=0)
            mesh = trimesh.load_mesh(out/"result"/"product.stl")
            x, y, z = (mesh.vertices+center).T
            inside = (abs(x) < 2) & (abs(y+6) < 1) & (abs(z-6.7) < 1)
            self.assertTrue(inside.any())
            mesh.vertices[inside, 2] += .02
            mesh.export(out/"damaged.stl")
            damaged = evaluate(source, out/"damaged.stl")
            self.assertFalse(damaged["passed"])
            self.assertTrue(damaged["single_closed_shell"])
            self.assertEqual(damaged["regions"], report["regions"])
            self.assertGreater(damaged["protected"]["inner"]["changed"], 0)
