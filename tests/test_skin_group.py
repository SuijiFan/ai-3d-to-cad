import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import numpy as np
import trimesh

from tripo_prod.patch_tool import digest, load_surface
from tripo_prod.skin_group import run


class SkinGroupTests(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.source = self.root/"ridge.stl"
        solid = trimesh.creation.box([40, 40, 14])
        for _ in range(6):
            solid = solid.subdivide()
        top = solid.vertices[:, 2] == 7
        x, y = solid.vertices[top, :2].T
        solid.vertices[top, 2] += .05*np.sin(1.5*x)*np.cos(y) + .8*(abs(x) < 2)
        solid.export(self.source)
        self.spec = dict(source_sha256=digest(self.source), size_mm=40, normal=[0, 0, 1],
                         u_axis=[1, 0, 0], max_move_mm=.15,
                         panels=[dict(center_mm=[cx, 0, 6.6], width_mm=14, height_mm=24)
                                 for cx in (-10, 10)])
        self.out = self.root/"result"

    def build(self):
        plan = self.root/"job.json"
        plan.write_text(json.dumps(self.spec))
        return run(self.source, plan, self.out)

    def test_one_product_and_preserved_ridge(self):
        report = self.build()
        self.assertTrue(report["passed"], report)
        self.assertFalse(report["ready_for_production"])
        self.assertEqual(len(report["panels"]), 2)
        for panel in report["panels"]:
            self.assertLess(panel["review"]["ripple_after_mm"], panel["review"]["ripple_before_mm"])
            self.assertTrue((self.out/panel["file"]).exists())
            self.assertLess(panel["panel"]["max_error_mm"], 1e-6)
        # Every face spanning the edge of a panel stays unchanged, as do the
        # central rib, rear sheet and margins, despite the two simultaneous fits.
        original, _ = load_surface(self.source, 40)
        before = original.triangles.astype("f")
        after = trimesh.load_mesh(self.out/"product.stl", process=False).triangles
        x, y, z = before.transpose(2, 0, 1)
        changed = np.any(before != after, axis=(1, 2))
        inside = [((abs(x-cx) < 7) & (abs(y) < 12) & (z > 0)).all(axis=1) for cx in (-10, 10)]
        self.assertFalse((changed & ~(inside[0] | inside[1])).any())
        self.assertTrue(all((changed & region).any() for region in inside))
        self.assertGreaterEqual(report["protected_triangles_checked"], int((~(inside[0] | inside[1])).sum()))
        self.assertLessEqual(report["protected_triangles_checked"], int((~changed).sum()))

    def test_overlap_in_projection_at_different_depths(self):
        self.spec["panels"][1]["center_mm"] = [3, 0, -7]
        self.assertEqual(self.build()["reason"], "overlapping_panels")
        self.assertEqual([p.name for p in self.out.iterdir()], ["audit.json"])

    def test_failed_second_step_withholds_every_file(self):
        with patch("tripo_prod.skin_group._verify_panel", side_effect=[{}, ValueError("corrupt")]):
            result = self.build()
        self.assertFalse(result["passed"])
        self.assertIn("panel_02", result["reason"])
        self.assertEqual([p.name for p in self.out.iterdir()], ["audit.json"])

    def test_reject_wrong_source_before_loading(self):
        self.spec["source_sha256"] = "wrong"
        with self.assertRaisesRegex(ValueError, "source_mismatch"):
            self.build()
        self.assertFalse(self.out.exists())
