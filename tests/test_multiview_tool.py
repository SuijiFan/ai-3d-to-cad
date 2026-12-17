import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import numpy as np
import trimesh

from tripo_prod.feature_fit import _fair
from tripo_prod.multiview_tool import run
from tripo_prod.patch_tool import digest, load_surface


def plate(width):
    solid = trimesh.creation.box([width, 40, 6])
    for _ in range(6):
        solid = solid.subdivide()
    x, y, z = solid.vertices.T
    z += .035*np.sin(1.5*x)*np.cos(y)
    return solid


class MultiViewTests(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.out = self.root/"result"
        self.panels = [dict(center_mm=[0, 0, 3*sign], normal=[0, 0, sign],
                            u_axis=[1, 0, 0], width_mm=32, height_mm=32) for sign in (1, -1)]

    def build(self, solid, **extra):
        source, plan = self.root/"plate.stl", self.root/"plan.json"
        solid.export(source)
        spec = dict(source_sha256=digest(source), size_mm=float(solid.extents.max()),
                    max_move_mm=.15, panels=self.panels, **extra)
        plan.write_text(json.dumps(spec))
        return run(source, plan, self.out)

    def test_opposite_oblique_views(self):
        solid = plate(40)
        rotation = trimesh.transformations.rotation_matrix(.57, [3, 2, 1])
        solid.apply_transform(rotation)
        for panel in self.panels:
            for key in ("center_mm", "normal", "u_axis"):
                panel[key] = (rotation[:3, :3] @ panel[key]).tolist()
        result = self.build(solid)
        self.assertTrue(result["passed"], result)
        self.assertFalse(result["ready_for_production"])
        for panel in result["panels"]:
            self.assertGreater(panel["motion"]["moved_vertices"], 500)
            self.assertTrue((self.out/panel["field"]).is_file())

    def test_overscan_and_explicit_mounting_area(self):
        # A second rippled plate is visible on both sides of the first.
        solid = plate(40) + plate(62).apply_translation([0, 0, -25])
        self.panels = [dict(self.panels[0], center_mm=[0, 0, 15.5], width_mm=54)]
        report = self.build(solid, protected_boxes_mm=[[[-3, -4, 15], [4, 5, 16]]])
        self.assertTrue(report["passed"], report)
        self.assertGreater(report["box_vertices_checked"], 0)
        self.assertGreater(report["panels"][0]["clipped_rays"], 0)
        original, _ = load_surface(self.root/"plate.stl", 62)
        before = original.triangles.astype("f")
        after = trimesh.load_mesh(self.out/"product.stl", process=False).triangles
        changed = np.any(before != after, axis=(1, 2))
        x, y, z = before.transpose(2, 0, 1)
        pinned = (z < 15) | ((x >= -3) & (x <= 4) & (y >= -4) & (y <= 5))
        self.assertTrue(changed.any())
        self.assertFalse(changed[pinned.any(axis=1)].any())

    def test_overlap_refuses_both(self):
        self.panels[1] = dict(self.panels[0], center_mm=[2, 0, 3])
        self.assertEqual(self.build(plate(40))["reason"], "overlapping_views")
        self.assertEqual(list(self.out.iterdir()), [self.out/"audit.json"])

    def test_wrong_depth_does_not_select_the_back(self):
        self.panels[0]["center_mm"] = [0, 0, -8]
        self.assertEqual(self.build(plate(40))["reason"], "insufficient_visible_surface")

    def test_protected_box_must_cover_geometry(self):
        result = self.build(plate(40), protected_boxes_mm=[[[0, 0, 50], [1, 1, 51]]])
        self.assertEqual(result["reason"], "unmatched_protected_box")

    def test_failed_last_view_withholds_product_and_fields(self):
        with patch("tripo_prod.multiview_tool._review", side_effect=[({}, {}), ValueError("failed")]):
            self.assertEqual(self.build(plate(40))["reason"], "failed")
        self.assertEqual(list(self.out.iterdir()), [self.out/"audit.json"])

    def test_no_false_ridge_along_deep_slot(self):
        raw = np.zeros((121, 91))
        raw[57:64, 19:70] = -5.5
        target, locked = _fair(raw, np.array([.35, .35]), .25, missing=np.zeros_like(raw, bool))
        self.assertTrue(locked[raw < 0].all())
        self.assertLess(np.abs(target-raw).max(), .001)
