import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import numpy as np
import trimesh

from benchmarks.corner_challenge import _shell, fixture
from tripo_prod import corner_scan, corner_tool


class CornerScanTests(unittest.TestCase):
    def test_flat_attachment_is_opt_in_and_bounded(self):
        shell = _shell()[0]
        a, b = shell.vertices[:2]
        c = a+.3*(b-a)+[0, .08, 0]
        d = a+.7*(b-a)+[0, .06, 0]
        i = len(shell.vertices)
        extra = [[0, 1, i], [1, 0, i+1], [0, i, i+1], [i, 1, i+1]]
        mesh = trimesh.Trimesh(np.vstack([shell.vertices, c, d]), np.vstack([shell.faces, extra]),
                               process=False)
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            source, plan = fixture(root/"input")
            mesh.export(source)
            spec = json.loads(plan.read_bytes())
            spec.update(source_sha256=corner_scan.digest(source), size_mm=mesh.extents.max())
            plan.write_text(json.dumps(spec))
            self.assertEqual(corner_tool.run(source, plan, root/"blocked")["reason"], "input_not_closed")
            spec["remove_flat_tetrahedra"] = True
            plan.write_text(json.dumps(spec))
            report = corner_tool.run(source, plan, root/"fixed")
            self.assertTrue(report["passed"], report)
            self.assertEqual(report["removed_flat_tetra_faces"], list(range(len(shell.faces), len(mesh.faces))))
            self.assertAlmostEqual(report["max_removed_distance_mm"], .08, places=5)
            self.assertEqual(report["topology"]["faces"], len(shell.faces))

        locked = np.zeros(len(mesh.vertices), bool)
        with self.assertRaisesRegex(ValueError, "attachment_exceeds_budget"):
            corner_tool._remove_flat_tetras(mesh, .05, locked)
        locked[-1] = True
        with self.assertRaisesRegex(ValueError, "protected_attachment"):
            corner_tool._remove_flat_tetras(mesh, .15, locked)
        locked[-1] = False
        mesh.vertices[-1, 2] += .001
        with self.assertRaisesRegex(ValueError, "nonflat_attachment"):
            corner_tool._remove_flat_tetras(mesh, .15, locked)
        mesh.update_faces(np.arange(len(mesh.faces)-1))
        with self.assertRaisesRegex(ValueError, "input_not_closed"):
            corner_tool._remove_flat_tetras(mesh, .15, locked)

    def test_two_sides_of_rib_compatible_with_review_and_keepout(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            src, reference = fixture(root/"input")
            spec = json.loads(reference.read_bytes())
            limits = {k: spec[k] for k in ("size_mm", "max_move_mm", "min_wall_mm",
                                            "protected_boxes_mm")}
            scan = corner_scan.run(src, root/"scan", **limits)
            self.assertFalse(scan["exported"])
            self.assertEqual(len(scan["candidates"]), 2)
            self.assertFalse(list((root/"scan").rglob("*.stl")))
            plan = root/"scan"/"plan_01.json"
            data = json.loads(plan.read_bytes())
            for key in (*limits, "source_sha256"):
                self.assertEqual(spec[key], data[key])

            out = root/"joint"
            report = corner_scan.run(src, out, repair=2, **limits)
            self.assertTrue(report["exported"], report)
            self.assertEqual((out/"plan_01.json").read_bytes(), plan.read_bytes())
            audit = json.loads((out/"result"/"audit.json").read_bytes())
            self.assertFalse(audit["ready_for_production"])
            self.assertGreater(audit["box_vertices_checked"], 0)
            self.assertEqual(len(audit["corners"]), 2)
            self.assertNotIn("allow_opposite_edits", audit["plan"])
            src.write_bytes(src.read_bytes()+b"changed")
            with self.assertRaisesRegex(ValueError, "plan_source_mismatch"):
                corner_tool.run(src, plan, root/"mismatch")

    def test_no_implicit_fallback_after_refusal(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            src, _ = fixture(root/"input")
            limits = dict(size_mm=80, max_move_mm=.15)
            for n, reason in [(3, "insufficient_candidates"), (1, "wall_below_minimum")]:
                folder = root/str(n)
                report = corner_scan.run(src, folder, repair=n, min_wall_mm=2.2, **limits)
                self.assertFalse(report["exported"])
                self.assertEqual(report["reason"], reason)
                self.assertFalse(list(folder.rglob("*.stl")))
            box = root/"box.stl"
            trimesh.creation.box(extents=(30, 60, 80)).export(box)
            result = corner_scan.run(box, root/"empty", repair=1, **limits)
            self.assertEqual(result["reason"], "no_supported_corner")
            self.assertEqual(list((root/"empty").iterdir()), [root/"empty"/"review.json"])

    def test_protected_wall_excluded_before_ranking_eligible_candidates(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            src, _ = fixture(root/"input")
            sample = corner_tool._sample_field

            def protect_wall(mesh, corner, budget):
                fields = sample(mesh, corner, budget)
                if corner.center[0] < 0:
                    s, _ = corner.grid()
                    fields[-1][s > corner.arc+5] = True
                return fields

            with patch.object(corner_tool, "_sample_field", side_effect=protect_wall):
                report = corner_scan.run(src, root/"screen", size_mm=80, max_move_mm=.15)
            self.assertEqual(len(report["candidates"]), 1)
            rejected, = report["excluded"]
            self.assertEqual(rejected["geometry_rank"], 1)
            self.assertEqual(rejected["reason"], "insufficient_review_surface:after")
            accepted = json.loads((root/"screen"/"plan_01.json").read_bytes())
            self.assertGreater(accepted["center_mm"][0], 0)

    def test_limits_checked_before_scan(self):
        for budget, minimum, count in [(0., 0., 1), (.1, float("nan"), 1), (.1, 0., -1)]:
            with self.assertRaisesRegex(ValueError, "invalid_scan_limits"):
                corner_scan.run(None, None, size_mm=80, max_move_mm=budget,
                                min_wall_mm=minimum, repair=count)
