import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import trimesh

from benchmarks.freeform_challenge import ROTATION, evaluate, fixture
from tripo_prod import freeform_scan, freeform_tool
from tripo_prod.patch_tool import digest


class FreeformToolTests(unittest.TestCase):
    def test_automatic_saddle_with_known_keepout(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            src, plan = fixture(root/"input")
            reference = json.loads(plan.read_bytes())
            limits = {k: reference[k] for k in ("size_mm", "protected_boxes_mm", "max_move_mm", "min_wall_mm")}
            out = root/"auto"
            report = freeform_scan.run(src, out, repair=1, **limits)
            self.assertTrue(report["exported"], report)
            self.assertFalse(report["ready_for_production"])
            chosen = json.loads((out/"plan_01.json").read_bytes())
            self.assertEqual(chosen["source_sha256"], digest(src))
            self.assertGreater(chosen["normal"] @ ROTATION[:, 2], .99)
            result = evaluate(src, out/"result"/"product.stl")
            # The automatic window has its own perimeter, unlike the manual fixture.
            for key in ("groove", "mount", "inner"):
                self.assertEqual(result["protected"][key]["changed"], 0)
            for section in result["regions"].values():
                self.assertGreater(section["rms_drop"], .3)

    def test_plan_only_and_flat_box(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            box = root/"box.stl"
            trimesh.creation.box([40, 30, 20]).export(box)
            report = freeform_scan.run(box, root/"scan", size_mm=40, max_move_mm=.1)
            self.assertEqual(report["reason"], "no_supported_window")
            self.assertFalse(report["exported"])
            self.assertEqual(list((root/"scan").iterdir()), [root/"scan"/"review.json"])

    def test_contact_limit_cannot_exceed_the_combined_budget(self):
        for limit in (-1, .16, np.nan):
            with self.assertRaisesRegex(ValueError, "invalid_contact_budget"):
                freeform_scan.run(None, None, size_mm=40, max_move_mm=.15, contact_budget_mm=limit)

    def test_only_isolated_reversed_faces_can_be_reoriented(self):
        mesh = trimesh.creation.icosphere(subdivisions=1, radius=20)
        fixed = np.zeros(len(mesh.vertices), bool)
        original = mesh.faces.copy()
        mesh.faces[0] = original[0, ::-1]
        fixed[mesh.faces[0, 0]] = True
        with self.assertRaisesRegex(ValueError, "protected_winding"):
            freeform_tool._orient_isolated(mesh, fixed)
        fixed[:] = False
        self.assertEqual(freeform_tool._orient_isolated(mesh, fixed), [0])
        np.testing.assert_array_equal(mesh.faces, original)
        pair = mesh.face_adjacency[0]
        mesh.faces[pair] = original[pair, ::-1]
        with self.assertRaisesRegex(ValueError, "nonisolated_winding"):
            freeform_tool._orient_isolated(mesh, fixed)
        np.testing.assert_array_equal(mesh.faces[pair], original[pair, ::-1])

    def test_refusals_publish_no_geometry(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            src, plan = fixture(root/"input")
            spec = json.loads(plan.read_bytes())
            guide = {k: spec[k] for k in ("center_mm", "normal", "u_axis", "width_mm", "height_mm")}
            for reason, update in [("invalid_freeform_limits", {"max_move_mm": 0.}),
                                   ("overlapping_patches", {"patches": [guide, guide]}),
                                   ("wall_below_minimum", {"min_wall_mm": 2.7})]:
                plan.write_text(json.dumps(dict(spec, **update)))
                report = freeform_tool.run(src, plan, root/reason)
                self.assertEqual(report["reason"], reason)
                self.assertEqual(list((root/reason).iterdir()), [root/reason/"audit.json"])

    def test_centroid_behind_first_sheet_is_rejected(self):
        mesh = trimesh.creation.box([20, 20, 2])
        hidden = mesh.face_normals[:, 2] < -.9
        grid = (np.array([.3]), np.array([.8]))
        with self.assertRaisesRegex(ValueError, "occluded_triangle"):
            freeform_tool._rays(mesh.vertices, mesh.faces, grid, hidden)

    def test_fold_locks_its_neighbour_without_locking_a_distant_return(self):
        local = np.array([[0, 0, 0], [0, 1, 0], [.001, .5, .01], [1, 1, 0],
                          [0, 0, -2], [0, 1, -2], [1, 0, -2]])
        faces = np.array([[0, 1, 2], [2, 3, 1], [4, 5, 6]])
        locked = freeform_tool._folds(local, faces, np.zeros((121, 121)), np.array([12., 12.]))
        np.testing.assert_array_equal(locked, [True, True, False])
        # Positive but almost edge-on from the chosen view.
        faces[0] = faces[0, ::-1]
        locked = freeform_tool._folds(local, faces, np.zeros((121, 121)), np.array([12., 12.]))
        np.testing.assert_array_equal(locked, [True, True, False])

    def test_independent_back_and_shape_guards(self):
        raw = np.zeros((80, 80))
        ids = np.zeros_like(raw, int)
        original = raw, raw-2, ids
        for reason, shift, exit_shift in [("changed_inner_surface", 0, .001),
                                           ("missing_inner_surface", 0, np.nan),
                                           ("shape_drift", .03, 0),
                                           ("no_ripple_improvement", 0, 0)]:
            after = raw+shift, raw-2+exit_shift, ids
            with self.assertRaisesRegex(ValueError, reason):
                freeform_tool._review(original, after, np.array([True]), np.array([16., 16.]), .15, 1.)
