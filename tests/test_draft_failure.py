import unittest
from unittest.mock import patch

import numpy as np
import trimesh

from tripo_prod.draft_mold import (
    analyze_draft_and_undercuts,
    evaluate_pull_direction_and_tonnage,
    reconstruct_drafted_solid,
)


class DraftFailureTests(unittest.TestCase):
    def setUp(self):
        self.plate = trimesh.creation.box(extents=[100, 100, 1])
        self.pair = trimesh.util.concatenate([self.plate, self.plate.copy().apply_translation([0, 0, 3])])

    def test_default_backend_detects_obstruction_in_both_directions(self):
        self.assertTrue(analyze_draft_and_undercuts(self.plate).moldable_straight_pull)
        audit = analyze_draft_and_undercuts(self.pair)
        self.assertFalse(audit.moldable_straight_pull)
        self.assertAlmostEqual(audit.undercut_pct, 100 * 20000 / self.pair.area)

    def test_missing_backend_does_not_clear_obstructed_faces(self):
        with patch.object(self.pair.ray, "intersects_any", side_effect=ModuleNotFoundError("rtree")):
            with self.assertRaisesRegex(RuntimeError, "cavity") as error:
                analyze_draft_and_undercuts(self.pair)
        self.assertIsInstance(error.exception.__cause__, ModuleNotFoundError)

    def test_failure_after_first_cast_cannot_pass(self):
        clear = np.zeros(2, dtype=bool)
        with patch.object(self.plate.ray, "intersects_any", side_effect=[clear, ValueError("cast failed")]):
            with self.assertRaisesRegex(RuntimeError, "core"):
                analyze_draft_and_undercuts(self.plate)

    def test_incomplete_result_cannot_broadcast_to_multiple_faces(self):
        with patch.object(self.plate.ray, "intersects_any", return_value=np.array([False])):
            with self.assertRaisesRegex(RuntimeError, "cavity"):
                analyze_draft_and_undercuts(self.plate)

    def test_failed_projection_does_not_invent_clamp_tonnage(self):
        clear = np.zeros(2, dtype=bool)
        with patch.object(self.plate.ray, "intersects_any", side_effect=[clear, clear, ValueError("cast failed")]):
            with self.assertRaisesRegex(RuntimeError, "projected area"):
                evaluate_pull_direction_and_tonnage(self.plate)

    def test_failed_side_cast_does_not_invent_slider_plan(self):
        mesh = self.pair.subdivide()
        cast = mesh.ray.intersects_any

        def vertical_only(ray_origins, ray_directions):
            if ray_directions[0, 2] == 0:
                raise RuntimeError("horizontal cast failed")
            return cast(ray_origins=ray_origins, ray_directions=ray_directions)

        with patch.object(mesh.ray, "intersects_any", side_effect=vertical_only):
            with self.assertRaisesRegex(RuntimeError, "slider clearance"):
                analyze_draft_and_undercuts(mesh)

    def test_failed_reconstruction_scans_are_reported(self):
        empty = ([], [], [])
        for check, prior in (("bridge", []), ("envelope", [empty])):
            with self.subTest(check=check), patch.object(
                self.plate.ray, "intersects_location", side_effect=[*prior, ValueError("scan failed")]
            ):
                with self.assertRaisesRegex(RuntimeError, check):
                    reconstruct_drafted_solid(self.plate)
