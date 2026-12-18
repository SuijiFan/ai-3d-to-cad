import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import numpy as np
import trimesh

from tripo_prod import contact_repair
from tripo_prod.contact_scan import intersections
from tripo_prod.freeform_tool import _contact_change
from tripo_prod.patch_tool import digest


def shell():
    v = np.array([[-1, -1, 0], [1, -1, .3], [1, 1, 0], [-1, 1, 0],
                  [-.035, .035, -.003], [-1, -1, -.5], [1, -1, -.5], [1, 1, -.5], [-1, 1, -.5]])
    faces = [[0, 1, 4], [1, 2, 4], [2, 0, 4], [0, 2, 3], [7, 6, 5], [8, 7, 5]]
    for i in range(4):
        j = (i+1) % 4
        faces.extend([[j, i, i+5], [j, i+5, j+5]])
    return trimesh.Trimesh(v, faces, process=False)


class ContactRepairTests(unittest.TestCase):
    def test_under_budget_keeps_every_other_vertex_and_topology(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            mesh = shell()
            self.assertTrue(mesh.is_volume)
            self.assertEqual(intersections(mesh.vertices, mesh.faces), [(0, 3), (1, 3)])
            source = root/"fold.stl"
            mesh.export(source)
            report = contact_repair.run(source, root/"out", size_mm=2., contact_budget_mm=.08)
            self.assertTrue(report["passed"], report)
            self.assertFalse(report["ready_for_production"])
            step = report["contacts"]
            self.assertEqual(len(step["edits"]), 1)
            self.assertEqual(step["before_pairs"], [(0, 3), (1, 3)])
            product = root/"out"/"product.stl"
            self.assertEqual(report["sha256"]["product.stl"], digest(product))
            output = trimesh.load_mesh(product)
            self.assertEqual(intersections(output.vertices, output.faces), [])
            self.assertTrue(output.is_volume)
            original = mesh.vertices-mesh.bounds.mean(axis=0)
            other = trimesh.load_mesh(product, process=False).triangles
            fixed = mesh.faces != 4
            np.testing.assert_allclose(original[mesh.faces[fixed]], other[fixed], atol=2e-7)
            self.assertLess(np.linalg.norm(other[~fixed]-original[4], axis=1).max(), .08)

    def test_strict_budget_and_protected_refusals(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            source = root/"fold.stl"
            shell().export(source)
            for budget, boxes, error in [
                (0., [], "self_intersection"),
                (.001, [], "contact_budget"),
                (.08, [[[-.1, -.1, .07], [.1, .1, .15]]], "protected_contact"),
            ]:
                dest = root/error
                audit = contact_repair.run(source, dest, size_mm=2., contact_budget_mm=budget,
                                           protected_boxes_mm=boxes)
                self.assertFalse(audit["passed"])
                self.assertIn(error, audit["reason"])
                self.assertEqual(list(dest.iterdir()), [dest/"audit.json"])
                self.assertFalse(json.loads((dest/"audit.json").read_bytes())["ready_for_production"])

    def test_reject_new_export_contact_and_keep_source(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            source = root/"clean.stl"
            trimesh.creation.box().export(source)
            before = digest(source)
            with patch.object(contact_repair, "intersections", side_effect=[[], [(0, 2)]]):
                audit = contact_repair.run(source, root/"out", size_mm=1, contact_budget_mm=.08)
            self.assertEqual(audit["reason"], "export_self_intersection:1")
            self.assertFalse((root/"out"/"product.stl").exists())
            self.assertEqual(digest(source), before)

    def test_contact_ray_budget_does_not_allow_unbounded_back_motion(self):
        face = np.zeros((3, 3))
        source = face, face-2, None
        near = face, face-1.99, None
        check = _contact_change(source, near, .02, 1.)
        self.assertEqual(check["first_changed"], 0)
        self.assertEqual(check["second_changed"], 9)
        with self.assertRaisesRegex(ValueError, "contact_ray_budget"):
            _contact_change(source, near, .005, 1.)
        with self.assertRaisesRegex(ValueError, "contact_ray_wall"):
            _contact_change(source, near, .02, 2.)
        with self.assertRaisesRegex(ValueError, "contact_ray_coverage"):
            _contact_change(source, (face, face+np.nan, None), .02, 1.)

    def test_two_intersecting_solid_shells_are_not_treated_as_slivers(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            block = trimesh.creation.box()
            other = block.copy().apply_translation([.99, .2, .3])
            source = root/"cross.stl"
            trimesh.util.concatenate([block, other]).export(source)
            result = contact_repair.run(source, root/"out", size_mm=1.99, contact_budget_mm=.1)
            self.assertFalse(result["passed"])
            self.assertIn("contact", result["reason"])
            self.assertEqual(result["sha256"], {})
