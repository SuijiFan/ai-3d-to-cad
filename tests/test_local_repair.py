import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import trimesh

from tests.test_contact_repair import shell
from tests.test_mirror_repair import pair
from tripo_prod import contact_repair, freeform_scan
from tripo_prod.contact_scan import intersections


def asymmetric(conflict=None, fold=False):
    # Keep only the two panels locally symmetric. The third, larger part has
    # no counterpart, and its position also changes the centre of the file.
    mesh, ref = pair(conflict)
    extra = trimesh.creation.icosphere(subdivisions=3, radius=4)
    extra.apply_translation([-26., 13., 21.])
    parts = [extra]
    if fold:
        parts.append(shell().apply_translation([19., -17., -13.]))
    source = trimesh.util.concatenate([mesh, *parts])
    normal = trimesh.transformations.rotation_matrix(.91, [1., 2., -.6])[:3, 0]
    offset = 8+normal @ ([7., -2., 3.]-source.bounds.mean(axis=0))
    return source, ref, [*normal.tolist(), float(offset)]


class LocalRepairTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)

    def run_mesh(self, mesh, label, **options):
        source = self.root/(label+".stl")
        mesh.export(source)
        opts = dict(size_mm=float(mesh.extents.max()), contact_budget_mm=.6)
        if "local_mirror_plane" in options or options.get("mirror_punctures"):
            opts.update(puncture_gap_mm=.02, reconstruct_punctures=True, cluster_wall_mm=.1)
        opts.update(options)
        dest = self.root/label
        result = contact_repair.run(source, dest, **opts)
        self.assertFalse(result["ready_for_production"])
        if not result["passed"]:
            self.assertEqual(list(dest.iterdir()), [dest/"audit.json"])
        return result

    def test_local_plane_without_global_symmetry(self):
        mesh, ref, plane = asymmetric()
        result = self.run_mesh(mesh, "global", mirror_punctures=True)
        self.assertEqual(result["reason"], "no_mirror_plane")
        result = self.run_mesh(mesh, "local", local_mirror_plane=plane)
        self.assertTrue(result["passed"], result.get("reason"))
        edits = result["contacts"]["edits"]
        self.assertEqual(len(edits), 3)
        fit = edits[0]["reconstruction"]
        self.assertEqual(fit["model"], "cluster_local_mirror")
        self.assertNotIn("paired_fraction", fit)
        product = trimesh.load_mesh(self.root/"local/product.stl", process=False)
        np.testing.assert_allclose(product.triangles[:len(ref.faces)],
                                   ref.triangles-mesh.bounds.mean(0), atol=5e-6)

    def test_local_plane_rejects_bad_registration_and_conflicts(self):
        mesh, _, plane = asymmetric()
        for invalid in ([0, 0, 0, 1], [0, 1, 0], [0, 1, 0, np.nan], [0, True, 0, 1], "1000"):
            with self.assertRaisesRegex(ValueError, "invalid_local_mirror_plane"):
                self.run_mesh(mesh, "invalid", local_mirror_plane=invalid)
        for kw in (dict(mirror_punctures=True), dict(section_plan={}), dict(cluster_wall_mm=None)):
            with self.assertRaisesRegex(ValueError, "invalid_mirror_repair"):
                self.run_mesh(mesh, "incompatible", local_mirror_plane=plane, **kw)
        wrong = [*plane[:3], plane[3]+20]
        result = self.run_mesh(mesh, "wrong", local_mirror_plane=wrong)
        self.assertFalse(result["passed"])
        for kind in ("rim", "core", "collar"):
            mesh, _, p = asymmetric(kind)
            result = self.run_mesh(mesh, kind, local_mirror_plane=p)
            self.assertIn(result["reason"], ["mirror_collar_conflict", "mirror_facet_conflict"])
        result = self.run_mesh(trimesh.creation.box(), "empty", local_mirror_plane=plane)
        self.assertEqual(result["reason"], "unused_local_mirror_plane")
        with self.assertRaisesRegex(ValueError, "invalid_mirror_repair"):
            freeform_scan.run(self.root/"wrong.stl", self.root/"scan", size_mm=30,
                              max_move_mm=.6, local_mirror_plane=plane)

    def test_fold_quality_and_limits(self):
        mesh = shell()
        base = self.run_mesh(mesh, "base", contact_budget_mm=.08)["contacts"]["edits"][0]
        result = self.run_mesh(mesh, "quality", improve_folds=True, contact_budget_mm=.08)
        edit = result["contacts"]["edits"][0]
        self.assertNotIn("min_angle_deg", base)
        self.assertGreater(edit["min_angle_deg"], edit["baseline_min_angle_deg"])
        self.assertGreater(edit["min_quality"], edit["baseline_min_quality"])
        self.assertLessEqual(edit["move_mm"], .08)
        self.assertLessEqual(edit["neighbor_turn_deg"], base["neighbor_turn_deg"]+.5)
        self.assertEqual(self.run_mesh(mesh, "budget", improve_folds=True,
                                       contact_budget_mm=.001)["reason"], "contact_budget")
        locked = [[[-.1, -.1, .07], [.1, .1, .15]]]
        self.assertEqual(self.run_mesh(mesh, "locked", improve_folds=True,
                                       protected_boxes_mm=locked)["reason"], "protected_contact")
        for kw in (dict(improve_folds=1), dict(improve_folds=True, contact_budget_mm=0.)):
            with self.assertRaisesRegex(ValueError, "invalid_fold_repair"):
                self.run_mesh(mesh, "invalid", **kw)

    def test_change_diagonal_only_on_a_verified_flat_neighbour(self):
        mesh = shell()
        mesh.vertices[1, 2] = .01
        mesh.vertices[4, 2] = -.0001
        result = self.run_mesh(mesh, "flip", improve_folds=True, contact_budget_mm=.08)
        self.assertTrue(result["passed"], result.get("reason"))
        edit = result["contacts"]["edits"][0]
        flip = edit["flip"]
        self.assertEqual(flip["faces"], [2, 3])
        self.assertLessEqual(flip["height_error_mm"]+edit["move_mm"], .08)
        self.assertLessEqual(flip["height_error_mm"], .001)
        self.assertLessEqual(flip["neighbor_turn_deg"], .5)
        self.assertGreater(edit["min_angle_deg"], 40.)
        product = trimesh.load_mesh(self.root/"flip/product.stl")
        self.assertEqual(intersections(product.vertices, product.faces), [])
        self.assertTrue(product.is_volume)
        # An unmodified corner of the reverse neighbour is locked.
        p = mesh.vertices[3]-mesh.bounds.mean(0)
        result = self.run_mesh(mesh, "lock_neighbour", improve_folds=True, contact_budget_mm=.08,
                               protected_boxes_mm=[[(p-.001).tolist(), (p+.001).tolist()]])
        self.assertFalse(result["passed"])
        self.assertEqual(result["reason"], "protected_contact")

    def test_diagonal_requires_both_height_and_normal_agreement(self):
        # The same two triangles at different scales. One projection has a
        # small gap but steep sides, the other has low slopes but a large gap.
        for span, dz, expected in ((.02, .001, False), (1., .003, False), (1., .001, True)):
            v = np.array([[-span, 0., 0.], [span, 0., 0.], [0., span, dz], [0., -span, 0.]])
            mesh = trimesh.Trimesh(v, [[0, 1, 2], [1, 0, 3]], process=False)
            edit = dict(inverted_face=0, vertex=2, after_mm=v[2], affected_faces=[0],
                        normal=[0., 0., 1.], move_mm=.01, min_quality=.01, min_angle_deg=1.)
            contact_repair._flip_slivers(mesh, v, [edit], np.array([False, False, True, False]),
                                         np.zeros((2, 3)), np.zeros(4, bool), [], .1)
            self.assertEqual("flip" in edit, expected)

    def test_mixed_fold_and_local_mirror(self):
        mesh, _, plane = asymmetric(fold=True)
        result = self.run_mesh(mesh, "mixed", local_mirror_plane=plane, improve_folds=True)
        self.assertTrue(result["passed"], result.get("reason"))
        edits = result["contacts"]["edits"]
        self.assertEqual(sum("inverted_face" in row for row in edits), 1)
        self.assertEqual(sum("reconstruction" in row for row in edits), 3)
        out = trimesh.load_mesh(self.root/"mixed/product.stl")
        self.assertEqual(intersections(out.vertices, out.faces), [])
