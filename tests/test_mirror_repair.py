import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import trimesh

from tests.test_puncture_cluster import panel
from tripo_prod import contact_repair, freeform_scan
from tripo_prod.contact_scan import intersections


def pair(conflict=None, facing=False):
    healthy = panel()
    healthy.vertices[:-4, 2] = .21
    healthy.vertices[40, 2] = .155
    tips = [31, 40, 49]
    damaged = healthy.copy()
    damaged.vertices[tips, 2] = -.009
    if conflict == "rim":
        healthy.vertices[41, 2] += .055
    if conflict in ("core", "collar"):
        # The intact side has an additional peak between the measured vertices.
        ids = healthy.faces
        candidates = np.isin(ids, tips).any(axis=1)
        if conflict == "collar":
            candidates = ~candidates & (ids == 41).any(axis=1)
        face = np.flatnonzero(candidates)[0]
        p = healthy.triangles[face].mean(axis=0)
        p[2] += .058
        a, b, c = ids[face]
        d = len(healthy.vertices)
        healthy = trimesh.Trimesh(np.vstack([healthy.vertices, p]), np.vstack([
            np.delete(ids, face, axis=0), [a, b, d], [b, c, d], [c, a, d]]), process=False)
    expected = healthy.copy()
    if facing:
        damaged.vertices[tips, 0] += .003
    axis = np.eye(3)[2 if facing else 0]
    healthy.apply_transform(trimesh.transformations.reflection_matrix(axis*8, axis))
    pose = trimesh.transformations.rotation_matrix(.91, [1., 2., -.6])
    pose[:3, 3] = [7., -2., 3.]
    for mesh in (damaged, expected, healthy):
        mesh.apply_transform(pose)
    return trimesh.util.concatenate([damaged, healthy]), trimesh.util.concatenate([expected, healthy])


class MirrorRepairTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)

    def solve(self, mesh, label, **kw):
        source = self.root/(label+".stl")
        mesh.export(source)
        args = dict(size_mm=float(mesh.extents.max()), contact_budget_mm=.6, puncture_gap_mm=.02,
                    reconstruct_punctures=True, cluster_wall_mm=.10, mirror_punctures=True)
        args.update(kw)
        out = self.root/label
        audit = contact_repair.run(source, out, **args)
        self.assertFalse(audit["ready_for_production"])
        if not audit["passed"]:
            self.assertEqual(list(out.iterdir()), [out/"audit.json"])
        return audit

    def test_rotated_and_facing_halves(self):
        for facing in (True, False):
            mesh, target = pair(facing=facing)
            name = str(facing)
            result = self.solve(mesh, name)
            self.assertTrue(result["passed"], result.get("reason"))
            edits = result["contacts"]["edits"]
            self.assertEqual(len(edits), 3)
            evidence = edits[0]["reconstruction"]
            self.assertEqual(evidence["model"], "cluster_mirror")
            self.assertLess(evidence["fan_max_error_mm"], .00001)
            self.assertLess(evidence["collar_facet_max_mm"], .00001)
            if facing:
                self.assertAlmostEqual(evidence["max_lateral_mm"], .003, places=5)
            other = trimesh.load_mesh(self.root/name/"product.stl")
            np.testing.assert_allclose(other.triangles, target.triangles-mesh.bounds.mean(0), atol=4e-6)
            self.assertEqual(intersections(other.vertices, other.faces), [])

    def test_no_smoothing_fallback_on_asymmetry(self):
        for kind in ("rim", "core", "collar"):
            result = self.solve(pair(kind)[0], kind)
            reason = "mirror_collar_conflict" if kind == "rim" else "mirror_facet_conflict"
            self.assertEqual(result["reason"], reason)

    def test_budget_and_keepout_remain_binding(self):
        mesh, _ = pair()
        r = self.solve(mesh, "budget", contact_budget_mm=.16)
        self.assertEqual(r["reason"], "contact_budget")
        p = mesh.vertices[40]-mesh.bounds.mean(axis=0)
        r = self.solve(mesh, "locked", protected_boxes_mm=[[(p-.04).tolist(), (p+.04).tolist()]])
        self.assertEqual(r["reason"], "protected_contact")
        self.assertEqual(self.solve(mesh, "thin", cluster_wall_mm=.18)["reason"], "cluster_wall")

    def test_explicit_symmetry_assumption(self):
        mesh, _ = pair()
        for kw in (dict(cluster_wall_mm=None), dict(section_plan={}), dict(mirror_punctures=1)):
            with self.assertRaisesRegex(ValueError, "invalid_mirror_repair"):
                self.solve(mesh, "invalid", **kw)
        with self.assertRaisesRegex(ValueError, "invalid_mirror_repair"):
            freeform_scan.run(self.root/"invalid.stl", self.root/"scan", size_mm=30,
                              max_move_mm=.6, mirror_punctures=True)
        auto = self.solve(mesh, "auto", mirror_punctures=False)
        self.assertNotIn("mirror_punctures", auto["plan"])
        self.assertEqual(auto["contacts"]["edits"][0]["reconstruction"]["model"], "cluster_quadratic")
