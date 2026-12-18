import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import trimesh

from tests.test_collinear import _tetra
from tests.test_contact_repair import shell
from tripo_prod import contact_repair
from tripo_prod.contact_scan import intersections


def folded():
    model = shell()
    model.vertices[1, 2] = 0
    model.vertices[4] = [-.34, .34, 0.]
    return model


def attachment(doublet=True, reverse=True):
    box = trimesh.creation.box()
    a, b = box.faces[0, :2]
    start, end = box.vertices[[a, b]]
    up = .08*box.face_normals[0]
    c = .6*start+.4*end+up
    if doublet:
        extra = [[a, b, 8], [8, b, a] if reverse else [8, a, b]]
        points = [c]
    else:
        extra = [[a, b, 8], [b, a, 9], [a, 8, 9], [8, b, 9]]
        points = [c, .4*start+.6*end+up]
    return trimesh.Trimesh(np.vstack([box.vertices, points]), np.vstack([box.faces, extra]), process=False)


class FoldRebuildTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)

    def solve(self, mesh, key, **kw):
        path = self.root/(key+".stl")
        mesh.export(path)
        params = dict(size_mm=float(mesh.extents.max()), contact_budget_mm=1.)
        params.update(kw)
        dest = self.root/key
        result = contact_repair.run(path, dest, **params)
        self.assertFalse(result["ready_for_production"])
        if not result["passed"]:
            self.assertEqual(list(dest.iterdir()), [dest/"audit.json"])
        return result

    def test_three_face_rebuild_is_bounded(self):
        model = folded()
        self.assertFalse(self.solve(model, "off")["passed"])
        self.assertEqual(self.solve(model, "budget", improve_folds=True,
                                    contact_budget_mm=.1)["reason"], "contact_budget")
        locked = [[[-.4, .3, .2], [-.3, .4, .3]]]
        self.assertEqual(self.solve(model, "lock", improve_folds=True,
                                    protected_boxes_mm=locked)["reason"], "protected_contact")
        result = self.solve(model, "ok", improve_folds=True, contact_budget_mm=1.2)
        self.assertTrue(result["passed"], result)
        edits = result["contacts"]["edits"]
        self.assertEqual(len(edits), 1)
        e = edits[0]
        self.assertEqual(e["model"], "three_face_fold")
        self.assertEqual(len(e["affected_faces"]), 3)
        self.assertGreater(e["min_angle_deg"], 5)
        product = trimesh.load_mesh(self.root/"ok/product.stl")
        self.assertEqual(intersections(product.vertices, product.faces), [])
        self.assertTrue(product.is_volume)

    def test_unexplained_or_steep_contact_is_not_reconstructed(self):
        m = folded()
        v, f = np.array(m.vertices), np.array(m.faces)
        pairs = intersections(v, f)
        self.assertEqual(len(pairs), 5)
        for contacts in (pairs+[(0, 5)], [(0, 2)]):
            with self.assertRaisesRegex(ValueError, "unresolved_fold_contacts"):
                contact_repair._three_face_folds(v, f, np.arange(len(f)), set(range(5)), contacts)
        v[4, 2] = .6
        with self.assertRaisesRegex(ValueError, "unresolved_fold_contacts"):
            contact_repair._three_face_folds(v, f, np.arange(len(f)), set(range(5)), pairs)

    def test_cleanup_is_explicit_and_audits_removed_faces(self):
        for pair, field in [(True, "removed_doublet_faces"), (False, "removed_flat_tetra_faces")]:
            m = attachment(pair)
            self.assertEqual(self.solve(m, "off"+field)["reason"], "input_not_closed")
            result = self.solve(m, field, repair_topology=True)
            self.assertTrue(result["passed"], result)
            self.assertEqual(result["topology_repair"][field], list(range(12, len(m.faces))))
            self.assertAlmostEqual(result["topology_repair"]["max_removed_distance_mm"], .08, places=5)
            self.assertEqual(result["topology"]["faces"], 12)
        r = self.solve(_tetra(), "collinear", repair_topology=True)
        self.assertTrue(r["passed"], r)
        self.assertEqual(len(r["topology_repair"]["retriangulated"]), 1)

    def test_overlap_budget_and_protection(self):
        wrong = self.solve(attachment(reverse=False), "same", repair_topology=True)
        self.assertEqual(wrong["reason"], "ambiguous_attachment")
        m = attachment()
        self.assertEqual(self.solve(m, "over", contact_budget_mm=.01,
                                    repair_topology=True)["reason"], "attachment_exceeds_budget")
        p = m.vertices[-1]-m.bounds.mean(0)
        locked = [[(p-.01).tolist(), (p+.01).tolist()]]
        self.assertEqual(self.solve(m, "keep", repair_topology=True,
                                    protected_boxes_mm=locked)["reason"], "protected_attachment")
        with self.assertRaisesRegex(ValueError, "invalid_topology_repair"):
            self.solve(m, "invalid", repair_topology=1)
