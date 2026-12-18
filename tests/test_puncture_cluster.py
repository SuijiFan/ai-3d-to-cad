import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import trimesh
from scipy.spatial import Delaunay

from tripo_prod import contact_repair, freeform_scan
from tripo_prod.contact_scan import intersections


def panel():
    # Densely sampled outer skin above a much coarser, flat opposing wall.
    xy = np.array([(x, y) for x in range(-4, 5) for y in range(-4, 5)]
                  + [(-6, -6), (6, -6), (6, 6), (-6, 6)], dtype=float)
    x, y = xy.T
    z = .25+.004*x*x-.002*y*y+.003*x*y
    points = np.vstack([np.column_stack([xy, z]), np.column_stack([xy[-4:], np.zeros(4)])])
    faces = Delaunay(xy).simplices.tolist()
    n = len(xy)
    for i in range(4):
        a, b = n-4+i, n-4+(i+1) % 4
        faces.extend([[b, a, a+4], [b, a+4, b+4]])
    faces.extend([[n, n+2, n+1], [n, n+3, n+2]])
    return trimesh.Trimesh(points, faces, process=False)


class ClusterTests(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)

    def solve(self, mesh, name, **options):
        source = self.root/(name+".stl")
        mesh.export(source)
        params = dict(size_mm=float(mesh.extents.max()), contact_budget_mm=.6,
                      puncture_gap_mm=.02, reconstruct_punctures=True, cluster_wall_mm=.10)
        params.update(options)
        result = contact_repair.run(source, self.root/name, **params)
        self.assertFalse(result["ready_for_production"])
        if not result["passed"]:
            self.assertEqual(list((self.root/name).iterdir()), [self.root/name/"audit.json"])
        return result

    def test_joint_surface_and_submerged_triangle(self):
        for tips in ([40, 49], [40, 41, 49, 50]):
            name = str(len(tips))
            mesh = panel()
            truth = mesh.copy()
            mesh.vertices[tips, 2] = np.linspace(-.008, -.014, len(tips))
            rot = trimesh.transformations.rotation_matrix(.78, [1., 3., -1.])
            for obj in (mesh, truth):
                obj.apply_transform(rot)
            result = self.solve(mesh, name)
            self.assertTrue(result["passed"], result)
            edits = result["contacts"]["edits"]
            self.assertEqual(len(edits), len(tips))
            self.assertEqual(result["contacts"]["after_pairs"], [])
            for edit in edits:
                self.assertGreaterEqual(edit["min_gap_mm"], .10)
                self.assertGreater(edit["wall_ray_mm"], .23)
                self.assertEqual(edit["reconstruction"]["model"], "cluster_quadratic")
            path = self.root/name/"product.stl"
            product = trimesh.load_mesh(path, process=False)
            np.testing.assert_allclose(product.triangles, truth.triangles-mesh.bounds.mean(0), atol=2e-6)
            readback = trimesh.load_mesh(path)
            self.assertEqual(intersections(readback.vertices, readback.faces), [])

    def test_continue_profile_across_rotated_missing_region(self):
        for kind in ("fold", "rib", "crossing", "step", "asymmetric"):
            mesh = panel()
            x, y = mesh.vertices[:-4, :2].T
            d, s = .6*x+.8*y-.17, .8*x-.6*y+.13
            profile = {
                "fold": .072*abs(d+.045*s*s),
                "rib": -.075*np.minimum(abs(d), 1.32),
                "crossing": .075*np.minimum(abs(d), abs(s)),
                "step": .062*np.clip(d, -.72, .72),
                "asymmetric": .10*np.minimum(abs(d), 1.6)+.072*np.clip(d, -1.6, 1.6),
            }[kind]
            mesh.vertices[:-4, 2] = .23+.001*x*y+profile
            truth = mesh.triangles.copy()
            mesh.vertices[[31, 40, 49], 2] = -.009
            result = self.solve(mesh, kind)
            self.assertTrue(result["passed"], result)
            edits = result["contacts"]["edits"]
            self.assertEqual(len(edits), 3)
            for edit in edits:
                fit = edit["reconstruction"]
                self.assertLess(fit["rim_test_max_mm"], .005)
                self.assertTrue(set(fit["cluster_vertices"]).isdisjoint(fit["support_vertices"]))
            product = trimesh.load_mesh(self.root/kind/"product.stl", process=False)
            np.testing.assert_allclose(product.triangles, truth-mesh.bounds.mean(0), atol=.002)

    def test_rotated_crossing_at_cluster_limit(self):
        for count in (7, 8, 9):
            mesh = panel()
            x, y = mesh.vertices[:-4, :2].T
            d, s = .6*x+.8*y-.17, .8*x-.6*y+.13
            mesh.vertices[:-4, 2] = .23+.001*x*y+.075*np.minimum(abs(d), abs(s))
            truth = mesh.copy()
            tips = [31, 32, 39, 40, 41, 48, 49, 50, 30][:count]
            mesh.vertices[tips, 2] = -.009
            rotation = trimesh.transformations.rotation_matrix(.78, [1., 3., -1.])
            for obj in (mesh, truth):
                obj.apply_transform(rotation)
            result = self.solve(mesh, str(count))
            if count == 9:
                self.assertEqual(result["reason"], "unsupported_contact_cluster")
                continue
            self.assertTrue(result["passed"], result)
            edits = result["contacts"]["edits"]
            self.assertEqual(len(edits), count)
            self.assertEqual(edits[0]["reconstruction"]["model"], "cluster_crossing")
            self.assertEqual(result["contacts"]["after_pairs"], [])
            product = trimesh.load_mesh(self.root/str(count)/"product.stl", process=False)
            np.testing.assert_allclose(product.triangles, truth.triangles-mesh.bounds.mean(0), atol=2e-6)

    def test_sparse_groove_is_not_filled_by_a_smooth_fit(self):
        mesh = panel()
        x, y = mesh.vertices[:-4, :2].T
        mesh.vertices[:-4, 2] = .22-.065*np.maximum(0., 1-abs(.32*x+.95*y+.08)/.29)
        mesh.vertices[[31, 40, 49], 2] = -.009
        result = self.solve(mesh, "sparse")
        self.assertFalse(result["passed"], result)
        self.assertIn("cluster", result["reason"])

    def test_flat_inner_rings_do_not_hide_sparse_outer_evidence(self):
        mesh = panel()
        mesh.vertices[:-4, 2] = .22
        mesh.vertices[[36, 44], 2] = .175  # Four edges from the hidden centre.
        mesh.vertices[[31, 40, 49], 2] = -.009
        result = self.solve(mesh, "distant")
        self.assertEqual(result["reason"], "undersampled_cluster_profile")

    def test_no_relaxation_or_partial_output(self):
        mesh = panel()
        mesh.vertices[[40, 49], 2] = -.01
        self.assertFalse(self.solve(mesh, "legacy", cluster_wall_mm=None)["passed"])
        for reason, kw in [
            ("contact_budget", dict(contact_budget_mm=.262)),
            ("protected_contact", dict(protected_boxes_mm=[[[.96, -.02, -.04], [1.04, .02, .04]]])),
            ("cluster_wall", dict(cluster_wall_mm=.253)),
        ]:
            result = self.solve(mesh, reason, **kw)
            self.assertEqual(result["reason"], reason, result)

    def test_wall_hub_is_not_the_damaged_vertex(self):
        mesh = panel()
        n = len(mesh.vertices)-4
        bottom = [[n+(i+1) % 4, n+i, n+4] for i in range(4)]
        mesh = trimesh.Trimesh(np.vstack([mesh.vertices, [.5, .5, 0.]]),
                               np.vstack([mesh.faces[:-2], bottom]), process=False)
        mesh.vertices[[40, 41, 49, 50], 2] = -.01
        pairs = intersections(mesh.vertices, mesh.faces)
        common = set.intersection(*(set(mesh.faces[list(p)].flat) for p in pairs))
        self.assertEqual(common, {n+4})
        result = self.solve(mesh, "hub")
        self.assertTrue(result["passed"], result)
        self.assertEqual(len(result["contacts"]["edits"]), 4)

    def test_interior_vertex_is_invisible_to_contact_pairs(self):
        mesh = panel()
        truth = mesh.triangles.copy()
        tips = [40, *mesh.vertex_neighbors[40]]
        mesh.vertices[tips, 2] = -.01
        pairs = intersections(mesh.vertices, mesh.faces)
        self.assertNotIn(40, mesh.faces[np.unique(pairs)])
        result = self.solve(mesh, "interior")
        self.assertTrue(result["passed"], result)
        self.assertEqual(len(result["contacts"]["edits"]), len(tips))
        product = trimesh.load_mesh(self.root/"interior"/"product.stl", process=False)
        np.testing.assert_allclose(product.triangles, truth-mesh.bounds.mean(0), atol=1e-6)

    def test_limits_are_explicit(self):
        for val in (0., -.1, np.nan, np.inf):
            with self.assertRaisesRegex(ValueError, "invalid_cluster_wall"):
                self.solve(panel(), "invalid", cluster_wall_mm=val)
        with self.assertRaisesRegex(ValueError, "invalid_cluster_wall"):
            freeform_scan.run(None, None, size_mm=20., max_move_mm=.6, contact_budget_mm=.6,
                              puncture_gap_mm=.02, cluster_wall_mm=.1)
