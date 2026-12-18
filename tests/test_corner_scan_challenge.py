import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import trimesh

from benchmarks.corner_scan_challenge import ANGLE, RADIUS, ROTATION, _shell, evaluate, run
from tripo_prod.corner_scan import scan_corners


class CornerScanChallengeTests(unittest.TestCase):
    def test_first_candidate_on_rotated_shell(self):
        with TemporaryDirectory() as tmp:
            out = Path(tmp)/"bend"
            report = run(out)
            self.assertTrue(report["passed"], report)
            self.assertEqual(report["changed_protected_faces"], 0)
            self.assertGreater(report["protected_faces"], 10000)
            plan = json.loads((out/"plan.json").read_bytes())
            self.assertAlmostEqual(plan["angle_deg"], ANGLE, delta=3.)
            self.assertAlmostEqual(plan["radius_mm"], RADIUS, delta=.6)
            self.assertGreater(abs(ROTATION[:, 2] @ plan["axis"]), np.cos(np.deg2rad(2.)))

            # A single untouched tangent must fail even if all nearby rows improve.
            raw = trimesh.load_mesh(out/"source.stl", process=False)
            product = trimesh.load_mesh(out/"result"/"product.stl", process=False)
            mesh, _, outer, s, _ = _shell()
            untouched = np.isin(mesh.faces.ravel(), outer[s == 0])
            product.vertices[untouched] = raw.vertices[untouched]-raw.bounds.mean(axis=0)
            product.export(out/"missed.stl")
            missed = evaluate(out/"source.stl", out/"missed.stl")
            self.assertTrue(missed["single_closed_shell"])
            self.assertEqual(missed["regions"]["first_tangent"]["rms_drop"], 0.)
            self.assertFalse(missed["passed"])

    def test_sharp_box_bevel_and_round_bar_have_no_blended_pair(self):
        box = trimesh.creation.box(extents=(46, 50, 76)).subdivide_to_size(max_edge=2.)
        # A 1.3 mm flat chamfer has the same bisector setback as a 2.219 mm fillet.
        section = np.array([[-26, -26], [26, -26], [26, 24.7], [24.7, 26], [-26, 26]])
        ends = np.vstack([np.c_[section, np.full(5, h)] for h in (-41, 41)])
        bevel = trimesh.convex.convex_hull(ends).subdivide_to_size(max_edge=2.)
        z = np.linspace(-39, 39, 80)
        profile = np.c_[np.r_[0, np.full(len(z), 11), 0], np.r_[z[0], z, z[-1]]]
        bar = trimesh.creation.revolve(profile, sections=96)
        for mesh in (box, bar, bevel):
            mesh.vertices = mesh.vertices @ ROTATION.T
            self.assertTrue(mesh.is_volume)
            self.assertEqual(scan_corners(mesh), [])
