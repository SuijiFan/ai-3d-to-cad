import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import numpy as np
import trimesh

from benchmarks.corner_challenge import _shell, fixture
from tripo_prod.corner_tool import _Corner, _review, _section, run
from tripo_prod.patch_tool import digest


class CornerToolTests(unittest.TestCase):
    def test_axial_groove_survives_reference_subtraction_and_export(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            source, plan = fixture(root/"input")
            mesh, _, _, s, _ = _shell()
            groove = np.flatnonzero(s == -8.)
            mesh.vertices[groove, 2] -= .2
            mesh.export(source)
            spec = json.loads(plan.read_bytes())
            spec.update(source_sha256=digest(source))
            plan.write_text(json.dumps(spec))
            result = run(source, plan, root/"result")
            self.assertTrue(result["passed"], result)
            original = trimesh.load_mesh(source, process=False)
            product = trimesh.load_mesh(root/"result"/"product.stl", process=False)
            expected = (original.triangles-original.bounds.mean(axis=0)).astype("f")
            faces = np.isin(mesh.faces, groove).any(axis=1)
            self.assertGreater(faces.sum(), 300)
            np.testing.assert_array_equal(product.triangles[faces], expected[faces])

    def test_angled_guide_roundtrip_on_flats_and_arc(self):
        for angle in (72.39, 90., 135.):
            c = _Corner(dict(center_mm=[1, -2, 3], axis=[2, 1, 0], normal=[0, 0, 1],
                             angle_deg=angle, radius_mm=4.25, before_mm=12,
                             after_mm=15, length_mm=37), 80)
            s = np.array([-11, -1e-7, 0, .7, c.arc-1e-7, c.arc, c.arc+8])
            chart = np.column_stack([s-c.mid, np.linspace(-14, 13, len(s)), .15*np.cos(s)])
            np.testing.assert_allclose(c.unwrap(c.wrap(chart)), chart, atol=1e-10)
            np.testing.assert_allclose(c.frame.T @ c.frame, np.eye(3), atol=1e-12)
            self.assertLess(np.diff(c.grid()[0]).max(), .09)

    def test_slot_on_most_stations_does_not_bias_plain_ends(self):
        s = np.linspace(-1., 1., 81)
        clean = .22*np.sin(s)
        field = np.repeat(clean[:, None], 110, axis=1)
        field[32:40, 16:95] -= 4.
        ref, steep = _section(field, np.zeros_like(field, bool), np.array([.3, .3]))
        self.assertTrue(steep[32, 20])
        np.testing.assert_allclose(ref[:, 0], clean)

    def test_insufficient_wall_withholds_entire_output(self):
        with TemporaryDirectory() as temp:
            root = Path(temp)
            source, plan = fixture(root/"input")
            spec = json.loads(plan.read_bytes())
            spec["min_wall_mm"] = 2.1
            plan.write_text(json.dumps(spec))
            result = run(source, plan, root/"result")
            self.assertFalse(result["passed"])
            self.assertEqual(result["reason"], "wall_below_minimum")
            self.assertEqual(list((root/"result").iterdir()), [root/"result"/"audit.json"])

    def test_opposite_edit_only_accepts_explicit_pair(self):
        with TemporaryDirectory() as temp:
            root = Path(temp)
            source, plan = fixture(root/"input")
            spec = json.loads(plan.read_bytes())
            spec["allow_opposite_edits"] = True
            plan.write_text(json.dumps(spec))
            self.assertEqual(run(source, plan, root/"single")["reason"], "invalid_opposite_pair")
            spec.update(corners=[{}, {}], allow_opposite_edits="false")
            plan.write_text(json.dumps(spec))
            self.assertEqual(run(source, plan, root/"string")["reason"], "invalid_opposite_pair")

    def test_joint_export_checks_every_corner_before_delivery(self):
        with TemporaryDirectory() as temp:
            root = Path(temp)
            source, plan = fixture(root/"input")
            shell = trimesh.load_mesh(source)
            pair = root/"pair.stl"
            (shell + shell.copy().apply_translation([100, 0, 0])).export(pair)
            raw = json.loads(plan.read_bytes())
            guide = {k: raw[k] for k in ("axis", "normal", "radius_mm", "length_mm",
                                         "before_mm", "after_mm", "angle_deg")}
            corners = [dict(guide, center_mm=(np.array(raw["center_mm"])+[x, 0, 0]).tolist())
                       for x in (-50, 50)]
            spec = dict(source_sha256=digest(pair), size_mm=180, max_move_mm=.15, corners=corners)
            plan.write_text(json.dumps(spec))
            result = run(pair, plan, root/"ok")
            self.assertTrue(result["passed"], result)
            self.assertEqual(len(result["corners"]), 2)
            for view in result["corners"]:
                self.assertTrue((root/"ok"/view["field"]).is_file())
                self.assertGreater(view["motion"]["moved_vertices"], 0)

            with patch("tripo_prod.corner_tool._review", side_effect=[({}, {}), ValueError("last")]):
                self.assertEqual(run(pair, plan, root/"failed")["reason"], "last")
            self.assertEqual(list((root/"failed").iterdir()), [root/"failed"/"audit.json"])
            corners[1] = corners[0]
            plan.write_text(json.dumps(spec))
            self.assertEqual(run(pair, plan, root/"overlap")["reason"], "overlapping_corners")
            self.assertEqual(list((root/"overlap").iterdir()), [root/"overlap"/"audit.json"])

    def test_hidden_return_is_checked_independently_of_ripple(self):
        # The exterior samples are identical. A missing or moved exit must
        # stop the review before measuring any improvement on the exterior.
        c = _Corner(dict(center_mm=[0, 0, 0], axis=[1, 0, 0], normal=[0, 0, 1],
                         angle_deg=90, radius_mm=10, before_mm=10,
                         after_mm=10, length_mm=32), 50)
        d = np.zeros(tuple(map(len, c.grid(True))))
        ids = np.zeros_like(d, dtype=int)
        locked = np.zeros(tuple(map(len, c.grid())), bool)
        for value, reason in [(np.nan, "missing_inner_surface"), (-1.98, "changed_inner_surface")]:
            back = d-2
            back[4, 5] = value
            with self.assertRaisesRegex(ValueError, reason):
                _review(c, (d, ids, d-2, ids), (d, ids, back, ids), np.array([1]), locked, .2, 1.9)

    def test_opposite_edit_requires_both_owners_and_interval_budget(self):
        c = _Corner(dict(center_mm=[0, 0, 0], axis=[1, 0, 0], normal=[0, 0, 1],
                         angle_deg=90, radius_mm=10, before_mm=10,
                         after_mm=10, length_mm=32), 50)
        s, z = c.grid(True)
        d = .02*np.sin(s[:, None]*1.9 + z[None, :])
        ids = np.zeros_like(d, dtype=int)
        back = np.full_like(d, -2.)
        locked = np.zeros(tuple(map(len, c.grid())), bool)
        owners = np.array([1, 2, 2, 0])
        before = (d, ids, back, ids+1)
        # The exit changed triangles within the same second patch.
        after = (d*.15, ids, back+.02, ids+2)
        review, _ = _review(c, before, after, owners, locked, .2, 1.9, paired=True)
        self.assertEqual(review["paired_exit_changes"], d.size)
        self.assertAlmostEqual(review["max_exit_change_mm"], .02)
        with self.assertRaisesRegex(ValueError, "changed_inner_surface"):
            _review(c, before, after, owners, locked, .2, 1.9)
        for state in (before, after):
            for i in (1, 3):
                old = state[i][4, 5]
                state[i][4, 5] = 3
                with self.assertRaisesRegex(ValueError, "changed_inner_surface"):
                    _review(c, before, after, owners, locked, .2, 1.9, paired=True)
                state[i][4, 5] = old
        for a, b in [(0, .3), (-.14, .12)]:
            with self.assertRaisesRegex(ValueError, "opposite_wall_budget"):
                _review(c, before, (d*.15+a, ids, back+b, ids+2), owners, locked, .2, 0, paired=True)
        with self.assertRaisesRegex(ValueError, "wall_below_minimum"):
            _review(c, before, after, owners, locked, .2, 1.99, paired=True)
