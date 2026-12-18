import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import trimesh

from tests.test_puncture_cluster import panel
from tripo_prod import contact_repair, freeform_scan
from tripo_prod.contact_scan import intersections
from tripo_prod.patch_tool import digest
from tripo_prod.section_guide import load_sections


class SectionTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.source = self.root/"damaged.stl"
        mesh = panel()
        mesh.vertices[:-4, 2] = .22
        mesh.vertices[[31, 40, 49], 2] = -.01
        mesh.export(self.source)
        self.row = dict(id="A", center_mm=[0, 0, .115], normal=[0, 0, 1], u_axis=[.96, .28, 0],
                        section_mm=[[-.1, 0], [0, -.04], [.1, 0]], registration_mm=.002)
        self.plan = dict(source_sha256=digest(self.source), size_mm=12., sections=[self.row])
        self.options = dict(size_mm=12., contact_budget_mm=.6, puncture_gap_mm=.02,
                            cluster_wall_mm=.10, reconstruct_punctures=True)

    def solve(self, name, **overrides):
        options = dict(self.options, section_plan=self.plan)
        options.update(overrides)
        out = self.root/name
        result = contact_repair.run(self.source, out, **options)
        self.assertFalse(result["ready_for_production"])
        if not result["passed"]:
            self.assertEqual(list(out.iterdir()), [out/"audit.json"])
        return result

    def test_same_damaged_mesh_accepts_distinct_registered_sections(self):
        depths = []
        for name, height in (("groove", -.04), ("plane", 0.), ("rib", .04)):
            self.row["section_mm"][1][1] = height
            plan = self.root/(name+".json")
            plan.write_text(json.dumps(self.plan), encoding="utf8")
            r = self.solve(name, section_plan=plan)
            self.assertTrue(r["passed"], r)
            edits = r["contacts"]["edits"]
            center = min(edits, key=lambda e: np.linalg.norm(e["after_mm"][:2]))
            depths.append(center["after_mm"][2])
            fit = center["reconstruction"]
            self.assertEqual(fit["model"], "cluster_section")
            self.assertEqual(fit["section_id"], "A")
            if height:
                self.assertGreater(fit["stl_section"]["max_error_mm"], .02)
        np.testing.assert_allclose(depths, [.075, .115, .155], atol=1e-6)

    def test_rebuild_preserves_shoulders_between_samples(self):
        r = self.solve("strip", section_length_mm=.6)
        self.assertTrue(r["passed"], r)
        detail = r["rebuilt_section"]
        self.assertLess(detail["stl_section"]["max_error_mm"], 1e-6)
        self.assertGreater(detail["min_wall_ray_mm"], .17)
        old = trimesh.load_mesh(self.source, process=False)
        new = trimesh.load_mesh(self.root/"strip/product.stl")
        self.assertTrue(new.is_volume)
        self.assertEqual(intersections(new.vertices, new.faces), [])
        untouched = np.delete(old.triangles, detail["removed_faces"], axis=0)-old.bounds.mean(0)
        np.testing.assert_allclose(new.triangles[:len(untouched)], untouched, atol=1e-6)
        local = new.triangles[-detail["strip_faces"]:]
        xs = local @ self.row["u_axis"]
        np.testing.assert_allclose(local[:, :, 2], .115+np.interp(xs, [-.1, 0, .1], [0, -.04, 0]), atol=1e-6)

    def test_registration_and_plan_binding(self):
        for key, value in [("size_mm", 11), ("source_sha256", "0"*64), ("sections", []),
                           ("sections", [self.row, self.row]), ("unexpected", 1)]:
            with self.assertRaises(ValueError):
                load_sections(dict(self.plan, **{key: value}), digest(self.source), 12.)
        for key, value in [("u_axis", [0, 0, 1]), ("normal", [0, 0, .2]), ("registration_mm", True),
                           ("center_mm", [0, 0, np.nan]), ("section_mm", [[0, 0], [0, 1]])]:
            with self.assertRaises(ValueError):
                load_sections(dict(self.plan, sections=[dict(self.row, **{key: value})]), digest(self.source), 12.)
        with self.assertRaisesRegex(ValueError, "section_requires_cluster_wall"):
            self.solve("missing_wall", cluster_wall_mm=None)
        with self.assertRaisesRegex(ValueError, "invalid_section_length"):
            self.solve("missing_plan", section_plan=None, section_length_mm=.6)
        with self.assertRaisesRegex(ValueError, "section_source_mismatch"):
            freeform_scan.run(self.source, self.root/"scan", **self.options, max_move_mm=.6,
                              section_plan=dict(self.plan, size_mm=1))

    def test_no_fallback_on_conflict_or_unused_section(self):
        for name, changes, reason in [
            ("vertical", dict(center_mm=[0, 0, .18]), "section_conflict"),
            ("visible", dict(u_axis=[1, 0, 0]), "section_conflict"),
            ("far", dict(center_mm=[4, 4, .115]), "missing_section"),
            ("slope", dict(registration_mm=.01), "uncertain_section_registration"),
        ]:
            plan = dict(self.plan, sections=[dict(self.row, **changes)])
            self.assertEqual(self.solve(name, section_plan=plan)["reason"], reason)
        self.plan["sections"].append(dict(self.row, id="B"))
        self.assertEqual(self.solve("duplicate")["reason"], "ambiguous_section")
        self.plan["sections"][1]["center_mm"] = [4, 4, .115]
        self.assertEqual(self.solve("unused")["reason"], "unused_section")

    def test_failed_rebuild_removes_intermediate_stl(self):
        self.row["center_mm"] = [-.168, .576, .115]
        self.assertEqual(self.solve("long", section_length_mm=12.)["reason"], "section_outside_fan")
        self.row["center_mm"] = [0, 0, .115]
        protected = [[[-.01, -.01, -.13], [.01, .01, .13]]]
        self.assertEqual(self.solve("locked", section_length_mm=.6,
                                    protected_boxes_mm=protected)["reason"], "protected_contact")
        self.assertEqual(self.solve("budget", section_length_mm=.6, contact_budget_mm=.2)["reason"],
                         "contact_budget")
