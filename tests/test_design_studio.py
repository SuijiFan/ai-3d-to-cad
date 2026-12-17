"""Regression tests for repeatability, rejection and service access."""

import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np
import trimesh

from tripo_prod.design_plan import DesignPlan
from tripo_prod.design_studio import execute_plan, inspect_model, load_model, probe


def _box(name, lo, hi):
    return dict(name=name, min_mm=lo, max_mm=hi)


def _plan(sha):
    return dict(mesh_sha256=sha, title="Service sample", use_case="Remove the battery",
                process="fdm", printer="bambu_x1c", material="PLA", assumptions=["Envelope only"],
                protected=[dict(**_box("face", [-15, -5, 6], [15, 5, 10]), owner="front")],
                operations=[dict(op="pocket", part="body", min_mm=[-21, -16, -5], max_mm=[21, 16, 5],
                                 radius_mm=3, min_skin_mm=2),
                            dict(op="parting", part="body", positive="front", negative="rear", z_mm=0)],
                keepouts=[_box("battery", [-10, -6, -3], [10, 6, 2])],
                removals=[dict(part=k, direction=[0, 0, -1], distance_mm=25, step_mm=1)
                          for k in ("rear", "battery")])


class StudioTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = TemporaryDirectory()
        cls.root = Path(cls.temp.name)
        cls.src = cls.root / "test.stl"
        trimesh.creation.box([0.05, 0.04, 0.016]).export(cls.src)
        cls.input = cls.root / "input"
        cls.info = inspect_model(cls.src, cls.input, front=[0, 0, 1], right=[1, 0, 0], units="m")

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    def test_units_transform_and_probe(self):
        self.assertTrue(np.allclose(self.info["extents_mm"], [50, 40, 16]))
        self.assertTrue(np.allclose(np.array(self.info["source_to_mm"]) @ self.info["mm_to_source"], np.eye(4)))
        row = probe(self.input, [[4, 5]])[0]
        self.assertTrue(np.allclose([hit["z_mm"] for hit in row["hits"]], [8, -8]))
        with self.assertRaises(ValueError):
            inspect_model(self.src, self.root / "bad_axes", front=[1, 0, 0], right=[2, 0, 0])

    def test_service_and_fdm_exports(self):
        out = self.root / "passed"
        plan = _plan(self.info["mesh_sha256"])
        result = execute_plan(self.input, plan, out)
        self.assertTrue(result["passed"], result)
        self.assertFalse(result["ready_for_production"])
        self.assertEqual(result["service_paths"][0]["checked"], ["front"])
        self.assertEqual({p.stem for p in (out / "print").glob("*.stl")}, {"front", "rear"})
        self.assertTrue(all(p["standing_stable"] for p in result["print_orientations"].values()))
        with self.assertRaises(FileExistsError):
            execute_plan(self.input, plan, out)

    def test_rejected_candidates_release_no_geometry(self):
        for label in ("stale", "owner", "empty", "order", "wall", "keepout", "script"):
            plan = _plan(self.info["mesh_sha256"])
            if label == "stale":
                plan["mesh_sha256"] = "a" * 64
            elif label == "owner":
                plan["protected"][0]["owner"] = "rear"
            elif label == "empty":
                plan["protected"][0]["min_mm"][2] = 9
            elif label == "order":
                plan["removals"].reverse()
            elif label == "wall":
                plan["operations"][0]["max_mm"][2] = 7
            elif label == "keepout":
                plan["keepouts"].append(_box("socket", [20, -3, 4], [23, 3, 8]))
            else:
                plan["operations"][0]["script"] = "forbidden"
            out = self.root / label
            result = execute_plan(self.input, plan, out)
            self.assertFalse(result["passed"], label)
            self.assertIn("error", json.loads((out / "audit.json").read_text()))
            self.assertTrue({p.name for p in out.iterdir()} <= {"design_plan.json", "audit.json"})

    def test_schema_guards(self):
        for field, value in (("negative", "../bad"), ("z_mm", float("nan")), ("op", "shell")):
            plan = _plan(self.info["mesh_sha256"])
            plan["operations"][1][field] = value
            with self.assertRaises(ValueError):
                DesignPlan.model_validate(plan)
        plan = _plan(self.info["mesh_sha256"])
        plan["removals"][0]["step_mm"] = 12
        with self.assertRaises(ValueError):
            DesignPlan.model_validate(plan)

    def test_modified_mesh(self):
        out = self.root / "changed"
        out.mkdir()
        (out / "inspection.json").write_text(json.dumps(self.info))
        with np.load(self.input / "model.npz") as arrays:
            np.savez(out / "model.npz", vertices=arrays["vertices"] + 1, faces=arrays["faces"])
        with self.assertRaisesRegex(ValueError, "changed"):
            load_model(out)


if __name__ == "__main__":
    unittest.main()
