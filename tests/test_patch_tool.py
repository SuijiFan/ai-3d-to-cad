import json
import tempfile
import unittest
from pathlib import Path

import numpy as np
import trimesh

from tripo_prod.patch_tool import run


class PatchToolTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        mesh = trimesh.creation.icosphere(radius=50., subdivisions=5)
        x, y, z = mesh.vertices.T.copy()
        mesh.vertices[:, 2] -= (z > 0)*np.maximum(0., 1-(x*x+y*y)/36.)**3
        self.src = self.root/"shell.stl"
        mesh.export(self.src)
        self.plan = self.root/"plan.json"
        self.spec = run(self.src, self.root/"scan", size=100., radius=10.)

    def test_review_is_not_permission_to_repair(self):
        self.plan.write_text(json.dumps(self.spec))
        with self.assertRaisesRegex(ValueError, "Select"):
            run(self.src, self.root/"unreviewed", plan=self.plan)
        self.spec.update(source_sha256="wrong", patches=[{}])
        self.plan.write_text(json.dumps(self.spec))
        with self.assertRaisesRegex(ValueError, "same source"):
            run(self.src, self.root/"wrong", plan=self.plan)

    def test_budget_and_stl_readback(self):
        item = dict(center_mm=[0., 0., 49.], normal=[0., 0., 1.], radius_mm=10., max_move_mm=.1)
        self.spec.update(patches=[item])
        self.plan.write_text(json.dumps(self.spec))
        denied = run(self.src, self.root/"denied", plan=self.plan)
        self.assertEqual(denied["attempts"][0]["reason"], "movement_budget")
        self.assertFalse((self.root/"denied/parts").exists())
        item["max_move_mm"] = 1.1
        self.plan.write_text(json.dumps(self.spec))
        ok = run(self.src, self.root/"allowed", plan=self.plan)
        self.assertTrue(ok["passed"])
        self.assertEqual(ok["input"], ok["readback"])
        self.assertFalse(ok["ready_for_production"])
