import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import numpy as np
import trimesh

from benchmarks.slice_rebuild import checked_files
from tripo_prod.feature_proof import _check, _make, run
from tripo_prod.patch_tool import digest


class FeatureProofTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.source = self.root/"product.stl"

    def setup_product(self, inner):
        profile = [[inner,-12], [20,-12], [21,-5], [17,0], [20,5], [19,12], [inner,12], [inner,-12]]
        trimesh.creation.revolve(profile, sections=48).export(self.source)
        plan = dict(normal=[0,1,0], center_mm=[0,0,0], u_axis=[1,0,0], bands_mm=[[-8,8]])
        audit = dict(plan=plan, passed=True, sha256={"product.stl":digest(self.source)},
                     rotation_to_output=[[1,0,0],[0,0,-1],[0,1,0]])
        (self.root/"audit.json").write_text(json.dumps(audit))

    def test_preserve_inner_wall(self):
        self.setup_product(10)
        audit = run(self.root)
        self.assertIsNone(audit["added_bore_radius_mm"])
        self.assertEqual(audit["preserved_complete_facets"], 192)
        self.assertEqual(checked_files(self.root/"proof"), [self.root/"proof/parts/sample.stl"])

    def test_solid_receives_bore(self):
        self.setup_product(0)
        audit = run(self.root)
        self.assertTrue(0 < audit["added_bore_radius_mm"] <= 14.)
        self.assertEqual(audit["euler"], 0)
        self.assertFalse(audit["ready_for_production"])

    def test_tampered_or_changed_mesh_refused(self):
        self.setup_product(0)
        mesh = trimesh.load_mesh(self.source)
        sample, _, areas = _make(mesh, -8, 8)
        i = np.argmax((mesh.vertices[:,2] == 0)*mesh.vertices[:,0])
        mesh.vertices[i,0] += .05
        with self.assertRaisesRegex(ValueError, "facets"):
            _check(mesh, sample, -8, 8, areas)
        with patch("tripo_prod.feature_proof._check", side_effect=ValueError("bad cap")):
            with self.assertRaisesRegex(ValueError, "bad cap"):
                run(self.root)
        self.source.write_bytes(b"replaced")
        with self.assertRaisesRegex(ValueError, "unverified_product"):
            run(self.root)
        self.assertFalse((self.root/"proof").exists())
