import tempfile
import unittest
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh

from benchmarks.rebuild_revolve import run
from tripo_prod.port_refine import PortRule, cylindrical_land, inspect_port, passes_rule, validate_rules


PORT = (np.zeros(3), np.array([0., 0., 1.]), 8.)


class PortTests(unittest.TestCase):
    def test_cad_land_excludes_both_fillets_on_an_inclined_bore(self):
        ring = cq.Workplane("XY").circle(14).circle(4).extrude(6).edges("%CIRCLE").fillet(1).val()
        ring = ring.rotate((0, 0, 0), (1, 0, 0), 45)
        axis = np.array([0., -1., 1.]) / np.sqrt(2)
        self.assertAlmostEqual(cylindrical_land(ring, (np.zeros(3), axis, 8.)), 4., places=5)
        ring.tessellate(.025, .07)
        self.assertAlmostEqual(cylindrical_land(ring, (np.zeros(3), axis, 8.)), 4., places=5)
        with self.assertRaisesRegex(ValueError, "axis"):
            cylindrical_land(ring, PORT)

    def test_land_is_the_interval_shared_by_the_whole_ring(self):
        ring = trimesh.creation.annulus(4., 14., 6., sections=128)
        ring.vertices[:, 2] += ring.vertices[:, 0] / 4
        stats = inspect_port(ring, ring, PORT)
        self.assertAlmostEqual(stats["min_axial_wall_mm"], 6., places=4)
        self.assertAlmostEqual(stats["land_mm"], 6.-2*4.025/4, places=3)
        self.assertLess(stats["max_p95_mm"], 1e-6)
        self.assertFalse(passes_rule(stats, PortRule(0, 8., "keep", 4., .5)))
        self.assertTrue(passes_rule(stats, PortRule(0, 8., "keep", 3.9, .5)))

    def test_clean_whole_but_damaged_rim(self):
        # Local sampling must not vanish on a large face.
        source = trimesh.creation.annulus(4., 90., 6., sections=96)
        changed = trimesh.creation.annulus(5., 90., 6., sections=96)
        # Split the very long radial triangles for representative sampling.
        for _ in range(3):
            source, changed = source.subdivide(), changed.subdivide()
        report = inspect_port(changed, source, PORT)
        self.assertGreater(report["max_p95_mm"], .8)
        self.assertFalse(passes_rule(report, PortRule(0, 8., "keep", 1., .5)))

    def test_wrong_feature_cannot_be_substituted(self):
        rule = PortRule(0, 8., "contour", 1., .5)
        for rules in [(rule, rule), (PortRule(1, 8., "keep", 1., .5),),
                      (PortRule(0, 7.9, "keep", 1., .5),)]:
            with self.assertRaises(ValueError):
                validate_rules(rules, [PORT])
        for land in (0, -1, np.nan, True):
            with self.assertRaises(ValueError):
                PortRule(0, 8., "contour", land, .5)

    def test_plan_rejects_another_source_before_writing(self):
        with tempfile.TemporaryDirectory() as temp:
            source = Path(temp)/"different.glb"
            source.write_bytes(b"not the planned input")
            out = Path(temp)/"result"
            with self.assertRaisesRegex(ValueError, "source hash"):
                run(source, out, 155., Path("benchmarks/diffuser_ports.json"))
            self.assertFalse(out.exists())


if __name__ == "__main__":
    unittest.main()
