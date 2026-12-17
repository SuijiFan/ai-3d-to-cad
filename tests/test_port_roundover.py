import tempfile
import unittest
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh

from tripo_prod.port_roundover import round_flat_port


PORT = ([0., 0., -1.], [0., 0., -1.], 16.)


def measured_ring(outer=1., inner=1.5):
    """Meridian with two known quarter-circles revolved to a reference mesh."""
    theta = np.linspace(0, np.pi/2, 24)
    bottom = np.column_stack([8+outer*(1-np.sin(theta)), outer*(1-np.cos(theta))])
    top = np.column_stack([8+inner*(1-np.cos(theta)), 6-inner*(1-np.sin(theta))])
    profile = np.vstack([bottom, top, [18, 6], [18, 0], bottom[0]])
    return trimesh.creation.revolve(profile[::-1], sections=48)


class PortRoundoverTests(unittest.TestCase):
    def setUp(self):
        self.model = cq.Workplane("XY").circle(18).circle(8).extrude(6).val()
        self.raw = measured_ring()

    def test_independent_measured_radii_and_exchange(self):
        part, report = round_flat_port(self.model, self.raw, PORT, 2.)
        self.assertTrue(report["applied"], report)
        self.assertAlmostEqual(report["outer"]["radius_mm"], 1., places=4)
        self.assertAlmostEqual(report["inner"]["radius_mm"], 1.5, places=4)
        self.assertAlmostEqual(report["land_mm"], 3.5, places=4)
        self.assertEqual(len(self.model.Faces()), 4)
        with tempfile.TemporaryDirectory() as d:
            path = str(Path(d)/"ring.step")
            cq.exporters.export(part, path)
            readback = cq.importers.importStep(path).val()
        self.assertTrue(readback.isValid())
        self.assertEqual(len(readback.Solids()), 1)
        self.assertEqual(sum(f.geomType() == "TORUS" for f in readback.Faces()), 2)
        bores = [f for f in readback.Faces() if f.geomType() == "CYLINDER"]
        self.assertAlmostEqual(min(f.BoundingBox().xlen for f in bores), 16., places=4)
        self.assertAlmostEqual(readback.BoundingBox().zmin, 0., places=4)

    def test_land_constraint_limits_both_sides(self):
        _, report = round_flat_port(self.model, measured_ring(2.4, 2.4), PORT, 2.)
        self.assertTrue(report["applied"], report)
        self.assertGreaterEqual(report["land_mm"], 2.)
        self.assertLess(report["land_mm"], 2.05)
        for side in ("outer", "inner"):
            self.assertLess(report[side]["radius_mm"], report[side]["free_radius_mm"])

    def test_invalid_or_unsupported_profiles_preserve_input(self):
        for port, land, raw in [
            (PORT, 6., self.raw),
            ((PORT[0], [0., 1., 0.], 16.), 2., self.raw),
            ((PORT[0], PORT[1], 15.), 2., self.raw),
            (PORT, 2., trimesh.creation.annulus(8, 18, height=6, sections=96).apply_translation([0, 0, 3])),
        ]:
            part, report = round_flat_port(self.model, raw, port, land)
            self.assertIs(part, self.model)
            self.assertFalse(report["applied"])
            self.assertTrue(report["reason"])


if __name__ == "__main__":
    unittest.main()
