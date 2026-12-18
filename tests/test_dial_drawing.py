import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import ezdxf

from benchmarks.dial_drawing import draw_dials


class DialDrawingTest(unittest.TestCase):
    def test_round_trip_sections_and_bore(self):
        cfg = dict(wall_mm=3.1, stem_radius_mm=3.3, under_knob_mm=.45)
        controls = {key: dict(radius_mm=r, height_mm=h, bevel_mm=b) for key, r, h, b in (
            ("knob_left", 9, 8, .6), ("knob_mid", 9.4, 9, .55), ("knob_main", 24, 15, 1))}
        with TemporaryDirectory() as root:
            path = Path(root)/"dials.dxf"
            draw_dials(dict(construction=cfg, controls=controls), path)
            doc = ezdxf.readfile(path)
        self.assertEqual(doc.units, ezdxf.units.MM)
        self.assertFalse(doc.audit().has_errors)
        m = doc.modelspace()
        self.assertIn("NO RELEASE", " ".join(t.dxf.text for t in m.query("TEXT")))
        self.assertEqual(len(m.query("CIRCLE")), 9)
        self.assertEqual(len(m.query("ARC")), 3)
        self.assertEqual(len(m.query("DIMENSION")), 6)
        for arc in m.query("ARC"):
            self.assertAlmostEqual(arc.dxf.radius, 2)
            self.assertAlmostEqual(math.cos(math.radians(arc.dxf.start_angle))*2, 1.6)
            self.assertGreater(arc.dxf.end_angle-arc.dxf.start_angle, 180)
        for i, (section, dial) in enumerate(zip(m.query("LWPOLYLINE[layer=='PROFILE']"), controls.values())):
            self.assertTrue(section.closed)
            x, y = zip(*section.get_points("xy"))
            self.assertAlmostEqual(max(x)-min(x), 2*dial["radius_mm"])
            self.assertAlmostEqual(max(y)-min(y), dial["height_mm"]+5.1)
            self.assertAlmostEqual(y[1]-min(y), 7.6)
            self.assertAlmostEqual(x[2]-x[1], 3.6)
            self.assertAlmostEqual(max(y)-y[1], dial["height_mm"]-2.5)
            for value, dim in zip((2*dial["radius_mm"], max(y)-min(y)), m.query("DIMENSION")[2*i:2*i+2]):
                self.assertAlmostEqual(value, dim.get_measurement())
        self.assertEqual(len(m.query("LWPOLYLINE[layer=='PROFILE']")), 3)
