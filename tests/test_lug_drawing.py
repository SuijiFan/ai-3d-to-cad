import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import ezdxf

from benchmarks.lug_drawing import draw_lug


class LugDrawingTest(unittest.TestCase):
    def test_three_projections_and_taps(self):
        for degrees in (1.1, 2.0):
            d = math.tan(math.radians(degrees))
            with TemporaryDirectory() as tmp:
                path = Path(tmp)/"lug.dxf"
                draw_lug(d, path)
                doc = ezdxf.readfile(path)
            self.assertEqual(doc.units, ezdxf.units.MM)
            audit = doc.audit()
            self.assertFalse(audit.errors or audit.fixes)
            m = doc.modelspace()
            notes = " ".join(t.dxf.text for t in m.query("TEXT"))
            self.assertIn("M3 x 0.5 THRU", notes)
            self.assertIn("NO RELEASE", notes)
            section, side, bottom = m.query("LWPOLYLINE[layer=='PROFILE']")
            self.assertTrue(all(view.closed for view in (section, side, bottom)))
            front = section.get_points("xy")
            self.assertAlmostEqual(front[2][1]-front[0][1], 2.8)
            self.assertAlmostEqual(front[4][0]-front[0][0], 14-15*d)
            self.assertAlmostEqual(front[3][0]-front[0][0], 14-2.8*d)
            circle, = m.query("CIRCLE")
            x, y = bottom.get_points("xy")[0]
            self.assertAlmostEqual(circle.dxf.center.x-x, 5)
            self.assertAlmostEqual(y-circle.dxf.center.y, 5)
            self.assertAlmostEqual(circle.dxf.radius, 1.5)
            mouth, = m.query("ELLIPSE[layer=='PROFILE']")
            x, y = side.get_points("xy")[0]
            self.assertAlmostEqual(mouth.dxf.center.x-x, 11)
            self.assertAlmostEqual(mouth.dxf.center.y-y, 10)
            self.assertAlmostEqual(mouth.dxf.ratio, math.cos(math.radians(degrees)))
            actual = sorted(dim.get_measurement() for dim in m.query("DIMENSION"))
            expected = sorted([15, 11.2, 2.8, 14-15*d, 16, 5, 10, 5, 5])
            self.assertEqual(len(actual), len(expected))
            for a, b in zip(actual, expected):
                self.assertAlmostEqual(a, b)
