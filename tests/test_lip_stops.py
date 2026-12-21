import math
from pathlib import Path
import tempfile
import unittest

import cadquery as cq

from tripo_prod.lip_stops import lip_stops
from tripo_prod.shop_review import read_part


def _box(x, y, height, z=0.):
    return cq.Solid.makeBox(x, y, height, (-x/2, -y/2, z))


def _pair(draft=0.):
    pocket = cq.Workplane("XY").rect(22, 16).extrude(5, taper=math.degrees(math.atan(draft))).val()
    upper = _box(30, 24, 7).cut(pocket)
    lip = _box(20, 14, 2).cut(_box(17, 11, 3))
    return upper, _box(30, 24, 2, -2).fuse(lip)


class LipStopsTests(unittest.TestCase):
    def test_drafted_step_top_is_tighter_than_root(self):
        upper, base = _pair(.1)
        with tempfile.TemporaryDirectory() as tmp:
            paths = [Path(tmp)/f"{key}.step" for key in ("shell", "plate")]
            for obj, path in zip((upper, base), paths):
                obj.exportStep(str(path))
            upper, base = map(read_part, paths)
        base = base.translate((.25, -.4, 0))
        stops = lip_stops(upper, base)
        self.assertEqual(len(stops), 4)
        for s in stops:
            self.assertAlmostEqual(math.hypot(s["nx"], s["ny"]), 1.)
            self.assertAlmostEqual(s["clearance_mm"], .8-.25*s["nx"]+.4*s["ny"])
        for x, blocked in ((.54, False), (.56, True)):
            overlap = upper.intersect(base.translate((x, 0, 0))).Volume()
            self.assertEqual(overlap > 1e-6, blocked)

    def test_fixed_lug_reverses_direction_and_ignores_overhang_above_lip(self):
        upper, base = _pair()
        lug = _box(2, 3, 3).translate((7, 0, 0)).fuse(_box(3, 3, 1, 3).translate((7.5, 0, 0)))
        stops = lip_stops(upper, base, [lug, _box(1, 1, 6)])
        self.assertEqual(len(stops), 8)
        tight = min(stops, key=lambda s: s["clearance_mm"])
        self.assertAlmostEqual(tight["nx"], -1.)
        self.assertAlmostEqual(tight["clearance_mm"], .5)
        self.assertGreater(lug.intersect(base.translate((-.51, 0, 0))).Volume(), 0)
        self.assertAlmostEqual(lug.intersect(base.translate((.51, 0, 0))).Volume(), 0.)

    def test_reject_unmodelled_wall_geometry(self):
        upper, base = _pair()
        boss = _box(2, 2, 5, 1)
        rib = _box(3, 2, 4).translate((10.5, 0, 0))
        for bad in (upper.fuse(boss), upper.fuse(rib), upper.cut(cq.Solid.makeCylinder(1, 8))):
            with self.assertRaises(ValueError):
                lip_stops(bad, base)
        with self.assertRaises(ValueError):
            lip_stops(upper, _box(30, 24, 2, -2))
