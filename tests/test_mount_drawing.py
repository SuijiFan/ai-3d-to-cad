from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import ezdxf

from benchmarks.mount_drawing import draw_mounts
from tripo_prod.service_joint import add_joint
from tripo_prod.panel_rebuild import build_stages


class MountSheetTest(unittest.TestCase):
    def test_true_size_hole_views(self):
        p = dict(width_mm=180, depth_mm=128, side_draft=.025, front_draft=.02, rear_draft=.02,
                 panel_slope=.23, panel_z_mm=57, rear_slope=.01, rear_z_mm=66.6,
                 corner_mm=2., rim_mm=1.8, construction=dict(wall_mm=3.2, base_mm=3.2,
                 lap_height_mm=2., lap_clearance_mm=.4, lap_width_mm=1.6, stem_radius_mm=3.2,
                 stem_clearance_mm=.4, under_knob_mm=.4, recess_depth_mm=.45, radial_margin_mm=.55),
                 controls={name:dict(x_mm=x, u_mm=0., radius_mm=10., height_mm=8., bevel_mm=.5)
                           for name,x in zip(("knob_left","knob_mid","knob_main"),(-40,0,40))})
        parts, _, stages = build_stages(p, bonded_lap=True)
        _, joints = add_joint(p, parts, stages)
        with TemporaryDirectory() as d:
            path = Path(d)/"mounts.dxf"
            draw_mounts(p, joints, path)
            doc = ezdxf.readfile(path)
            joints["side_3"]["axis"] = (1., 0., 0.)
            with self.assertRaises(ValueError):
                draw_mounts(p, joints, path)
        self.assertEqual(doc.units, ezdxf.units.MM)
        audit = doc.audit()
        self.assertFalse(audit.errors or audit.fixes)
        m = doc.modelspace()
        self.assertEqual(len(m.query("CIRCLE")), 16)
        for key, site in joints.items():
            x, y, z = site["origin_mm"]
            if key.startswith("bottom"):
                center = (110+x, 128-y)
            else:
                center = (313+(y if x > 0 else -y), (194 if x>0 else 143)+
                          (z-p["construction"]["base_mm"])*(1+p["side_draft"]**2)**.5)
            holes = [e for e in m.query("CIRCLE") if e.dxf.center.isclose((*center,0))]
            self.assertEqual(sorted(h.dxf.radius for h in holes), [1.9, 3.5])
        self.assertEqual(len(m.query("DIMENSION")), 8)
        self.assertIn("NOT RELEASED", " ".join(t.dxf.text for t in m.query("TEXT")))
