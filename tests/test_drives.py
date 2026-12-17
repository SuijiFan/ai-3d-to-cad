"""Small analytic cases independent of the engineering benchmark files."""
from hashlib import sha256
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np
import trimesh

from tripo_prod.design_plan import Mechanism
from tripo_prod.drives import SERVOS, ServoDuty, QuadDuty, _quad, _servo, review_drive


def servo(**edits):
    return ServoDuty(**dict(dict(mode="servo", sku="XL330-M288-T", duration_s=2., voltage_v=5.,
                                bus_limit_a=2., auxiliary_a=.1, factor=1., density_g_cm3=1.,
                                masses=[], friction_nm=0., speed_fraction=.5), **edits))


def quad(**edits):
    return QuadDuty(**dict(dict(mode="quad", motor="EX1103 KV11000", propeller="2023R", voltage_v=7.4,
                               bus_limit_a=20., per_channel_a=6., auxiliary_a=.5, factor=1.5, motor_z_mm=1.,
                               thrust_retained=1., rotors=list("abcd"), density_g_cm3=1., masses=[]), **edits))


def mechanism():
    return Mechanism(joints=[dict(name="swing", parent="base", child="arm", kind="revolute",
                                  axis=[0, 2, 0], limits=[0, 90])],
                     waypoints=[dict(swing=90)], clearance_mm=.1,
                     envelopes=[dict(name=k, parent="arm", kind="cylinder", start_mm=[x,y,3],
                                     end_mm=[x,y,11], radius_mm=27, active="path")
                                for k,(x,y) in zip("abcd", [(-40,-50),(40,-50),(40,50),(-40,50)])])


class DriveTests(unittest.TestCase):
    def test_analytic_box_inertia_gravity_and_cycloid(self):
        box = trimesh.creation.box([100, 10, 10]).apply_translation([50, 0, 0])
        solids = {"arm":box}
        r = _servo(servo(), mechanism(), solids, {"arm":10.})
        self.assertEqual(r["failures"], [])
        j = r["joints"]["swing"]
        self.assertAlmostEqual(j["inertia_kg_m2"], .01*(.1**2/3+.01**2/12))
        self.assertAlmostEqual(j["gravity_bound_nm"], .01*9.80665*.05)
        self.assertAlmostEqual(j["peak_rpm"], 15.)
        self.assertAlmostEqual(j["acceleration_nm"], math.pi**2*j["inertia_kg_m2"]/4)
        fast = _servo(servo(duration_s=.25, bus_limit_a=1), mechanism(), solids, {"arm":10.})
        self.assertCountEqual(fast["failures"], ["swing/speed_budget","stall_bus_budget"])
        self.assertIsNone(fast["min_screen_duration_s"])
        self.assertAlmostEqual(r["min_screen_duration_s"], 90/(3*51.5))

    def test_duration_backsolve_respects_inertia(self):
        m = mechanism()
        m.joints[0].axis = [0.,0.,1.]
        case = servo(masses=[dict(part="arm", point_mm=[300,0,0], mass_g=300.)])
        def passes(t):
            return _servo(case.model_copy(update=dict(duration_s=t)), m, {"arm":trimesh.creation.box()}, {"arm":1.})
        bound = passes(.2)["min_screen_duration_s"]
        self.assertEqual(passes(bound*.99)["failures"], ["swing/torque_budget"])
        self.assertFalse(passes(bound*1.01)["failures"])

    def test_payload_and_unsupported_cases(self):
        box = trimesh.creation.box()
        load = dict(part="arm", point_mm=[100,0,0], mass_g=100.)
        case = servo(sku="XL330-M077-T", masses=[load])
        m = mechanism()
        result = _servo(case,m,{"arm":box},{"arm":1.})
        self.assertIn("swing/torque_budget", result["failures"])
        self.assertIsNone(result["min_screen_duration_s"])
        with self.assertRaises(ValueError):
            _servo(servo(voltage_v=6.),m,{}, {})
        m.waypoints.append(dict(swing=70))
        with self.assertRaises(ValueError):
            _servo(case,m,{}, {})

    def test_centered_measured_point_and_eccentric_load(self):
        w = 4*(40.9-3.8-.88)
        r = _quad(quad(), mechanism(), [(w, [0,0,0])])
        self.assertAlmostEqual(r["hover"]["bus_a"], .5+4*2.12)
        self.assertTrue(np.allclose(r["balanced_gf"], 40.9))
        r = _quad(quad(), mechanism(), [(w, [10,0,0])])
        a,b,c,d = r["balanced_gf"]
        self.assertAlmostEqual(40*(b+c-a-d), 10*w)
        self.assertAlmostEqual(a+c, b+d)
        self.assertGreater(r["hover"]["channel_a"][1], r["hover"]["channel_a"][0])

    def test_no_extrapolation_or_invalid_geometry(self):
        for g in (10., 600.):
            r = _quad(quad(), mechanism(), [(g,[0,0,0])])
            self.assertIn("hover/outside_bench_curve", r["failures"])
            self.assertIsNone(r["reserve"]["bus_a"])
        for case in [quad(voltage_v=8.4), quad(rotors=list("acbd")), quad(rotors=list("aabb"))]:
            with self.assertRaises(ValueError):
                _quad(case,mechanism(),[])
        r = _quad(quad(),mechanism(),[(200., [100,0,0])])
        self.assertIn("hover/no_positive_balance", r["failures"])

    def test_bus_and_channel_limits_independent(self):
        result = _quad(quad(bus_limit_a=16.),mechanism(),[(200.,[0,0,0])])
        self.assertEqual(result["failures"], ["reserve/bus_budget"])
        result = _quad(quad(bus_limit_a=30.,per_channel_a=5.),mechanism(),[(200.,[0,0,0])])
        self.assertEqual(result["failures"], ["reserve/channel_budget"])

    def test_purchased_parts_integrity_and_mass(self):
        with TemporaryDirectory() as temp:
            root = Path(temp)
            (root/"parts").mkdir()
            m = mechanism().model_dump()
            m["joints"] += [dict(kind="fixed",name=k,parent=p,child=k)
                            for k,p in [("case","base"),("horn","arm")]]
            plan = dict(title="Fixture", process="fdm", source_plan_sha256="0"*64, material="PLA",
                        printer="bambu_x1c", servo=SERVOS["XL330-M288-T"], mechanism=m,
                        hardware={"swing":dict(case="case",horn="horn")})
            raw = json.dumps(plan).encode()
            (root/"design_plan.json").write_bytes(raw)
            hashes = {}
            for part in ["base","arm","case","horn"]:
                name = f"parts/{part}.stl"
                data = trimesh.creation.box([10,10,10]).export(file_type="stl")
                (root/name).write_bytes(data)
                hashes[name] = sha256(data).hexdigest()
            ok = dict(passed=True)
            audit = dict(passed=True, mount=ok, stl_readback=ok, motion=dict(passed=True, certified_min_gap_mm=.2),
                         sha256=hashes, plan_sha256=sha256(raw).hexdigest(), print_orientations=dict(base={},arm={}))
            (root/"audit.json").write_text(json.dumps(audit))
            r = review_drive(root, servo())
            self.assertFalse(r["ready_for_production"])
            self.assertEqual(sum(r["part_mass_g"].values()),20.)
            self.assertEqual(r["joints"]["swing"]["moving_g"],2.)
            with self.assertRaisesRegex(ValueError, "payload"):
                review_drive(root, servo(masses=[dict(part="other", point_mm=[0,0,0],mass_g=1.)]))
            (root/"parts/horn.stl").write_bytes(b"changed")
            with self.assertRaisesRegex(ValueError, "Changed part"):
                review_drive(root,servo())
            (root/"design_plan.json").write_bytes(raw+b" ")
            with self.assertRaisesRegex(ValueError, "changed plan"):
                review_drive(root,servo())
