"""A second, independently synthesized console and incompatible shapes."""

import unittest

import numpy as np
import trimesh

from tripo_prod.panel_rebuild import fit, build, build_stages


def _synthetic(count=3):
    # Analytic surface patches with different width, panel slope, break and dial layout.
    rng = np.random.default_rng(72)
    rand = rng.uniform
    patches = []
    w, d, m, b = 90., 64., .23, 57.
    x, y = rand(-86,86,80000), rand(-60,60,80000)
    z = np.minimum(b+m*y, 66.6+.01*y)
    patches.append(np.c_[x,y,z])
    for sign in (-1,1):
        z = rand(0,39,12000)
        patches.append(np.c_[sign*(w-.018*z),rand(-58,58,len(z)),z])
        patches.append(np.c_[rand(-86,86,len(z)),sign*(d-.014*z),z])
        for side in (-1,1):
            arm = rand(.05,1.95,len(z))
            patches.append(np.c_[sign*(w-.018*z-arm),side*(d-.014*z-2+arm),z])
        y, cut = rand(-32,32,4000),rand(.05,1.75,4000)
        z = b+y*m-(1.8-cut)*np.hypot(1,m)
        patches.append(np.c_[sign*(w-.018*z-cut),y,z])
    for cx,cy,r,h in [(-56,5,10,11),(-15,-6,13,8),(37,3,20,14)][:count]:
        theta = rand(0,2*np.pi,30000)
        wall = rng.random(len(theta))<.7
        radius = np.where(wall, r, r*np.sqrt(rng.random(len(theta))))
        height = np.where(wall, rand(.5,h,len(theta)), h)
        along = cy+np.sin(theta)*radius
        y = (along-m*height)/np.hypot(1,m)
        z = b + (height+m*along)/np.hypot(1,m)
        patches.append(np.c_[cx+np.cos(theta)*radius,y,z])
    return np.vstack(patches)


class PanelRebuildTest(unittest.TestCase):
    def test_removable_joint_on_second_size(self):
        from benchmarks.shop_panel import candidate
        from tripo_prod.service_joint import add_joint, check_service, lug_stages
        from tripo_prod.shop_review import compare_stage

        p = candidate(fit(_synthetic()))
        parts, _, stages = build_stages(p, bonded_lap=True)
        hardware, joints = add_joint(p, parts, stages)
        combined = {**parts, **hardware}
        self.assertEqual(len(combined), 17)
        self.assertEqual(len(stages["base"][1]), 8)
        self.assertEqual(len(stages["upper"][1]), 14)
        stock, cuts = lug_stages(p)
        replay = compare_stage(stock, cuts.values(), hardware["lug_1"])
        self.assertEqual(len(replay["removed_mm3"]), 4)
        report = check_service(p, combined, joints, stages["base"][0])
        self.assertEqual(len(report["fasteners"]), 8)
        self.assertTrue(all(not row["adverse"]["positive"] for row in report["fasteners"].values()))
        # A short blind recess in place of one threaded passage lacks screw clearance.
        site = joints["side_1"]
        import cadquery as cq
        plug = cq.Solid.makeCylinder(1.6, 1, cq.Vector(*site["origin_mm"])+cq.Vector(*site["axis"])*6,
                                     site["axis"])
        combined["lug_1"] = combined["lug_1"].fuse(plug)
        with self.assertRaisesRegex(ValueError, "blocked"):
            check_service(p, combined, joints, stages["base"][0])

    def test_alternative_mold_blanks_and_second_operations(self):
        from benchmarks.shop_panel import candidate
        from tripo_prod.shop_review import compare_stage
        from tripo_prod.step_pull import pull_review

        original = fit(_synthetic())
        p = candidate(original)
        self.assertLess(original["rear_draft"], p["rear_draft"])
        parts, features, stages = build_stages(p, bonded_lap=True)
        self.assertEqual(features["bosses"], [])
        self.assertLess(abs(parts["base"].intersect(parts["upper"]).Volume()), 1e-6)
        for body in (parts["base"], stages["upper"][0]):
            review = pull_review(body, (0, 0, 1), 1)
            self.assertEqual(review["obstructed_lines"], 0)
            self.assertLess(review["planar_projection"]["excess_mm2"], 1e-6)
            self.assertLess(review["low_draft_area_mm2"], 1e-6)
        self.assertGreater(pull_review(parts["upper"], (0, 0, 1), 1)["obstructed_lines"], 0)
        for name, (stock, cuts) in stages.items():
            replay = compare_stage(stock, cuts.values(), parts[name])
            self.assertEqual(len(replay["removed_mm3"]), 6 if name == "upper" else 1)

    def test_second_console(self):
        p = fit(_synthetic())
        self.assertAlmostEqual(p["panel_slope"], .23, places=4)
        self.assertAlmostEqual(p["rear_slope"], .01, places=4)
        self.assertAlmostEqual(p["width_mm"],180,places=2)
        self.assertAlmostEqual(p["rim_mm"],1.8,places=2)
        self.assertAlmostEqual(p["corner_mm"],2.,places=2)
        for knob,(x,u,r) in zip(p["controls"].values(), [(-56,5,10),(-15,-6,13),(37,3,20)]):
            np.testing.assert_allclose([knob["x_mm"],knob["u_mm"],knob["radius_mm"]], [x,u,r], atol=.05)
        parts, _ = build(p)
        self.assertEqual(len(parts),5)
        self.assertTrue(all(s.isValid() and len(s.Solids())==1 for s in parts.values()))
        self.assertAlmostEqual(parts["upper"].distance(parts["knob_mid"]), .4, places=5)

    def test_two_controls_refused(self):
        with self.assertRaisesRegex(ValueError, "three raised controls"):
            fit(_synthetic(2))

    def test_no_controls_refused(self):
        with self.assertRaisesRegex(ValueError, "three raised controls"):
            fit(_synthetic(0))

    def test_dial_crossing_roof_break_refused(self):
        params = fit(_synthetic())
        params["controls"]["knob_main"]["u_mm"] = 32
        with self.assertRaisesRegex(ValueError, "outside the sloped panel"):
            build(params)

    def test_ball_refused(self):
        ball = trimesh.creation.icosphere(subdivisions=4, radius=80)
        with self.assertRaisesRegex(ValueError, "plane|planar|roof"):
            fit(ball.vertices+[0,0,80])

    def test_recess_breaching_wall_refused(self):
        params = fit(_synthetic())
        params["construction"]["recess_depth_mm"] = 3.5
        with self.assertRaisesRegex(ValueError, "wall"):
            build(params)
