import unittest

import cadquery as cq

from tripo_prod.service_joint import check_slide, fit_margins, lug_blank, layout, seat


class JointTests(unittest.TestCase):
    def test_finite_stroke_obstacle_between_clear_endpoints(self):
        piece = cq.Solid.makeBox(5, 3, 1)
        block = cq.Solid.makeBox(.2, .2, .03, (3, 1, 5.1))
        self.assertGreater(piece.distance(block), 0)
        self.assertGreater(piece.translate((0, 0, 10)).distance(block), 0)
        with self.assertRaisesRegex(ValueError, "blocked"):
            check_slide(piece, [block], (0, 0, 10))
        check_slide(piece, [block], (0, 0, -10))

    def test_sliding_contact_allowed_but_curved_blank_refused(self):
        a = cq.Solid.makeBox(1, 1, 1)
        check_slide(a, [a.translate((1, 0, 0))], (0, 0, 2))
        with self.assertRaises(ValueError):
            check_slide(cq.Solid.makeCylinder(2, 10), [a], (0, 0, 10))

    def test_assembly_limits(self):
        ok = fit_margins(3.2, .20)
        self.assertAlmostEqual(ok["shank_radial_mm"], .175)
        self.assertAlmostEqual(ok["head_recess_mm"], .10)
        self.assertFalse(fit_margins(3.2, .40)["positive"])
        self.assertFalse(fit_margins(1.7, .20)["positive"])
        for v in (-1., float("nan"), True):
            with self.assertRaises(ValueError):
                fit_margins(3.2, v)

    def test_undercut_seat_cannot_be_mistaken_for_flat_bearing(self):
        shell = cq.Solid.makeBox(16, 16, 3.2, (-8, -8, 0))
        origin, axis = (0, 0, 0), (0, 0, 1)
        shell = shell.cut(cq.Solid.makeCylinder(1.9, 4))
        shell = shell.cut(cq.Solid.makeCylinder(3.5, 1.55))
        self.assertAlmostEqual(seat(shell, origin, axis, 3.2), 16.933, places=2)
        slot = cq.Solid.makeBox(6, .5, 3, (-3, 2, 1))
        with self.assertRaisesRegex(ValueError, "bearing"):
            seat(shell.cut(slot), origin, axis, 3.2)

    def test_second_size_and_unsupported_envelope(self):
        p = dict(width_mm=180, depth_mm=128, side_draft=.025, construction=dict(
            wall_mm=3.2, base_mm=3.2, lap_height_mm=2., lap_width_mm=1.6, lap_clearance_mm=.4))
        mounts = layout(p)
        self.assertEqual(len(mounts), 4)
        self.assertTrue(lug_blank(p["side_draft"]).isValid())
        self.assertEqual({abs(m["y"]) for m in mounts}, {45})
        p["construction"]["lap_height_mm"] = 3.
        with self.assertRaises(ValueError):
            layout(p)
