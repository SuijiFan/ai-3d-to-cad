import unittest

import numpy as np

from benchmarks.band_challenge import errors, evaluate, fixtures, seam_errors


class BandChallengeTests(unittest.TestCase):
    def test_closing_seam_includes_both_sides(self):
        d = np.zeros((640, 80, 3))
        d[:10, :, 0] = 1
        d[-10:, :, 1] = 2
        np.testing.assert_allclose(errors(d)["seam_rms_mm"], [np.sqrt(2.5), 0, 0, 0])

    def test_position_match_does_not_hide_derivative_mismatch(self):
        knots = np.r_[np.zeros(4), .25, .5, .75, np.ones(4)]
        for order in range(3):
            panels = np.zeros((4, 7, 7, 3))
            panels[0, order, :, 0] = .01
            jumps = seam_errors(panels, knots, knots)
            self.assertEqual(jumps[:order], [0.]*order)
            self.assertGreater(jumps[order], .001)

    def test_only_the_groove_may_be_refused(self):
        def reject(*args):
            raise ValueError("unresolved_feature")

        for case, r in fixtures().items():
            self.assertEqual(evaluate(case, r, reject)["passed"], case == "groove")

    def test_analytic_recovery(self):
        from tripo_prod.band_fit import fit_band

        for case, r in fixtures().items():
            with self.subTest(case=case):
                row = evaluate(case, r, fit_band)
                self.assertTrue(row["passed"], row)
