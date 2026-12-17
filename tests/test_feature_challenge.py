import unittest

import numpy as np

from benchmarks.feature_challenge import evaluate, fixtures


class FeatureChallengeTests(unittest.TestCase):
    def test_all_features_cross_seam_and_have_real_background(self):
        for name, (_, _, core, far) in fixtures().items():
            self.assertFalse((core & far).any())
            self.assertGreater(far.mean(), .6)
            if name != "blank":
                self.assertTrue((core[0] & core[-1]).any())

    def test_no_credit_for_locking_everything_or_returning_unchanged_input(self):
        case = fixtures()["blank"]
        for flag in (True, False):
            row = evaluate("blank", case, lambda raw, *_: (raw, np.full(raw.shape, flag)))
            self.assertFalse(row["passed"])
            self.assertEqual(row["rms_drop"], 0.)

    def test_missed_or_moved_core_overrides_perfect_background(self):
        case = fixtures()["fork"]
        raw, truth, core, _ = case
        target = np.where(core, raw, truth)
        self.assertTrue(evaluate("fork", case, lambda *_: (target, core))["passed"])
        missed = core.copy()
        missed[-1] = False
        self.assertFalse(evaluate("fork", case, lambda *_: (target, missed))["passed"])
        target[0, np.flatnonzero(core[0])[0]] += 1e-5
        self.assertFalse(evaluate("fork", case, lambda *_: (target, core))["passed"])

    def test_feature_protection_and_recovery(self):
        from tripo_prod.feature_fit import fit_features

        for name, case in fixtures().items():
            with self.subTest(case=name):
                row = evaluate(name, case, fit_features)
                self.assertTrue(row["passed"], row)
