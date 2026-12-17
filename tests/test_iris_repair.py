"""The repair can move axes and print surfaces but must preserve X330 geometry."""

import unittest

import numpy as np

from benchmarks.bloom_robot import _shaft
from benchmarks.iris_repair import HOME, TARGET, _backplate_span, _pattern, _warper, propose
from benchmarks.servo_robot import _hardware


class IrisRepairTest(unittest.TestCase):
    def setUp(self):
        self.rows = propose([154.36, 149.58, 134], [259.69, 253.53, 150.4])

    def test_only_oversize_inputs_trigger_repair(self):
        self.assertFalse(propose(HOME, TARGET))
        self.assertEqual(self.rows[0]["radius_mm"], 41)
        self.assertEqual(self.rows[0]["shorten_mm"], 10)
        self.assertEqual(propose([132, 128, 127], TARGET)[0]["shorten_mm"], 3)

    def test_spread_is_limited_by_adjacent_mounts(self):
        r = self.rows[-1]["radius_mm"]
        self.assertTrue(np.all(_backplate_span(r) <= HOME[:2]))
        self.assertTrue(np.any(_backplate_span(r+1) > HOME[:2]))

    def test_no_axis_deformation_or_toe_tilt(self):
        source = np.array([[47., 0, -45], [57., 18, 35], [60., -18, 54]])
        delta = _warper(self.rows[-1])(source.copy())-source
        np.testing.assert_allclose(delta[0], [0, 0, 0])
        np.testing.assert_allclose(delta[1:], [[-6, 0, -10], [-6, 0, -10]])

    def test_diagonal_clock_requires_both_mating_patterns(self):
        holes = _pattern(45)
        case, horn, _ = _hardware(47, holes)
        standard = _hardware(47)[1]
        lo, hi = np.reshape((case+horn).bounding_box(), (2, 3))
        np.testing.assert_allclose(hi-lo, [20, 26, 34])
        for x, z in holes:
            self.assertAlmostEqual(np.hypot(x, z), 6)
            gauge = _shaft(47+x, z-45, .75, -6.4, -3.6)
            self.assertLess((horn ^ gauge).volume(), 1e-5)
            self.assertGreater((standard ^ gauge).volume(), 4.)

    def test_front_driver_intersects_46_8_not_46_9(self):
        # Witness at the inner corner of the neighboring back plate.
        x, z = _pattern(45)[-1]
        for r, blocked in ((46.8, True), (46.9, False)):
            plate = _hardware(r)[2].trim_by_plane([1, 0, 0], r-10.6)
            probe = _shaft(r+x, -45+z, 2.2, -.19, 10).rotate([0, 0, -360/7])
            self.assertEqual((plate ^ probe).volume() > 1e-5, blocked)
