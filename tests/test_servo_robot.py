"""X330 drawing checks and the collision that requires relief at the fork root."""

import unittest

import numpy as np

from benchmarks.bloom_robot import _shaft
from benchmarks.iris_robot import _fork, plan
from benchmarks.servo_robot import _build, _flange, _hardware, selected


class ServoRobotTest(unittest.TestCase):
    def test_catalog_and_mount_pattern(self):
        case, horn, plate = _hardware(54)
        lo, hi = np.array((case + horn).bounding_box()).reshape(2, 3)
        np.testing.assert_allclose((hi-lo)[[0, 2, 1]], selected()["dimensions_mm"])
        self.assertEqual(hi[2]+45, 9.5)
        for x in (46, 62):
            for z in (-37.5, -67.5):
                self.assertLess((_shaft(x, z, 1.1, -33, -29) ^ plate).volume(), 1e-6)
        for x, z in [(48, -45), (60, -45), (54, -51), (54, -39)]:
            self.assertLess((_shaft(x, z, .75, -7, -3) ^ horn).volume(), 1e-6)

    def test_hinge_datum(self):
        spec = plan("0"*64)["mechanism"]
        spec["joints"][0]["origin_mm"][2] += 1
        with self.assertRaisesRegex(ValueError, "hinge pattern"):
            _build(spec, {}, 54)

    def test_short_relief_removes_final_collision(self):
        def deploy(part):
            return part.translate([-54, 0, 45]).rotate([0, 128, 0]).translate([54, 0, -45])

        case = _hardware(54)[0]
        raw = _fork().translate([13, 0, 0])
        self.assertGreater((case ^ deploy(raw)).volume(), 8.)
        self.assertGreater(case.min_gap(deploy(_flange(raw, 54)), 5), 1.19)
