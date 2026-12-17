"""Distinguish intended mounting contact from a hidden interference."""
import unittest

from benchmarks.mechanism_suite import _disc
from benchmarks.powered_skate import _holes, _motor, BASE, SEAT


def _pad():
    pad = _disc(0, 0, 6.8, BASE, SEAT, 36) - _disc(0, 0, 1.7, -6, 0, 64)
    for x, y in _holes(0, 0):
        pad -= _disc(x, y, .9, -6, 0, 64)
    return pad


class SeatTests(unittest.TestCase):
    def test_nominal_seat_and_fasteners(self):
        _, check = _motor(_pad(), 0, 0, .15)
        self.assertGreater(check["shaft_or_body_gap_mm"], .19)
        self.assertLess(check["shaft_or_body_gap_mm"], .21)

    def test_oversized_pilot_fails_even_when_the_shaft_is_clear(self):
        pad = _pad() - _disc(0, 0, 2.4, -6, 0)
        with self.assertRaisesRegex(ValueError, "Mount stock"):
            _motor(pad, 0, 0, .15)

    def test_partial_bore_is_not_a_clearance_hole(self):
        pad = _pad() + _disc(0, 3.3, 1.2, -4, -3)
        with self.assertRaisesRegex(ValueError, "Mount stock"):
            _motor(pad, 0, 0, .15)

    def test_host_rib_must_not_graze_the_motor_bell(self):
        pad = _pad() + _disc(7.65, 0, .75, -4, 4)
        with self.assertRaisesRegex(ValueError, "fastener clearance"):
            _motor(pad, 0, 0, .15)
