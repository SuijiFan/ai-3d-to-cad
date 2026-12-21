import csv
import math
from pathlib import Path
import tempfile
import unittest

from tripo_prod.pattern_fit import FIELDS, review, review_csv


def hole(name, x=0., y=0., gap=0., at=0.):
    return dict(zip(FIELDS, (name, at+x, y, at, 0., at, 0., 3.8, 7., 3., 6., gap), strict=True))


def fit(*rows, travel=.2, **kwargs):
    return review(rows, [row["site"] for row in rows], travel, **kwargs)


def stop(name, nx, ny, gap=.4):
    return dict(name=name, nx=nx, ny=ny, clearance_mm=gap)


class PatternTests(unittest.TestCase):
    def test_diagonal_lip_is_not_an_axis_limit_or_circular_travel(self):
        stops = [stop("X", 1, 0), stop("Y", 0, 1), stop("corner", 1, 1)]
        row = hole("a", .34, .34)
        self.assertGreater(math.hypot(*fit(row, travel=.5)["shift_mm"]), .4)
        result = fit(row, travel=.5, stops=stops)
        self.assertFalse(result["fit_at_datum"])
        self.assertTrue(result["fit_with_translation"])
        for value in result["shift_mm"]:
            self.assertAlmostEqual(value, .17)
        self.assertAlmostEqual(result["min_margin_mm"], .4-.17*math.sqrt(2))
        self.assertAlmostEqual(result["joint_margin_mm"], result["stop_slack_mm"]["corner"])

    def test_stop_can_rule_out_all_positions(self):
        result = fit(hole("a", .85), travel=.6, stops=[stop("stop", 1., 0.)])
        self.assertFalse(result["fit_with_translation"])
        self.assertAlmostEqual(result["joint_margin_mm"], -.025)
        self.assertAlmostEqual(result["shift_mm"][0], .425)

    def test_two_active_walls_and_asymmetric_slack(self):
        stops = [stop("left", -1, 0, .1), stop("right", 1, 0, .3),
                 stop("bottom", 0, -1, .1), stop("top", 0, 1, .3)]
        r = fit(hole("a"), stops=stops)
        self.assertAlmostEqual(r["joint_margin_mm"], .2)
        for value in r["shift_mm"]:
            self.assertAlmostEqual(value, .1)
        r = fit(hole("a", .5), travel=.6, reserve_mm=.1, stops=[stop("X", 1, 0)])
        self.assertAlmostEqual(r["shift_mm"][0], .3)
        self.assertAlmostEqual(r["joint_margin_mm"], .1)

    def test_invalid_stops(self):
        a = stop("left", -1, 0)
        for stops in ([], [a, a], [stop("zero", 0, 0)], [stop("", 1, 0)],
                      [stop("bad", math.inf, 0)], [stop("bad", 0, 1, math.nan)]):
            with self.assertRaises(ValueError):
                fit(hole("a"), stops=stops)

    def test_shared_shift_and_fixture_limit(self):
        rows = [hole("a", .27, .36), hole("b", .27, .36, at=20.)]
        result = fit(*rows)
        self.assertFalse(result["fit_at_datum"])
        self.assertTrue(result["fit_with_translation"])
        self.assertAlmostEqual(result["min_margin_mm"], .15)
        self.assertAlmostEqual(result["shift_mm"][0], .12)
        self.assertAlmostEqual(result["shift_mm"][1], .16)
        self.assertFalse(fit(*rows, travel=.05)["fit_with_translation"])
        self.assertFalse(fit(*rows, reserve_mm=.15)["fit_with_translation"])
        self.assertFalse(result["ready_for_production"])

    def test_opposing_errors_each_correctable_but_not_together(self):
        a, b = hole("1", y=.45), hole("2", y=-.45, at=20.)
        for row in (a, b):
            self.assertTrue(fit(row)["fit_with_translation"])
        result = fit(a, b)
        self.assertFalse(result["fit_with_translation"])
        self.assertAlmostEqual(result["min_margin_mm"], -.05)

    def test_three_disks_no_global_fit_despite_pairwise_overlap(self):
        side = .72
        rows = [hole("a"), hole("b", side, at=20.), hole("c", side/2, side*math.sqrt(3)/2, at=40.)]
        for i in range(3):
            self.assertTrue(fit(rows[i], rows[i-1], travel=1)["fit_with_translation"])
        result = fit(*rows, travel=1)
        self.assertFalse(result["fit_with_translation"])
        self.assertAlmostEqual(result["min_margin_mm"], .4-side/math.sqrt(3))

    def test_independent_counterbore_and_bearing(self):
        a = dict(hole("a"), counter_x_mm=.6)
        result = fit(a, travel=0)
        self.assertFalse(result["fit_with_translation"])
        self.assertAlmostEqual(result["sites"]["a"]["head_mm"], -.1)
        self.assertTrue(fit(a)["fit_with_translation"])
        b = dict(hole("b", .2), bore_d_mm=5.7)
        self.assertAlmostEqual(fit(b, travel=0)["sites"]["b"]["bearing_mm"], -.05)

    def test_signed_seat_mismatch_includes_uniform_height_error(self):
        rows = [hole(str(i), gap=.15, at=i*20.) for i in range(4)]
        result = fit(*rows)
        self.assertEqual(result["gap_range_mm"], 0.)
        self.assertFalse(result["fit_with_translation"])
        self.assertTrue(fit(*rows, max_gap_mm=.15)["fit_with_translation"])
        rows[0]["gap_mm"] = -.15
        result = fit(*rows, max_gap_mm=.15)
        self.assertFalse(result["fit_with_translation"])
        self.assertEqual(result["sites"]["0"]["seat"], "interference")

    def test_different_ids_do_not_make_overlapping_seats_independent(self):
        for distance in (0., 5., 6.9):
            with self.assertRaisesRegex(ValueError, "a/b"):
                fit(hole("a"), hole("b", at=distance))
        self.assertTrue(fit(hole("a"), hole("b", at=7.1))["fit_at_datum"])

    def test_csv_expected_sites_and_numeric_validation(self):
        row = hole("a")
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/"part.csv"
            with path.open("w", newline="", encoding="utf-8-sig") as stream:
                writer = csv.DictWriter(stream, FIELDS)
                writer.writeheader()
                writer.writerow(row)
            self.assertTrue(review_csv(path, ["a"], 0.)["fit_at_datum"])
            stops = Path(tmp)/"walls.csv"
            stops.write_text("name,nx,ny,clearance_mm\nleft,-1,0,.1\n")
            result = review_csv(path, ["a"], 0., stops_csv=stops)
            self.assertAlmostEqual(result["joint_margin_mm"], .1)
            self.assertEqual(len(result["stops_sha256"]), 64)
            stops.write_text("name,nx,ny,clearance_mm\n")
            with self.assertRaises(ValueError):
                review_csv(path, ["a"], 0., stops_csv=stops)
            with self.assertRaises(ValueError):
                review_csv(path, ["a", "b"], .2)
            for bad in ("", ",extra", "NaN", "1e400"):
                path.write_text(",".join(FIELDS)+"\n"+",".join(map(str, list(row.values())[:-1]))+","+bad)
                with self.assertRaises(ValueError):
                    review_csv(path, ["a"], .2)
        for value in (-1., True, math.nan, math.inf):
            with self.assertRaises(ValueError):
                fit(row, travel=value)
            with self.assertRaises(ValueError):
                fit(dict(row, head_d_mm=value))
        with self.assertRaises(ValueError):
            review([row, row], ["a", "b"], .2)
