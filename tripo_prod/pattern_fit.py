"""Fixed-orientation fit of one rigid plate over parallel, coaxial-head screws."""

import argparse
import csv
import hashlib
import io
import json
import math
from pathlib import Path


FIELDS = ("site", "screw_x_mm", "screw_y_mm", "bore_x_mm", "bore_y_mm",
          "counter_x_mm", "counter_y_mm", "bore_d_mm", "counter_d_mm",
          "shank_d_mm", "head_d_mm", "gap_mm")
STOP_FIELDS = ("name", "nx", "ny", "clearance_mm")
EPS = 1e-8  # Numerical threshold, not a fabrication tolerance.


def _boundary(center, radius, previous):
    """A point on the new circle, or endpoints of its arcs inside earlier disks."""
    yield center - radius * (center/abs(center) if center else 1)
    for other, r in previous:
        d = abs(other-center)
        if not d or d > radius+r or d < abs(radius-r):
            continue
        unit = (other-center)/d
        x = (d*d + (radius-r)*(radius+r))/(2*d)
        y = math.sqrt(max(0., (radius-x)*(radius+x)))
        yield center + unit*complex(x, y)
        yield center + unit*complex(x, -y)


def _dot(a, b):
    return a.real*b.real + a.imag*b.imag


def _on_stop(normal, offset, disks, walls):
    """Clip the new boundary line against all previous disks and half-planes."""
    base, tangent = normal*offset, normal*1j
    lo, hi = -math.inf, math.inf
    for center, r in disks:
        d = abs(_dot(center, normal)-offset)
        if d > r+1e-11:
            return None
        half = math.sqrt(max(0., (r-d)*(r+d)))
        mid = _dot(center, tangent)
        lo, hi = max(lo, mid-half), min(hi, mid+half)
    for n, limit in walls:
        slope, room = _dot(n, tangent), limit-_dot(n, base)
        if slope > 0:
            hi = min(hi, room/slope)
        elif slope < 0:
            lo = max(lo, room/slope)
        elif room < -1e-11:
            return None
    if hi < lo-1e-11:
        return None
    return base+tangent*min(hi, max(lo, 0.))


def _point(disks, travel, margin, stops):
    # When the old witness is outside, convexity forces any surviving region
    # to touch the new boundary. No XY grid or pairwise-only acceptance.
    previous = [(0j, travel)]
    point = 0j
    for center, radius in disks:
        r = radius-margin
        if r < 0:
            return None
        if abs(point-center) > r:
            point = next((p for p in _boundary(center, r, previous)
                          if all(abs(p-c) <= s+1e-11 for c, s in previous)), None)
            if point is None:
                return None
        previous.append((center, r))
    walls = []
    for normal, clearance in stops:
        limit = clearance-margin
        if _dot(normal, point) > limit:
            point = _on_stop(normal, limit, previous, walls)
            if point is None:
                return None
        walls.append((normal, limit))
    return point


def _best_shift(disks, travel, stops=()):
    lo = min(r-abs(c) for c, r in disks)
    hi = min(r-max(0., abs(c)-travel) for c, r in disks)
    for _, clearance in stops:
        lo = min(lo, clearance)
        hi = min(hi, clearance+travel)
    best = 0j
    for _ in range(50):
        if hi-lo < 1e-10:
            break
        mid = (lo+hi)/2
        point = _point(disks, travel, mid, stops)
        if point is None:
            hi = mid
        else:
            lo, best = mid, point
    if abs(best) > travel:
        best *= travel/abs(best)
    return best


def review(rows, sites, travel_mm, *, reserve_mm=0., max_gap_mm=0., stops=None):
    """Maximize the worst hole or stop clearance within circular fixture travel."""
    def finite(v):
        return type(v) in (int, float) and math.isfinite(v)

    if not all(finite(v) and v >= 0 for v in (travel_mm, reserve_mm, max_gap_mm)):
        raise ValueError("Expected nonnegative finite limits")
    if not sites or len(set(sites)) != len(sites) or any(not s.strip() for s in sites):
        raise ValueError("Expected distinct site identifiers")
    walls = {}
    if stops is not None:
        for row in stops:
            if set(row) != set(STOP_FIELDS) or not all(finite(row[k]) for k in STOP_FIELDS[1:]):
                raise ValueError("Invalid stop measurements")
            key, n = row["name"], complex(row["nx"], row["ny"])
            if not isinstance(key, str) or not key.strip() or key in walls or not 0 < abs(n) < math.inf:
                raise ValueError("Expected distinct stop names and nonzero XY directions")
            walls[key] = (n/abs(n), row["clearance_mm"])
        if not walls:
            raise ValueError("Empty stop list")
    limits, gaps, seats = {}, {}, {}
    for row in rows:
        if set(row) != set(FIELDS) or not all(finite(row[k]) for k in FIELDS[1:]):
            raise ValueError("Missing or non-finite measurements")
        name, sx, sy, bx, by, cx, cy, bore, counter, shank, head, gap = (row[k] for k in FIELDS)
        if name in limits or name not in sites:
            raise ValueError(f"Duplicate or unexpected site: {name}")
        if not 0 < bore < counter or not 0 < shank < head:
            raise ValueError(f"{name}: invalid stepped diameters")
        # Separate circular seats in a common plate frame. A merged pocket
        # cannot be assessed as two independent cylindrical counterbores.
        center = complex(cx, cy)
        for other, (point, diameter) in seats.items():
            if abs(center-point) < (counter+diameter)/2-EPS:
                raise ValueError(f"{other}/{name}: overlapping counterbores")
        seats[name] = center, counter
        through, cap = complex(sx-bx, sy-by), complex(sx-cx, sy-cy)
        # The head must also cover the whole through bore with a positive land.
        limits[name] = dict(shank_mm=(through, (bore-shank)/2),
                            head_mm=(cap, (counter-head)/2),
                            bearing_mm=(through, (head-bore)/2))
        gaps[name] = gap
    if set(limits) != set(sites):
        raise ValueError(f"Missing sites: {sorted(set(sites)-limits.keys())}")

    disks = [disk for name in sites for disk in limits[name].values()]
    if not all(math.isfinite(abs(c)) for c, _ in disks):
        raise ValueError("Unrepresentable axis displacement")
    effective = [(c, r-reserve_mm) for c, r in disks] if walls else disks
    shift = _best_shift(effective, travel_mm, tuple(walls.values()))
    datum = min(r-abs(c) for c, r in disks) - reserve_mm
    margin = min(r-abs(c-shift) for c, r in disks) - reserve_mm
    results = {}
    for name in sites:
        gap = gaps[name]
        seat = ("interference" if gap < -EPS else "excess_gap" if gap > max_gap_mm+EPS
                else "gap_allowed" if gap > EPS else "contact")
        clearances = {k: r-abs(c-shift) for k, (c, r) in limits[name].items()}
        results[name] = dict(**clearances, gap_mm=gap, seat=seat,
                             radial_ok=min(clearances.values())-reserve_mm > EPS)
    seated = all(-EPS <= gap <= max_gap_mm+EPS for gap in gaps.values())
    report = dict(travel_mm=travel_mm, reserve_mm=reserve_mm, max_gap_mm=max_gap_mm,
                shift_mm=[shift.real, shift.imag], sites=results,
                gap_range_mm=max(gaps.values())-min(gaps.values()), seats_ok=seated,
                datum_margin_mm=datum, min_margin_mm=margin,
                fit_at_datum=seated and datum > EPS, fit_with_translation=seated and margin > EPS,
                ready_for_tooling=False, ready_for_production=False,
                scope="Fixed rotation, XY translation only. Signed gaps at seated datum. "
                      "No tilt, compliance, threads, preload or verification of available travel.")
    if walls:
        slack = {k: gap-_dot(n, shift) for k, (n, gap) in walls.items()}
        joint = min(margin, min(slack.values()))
        at_zero = min(datum, min(gap for _, gap in walls.values()))
        report.update(stop_slack_mm=slack, joint_margin_mm=joint, datum_joint_margin_mm=at_zero,
                      fit_at_datum=seated and at_zero > EPS, fit_with_translation=seated and joint > EPS)
    return report


def _read_csv(path, fields):
    data = path.read_bytes()
    reader = csv.DictReader(io.StringIO(data.decode("utf-8-sig")), strict=True)
    if reader.fieldnames != list(fields):
        raise ValueError(f"Expected CSV columns: {','.join(fields)}")
    rows = []
    for row in reader:
        if None in row or None in row.values():
            raise ValueError(f"Malformed row {reader.line_num}")
        rows.append({fields[0]:row[fields[0]], **{k: float(row[k]) for k in fields[1:]}})
    return rows, hashlib.sha256(data).hexdigest()


def review_csv(path, sites, travel_mm, *, stops_csv=None, **kwargs):
    rows, digest = _read_csv(path, FIELDS)
    hashes = dict(input_sha256=digest)
    if stops_csv is not None:
        kwargs["stops"], hashes["stops_sha256"] = _read_csv(stops_csv, STOP_FIELDS)
    return dict(**hashes, **review(rows, sites, travel_mm, **kwargs))


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("csv", type=Path)
    cli.add_argument("--sites", nargs="+", required=True)
    cli.add_argument("--travel-mm", type=float, required=True, help="Allowed XY shift radius")
    cli.add_argument("--stops", type=Path, help="CSV of directional plate clearance limits")
    cli.add_argument("--reserve-mm", type=float, default=0., help="Required extra radial margin")
    cli.add_argument("--max-gap-mm", type=float, default=0., help="Allowed positive seat gap only")
    cli.add_argument("-o", "--out", type=Path, required=True)
    args = cli.parse_args()
    try:
        report = review_csv(args.csv, args.sites, args.travel_mm,
                            reserve_mm=args.reserve_mm, max_gap_mm=args.max_gap_mm, stops_csv=args.stops)
        payload = json.dumps(report, indent=2, allow_nan=False)
        with args.out.open("x", encoding="utf8") as stream:
            stream.write(payload)
    except (ValueError, OSError, csv.Error) as error:
        cli.error(str(error))
    print("XY shift (mm)", report["shift_mm"], "margin (mm)", report.get("joint_margin_mm", report["min_margin_mm"]),
          "seats OK", report["seats_ok"])
    return 0 if report["fit_with_translation"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
