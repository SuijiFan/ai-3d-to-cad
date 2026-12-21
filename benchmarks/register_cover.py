"""Replay a controller base drilling trial at the best shared XY registration."""

import argparse
import csv
import json
import math
from pathlib import Path
import shutil

import cadquery as cq
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common

from benchmarks.check_joint import DISTANCE_MM, VOLUME_MM3, _volume, verify
from benchmarks.rebuild_dac import _sha
from benchmarks.shop_panel import _save
from tripo_prod.lip_stops import EPS as PROFILE_EPS, lip_stops
from tripo_prod.pattern_fit import FIELDS, STOP_FIELDS, _read_csv, review
from tripo_prod.service_joint import DEPTH, _place, check_slide, layout, lug_blank
from tripo_prod.shop_review import _cut, read_part


SITES = [f"bottom_{i}" for i in range(1, 5)]


def _drill(blank, rows, nominal, thickness):
    """Change only hole positions and diameters. All other interfaces stay fixed."""
    panel = blank
    for row in rows:
        ref = nominal[row["site"]]
        if any(abs(row[k]-ref[k]) > 1e-6 for k in
               ("screw_x_mm", "screw_y_mm", "shank_d_mm", "head_d_mm", "gap_mm")):
            raise ValueError("Fixed assembly changed. Use pattern_fit for measured screw or seat changes")
        # The large pocket must contain the bore and both cuts must stay in flat stock.
        before = panel.Volume(1e-7)
        for prefix, depth in (("bore", thickness+1), ("counter", DEPTH)):
            origin = (row[prefix+"_x_mm"], row[prefix+"_y_mm"], -1.)
            panel = _cut(panel, cq.Solid.makeCylinder(row[prefix+"_d_mm"]/2, depth+1, origin))
        expected = math.pi/4*(row["bore_d_mm"]**2*(thickness-DEPTH) + row["counter_d_mm"]**2*DEPTH)
        if len(panel.Solids()) != 1 or abs(before-panel.Volume(1e-7)-expected) > VOLUME_MM3:
            raise ValueError(f"{row['site']}: incomplete or overlapping stepped cut")
    return panel.Solids()[0]


def _pose(panel, fixed, shift):
    moved = panel.translate((*shift, 0.))
    pairs = {}
    for name, body in fixed.items():
        contact = name == "upper" or name.startswith(("lug_", "bottom_"))
        gap = moved.distance(body)
        overlap = _volume(BRepAlgoAPI_Common, moved, body)
        ok = math.isfinite(gap) and (gap <= DISTANCE_MM) == contact and overlap <= VOLUME_MM3
        pairs[name] = dict(gap_mm=gap, overlap_mm3=overlap, expected_contact=contact, ok=ok)
    return dict(pairs=pairs, passed=all(pair["ok"] for pair in pairs.values()))


def run(source, measurements, out, travel_mm, reserve_mm=0.):
    """Use service_panel stock, the original hardware and a new hole inspection CSV."""
    hashes = json.loads((source/"exterior.json").read_bytes())["sha256"]
    inputs = {}

    def checked(name):
        path = source/name
        inputs[name] = _sha(path)
        if inputs[name] != hashes.get(name):
            raise ValueError(f"Source hash mismatch: {name}")
        return path

    p = json.loads(checked("parameters.json").read_bytes())
    base = read_part(checked("stock/base.step"))
    upper = read_part(checked("stock/upper.step"))
    blank = lug_blank(p["side_draft"])
    lugs = [_place(blank, m) for m in layout(p)]
    stops = lip_stops(upper, base, lugs)
    nominal, _ = _read_csv(checked("bottom_nominal.csv"), FIELDS)
    rows, digest = _read_csv(measurements, FIELDS)
    free = review(rows, SITES, travel_mm, reserve_mm=reserve_mm)
    fit = review(rows, SITES, travel_mm, reserve_mm=reserve_mm, stops=stops)
    panel = _drill(base, rows, {r["site"]:r for r in nominal}, p["construction"]["base_mm"])

    names = ["upper", "knob_left", "knob_mid", "knob_main"]
    names.extend(f"{role}_{i}" for i in range(1, 5) for role in ("lug", "side", "bottom"))
    paths = {name:checked(f"finished/{name}.step") for name in names}
    fixed = {name:read_part(path) for name, path in paths.items()}
    for i, lug in enumerate(lugs, 1):
        if _cut(fixed[f"lug_{i}"], lug).Volume(1e-7) > VOLUME_MM3:
            raise ValueError("Lug outside the checked blank")
    out.mkdir(parents=True, exist_ok=False)
    with (out/"stops.csv").open("x", newline="", encoding="utf-8-sig") as stream:
        writer = csv.DictWriter(stream, STOP_FIELDS)
        writer.writeheader()
        writer.writerows(stops)
    free_pose = _pose(panel, fixed, free["shift_mm"])
    pose = _pose(panel, fixed, fit["shift_mm"])
    report = dict(source_sha256=inputs, input_sha256=digest, stops_sha256=_sha(out/"stops.csv"),
                  holes_only=free, holes_only_pose=free_pose, constrained=fit, constrained_pose=pose,
                  profile_resolution_mm=PROFILE_EPS, stroke=None, assembly_verified=False,
                  ready_for_tooling=False, ready_for_production=False,
                  limits="Drilling trial only. Nominal screw axes, stock, seating and counterbore depth. "
                         "No seam appearance, hardware tests, deformation or actual fixture qualification.")
    if fit["fit_with_translation"] and fit["joint_margin_mm"] > PROFILE_EPS and pose["passed"]:
        shift = (*fit["shift_mm"], 0.)
        stationary = [s for name, s in fixed.items() if name not in SITES]
        try:
            count = check_slide(base.translate(shift), stationary, (0, 0, -25))
        except ValueError as error:
            if str(error) != "Motion envelope blocked":
                raise
            report["stroke"] = dict(passed=False, down_mm=25)
        else:
            report["stroke"] = dict(passed=True, down_mm=25, leading_faces=count)
            (out/"finished").mkdir()
            assembly = cq.Assembly(name="Cover_registration_trial")
            for name, path in paths.items():
                shutil.copyfile(path, out/"finished"/path.name)
                assembly.add(fixed[name], name=name)
            final = panel.translate(shift)
            final.exportStep(str(out/"finished/base.step"))
            assembly.add(final, name="base")
            assembly.export(str(out/"assembly.step"))
            verify(out)
            report["assembly_verified"] = True
    _save(out/"registration.json", report)
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("measurements", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--travel-mm", type=float, required=True)
    parser.add_argument("--reserve-mm", type=float, default=0.)
    args = parser.parse_args()
    result = run(args.source, args.measurements, args.out, args.travel_mm, args.reserve_mm)
    print("Verified", result["assembly_verified"], "shift", result["constrained"]["shift_mm"],
          "joint margin", result["constrained"]["joint_margin_mm"])
    raise SystemExit(0 if result["assembly_verified"] else 1)
