"""Extract the +X, +Y corner of a service_panel STEP set for joint trials in mm."""

import argparse
from itertools import combinations
import json
import math
from pathlib import Path
import shutil

import cadquery as cq
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common

from benchmarks.check_joint import DISTANCE_MM, VOLUME_MM3, _match, _read, _volume
from benchmarks.rebuild_dac import _sha
from tripo_prod.shop_review import read_part


def run(source, out):
    names = ("upper", "base", "lug_1", "side_1", "bottom_1")
    files = {name:f"finished/{name}.step" for name in names}
    recorded = json.loads((source/"checks.json").read_bytes())["sha256"]
    hashes = {path:_sha(source/path) for path in files.values()}
    if any(recorded.get(path) != digest for path, digest in hashes.items()):
        raise ValueError("Source hash mismatch against service_panel checks.json")
    original = {name:read_part(source/path) for name, path in files.items()}

    # Leave 6 mm of additional shell toward the middle and above the lug.
    lug = original["lug_1"].BoundingBox()
    x, y, z = lug.xmin-6, lug.ymin-6, lug.zmax+6
    bounds = original["base"].BoundingBox().add(original["upper"].BoundingBox())
    if not (0 < x < bounds.xmax and 0 < y < bounds.ymax and bounds.zmin < z < bounds.zmax):
        raise ValueError("Expected the first lug in the +X, +Y corner")
    clip = cq.Solid.makeBox(bounds.xmax+1-x, bounds.ymax+1-y, z-bounds.zmin+1, (x,y,bounds.zmin-1))

    out.mkdir(parents=True, exist_ok=False)
    (out/"finished").mkdir()
    assembly = cq.Assembly(name="Corner_1")
    parts, source_diff, assembly_diff = {}, {}, {}
    for name, path in files.items():
        target = original[name].intersect(clip)
        if len(target.Solids()) != 1 or not target.isValid():
            raise ValueError(f"{name}: expected a single connected coupon part")
        if name in ("upper", "base"):
            target.exportStep(str(out/path))
        else:
            shutil.copyfile(source/path, out/path)
        parts[name] = read_part(out/path)
        source_diff[name] = _match(name, target, parts[name])
        assembly.add(parts[name], name=name)
    assembly.export(str(out/"assembly.step"))
    solids = _read(out/"assembly.step", len(parts))
    for name, part in parts.items():
        matches = [s for s in solids if (s.Center()-part.Center()).Length <= DISTANCE_MM]
        if len(matches) != 1:
            raise ValueError(f"{name}: no unique registered assembly solid")
        assembly_diff[name] = _match(name, part, matches[0])
        solids.remove(matches[0])

    separate = {("upper", "bottom_1"), ("base", "side_1"), ("side_1", "bottom_1")}
    pairs = []
    for a, b in combinations(names, 2):
        gap = parts[a].distance(parts[b])
        overlap = _volume(BRepAlgoAPI_Common, parts[a], parts[b])
        contact = (a, b) not in separate
        if not math.isfinite(gap) or (gap <= DISTANCE_MM) != contact or not overlap <= VOLUME_MM3:
            raise ValueError(f"{a}/{b}: expected contact={contact}, gap {gap} mm, overlap {overlap} mm3")
        pairs.append(dict(parts=[a, b], contact=contact, gap_mm=gap, overlap_mm3=overlap))

    report = dict(source_sha256=hashes, cut_mm=dict(x_min=x, y_min=y, z_max=z),
                  datum="Original assembly coordinates. Cut upper and base only.",
                  clipped_source_differences_mm3=source_diff, assembly_differences_mm3=assembly_diff,
                  solid_count=len(parts), pair_count=len(pairs), contacts=sum(p["contact"] for p in pairs),
                  max_overlap_mm3=max(p["overlap_mm3"] for p in pairs), pairs=pairs,
                  distance_threshold_mm=DISTANCE_MM, volume_threshold_mm3=VOLUME_MM3,
                  sha256={path:_sha(out/path) for path in ["assembly.step", *files.values()]},
                  limits="Nominal threads only. No torque, fatigue, warpage or full housing stiffness test.",
                  ready_for_tooling=False, ready_for_production=False)
    (out/"checks.json").write_text(json.dumps(report, indent=2, allow_nan=False), encoding="utf8")
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("out", type=Path)
    args = parser.parse_args()
    checks = run(args.source, args.out)
    print(checks["cut_mm"], checks["contacts"], checks["max_overlap_mm3"])
