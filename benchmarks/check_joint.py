"""Independently compare the serviceable controller STEP assembly and its 17 parts."""

import argparse
import hashlib
from itertools import combinations
import json
import math
from pathlib import Path

import cadquery as cq
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common, BRepAlgoAPI_Cut


# Numerical geometry thresholds only, not manufacturing tolerances.
DISTANCE_MM = 1e-5
VOLUME_MM3 = 1e-5


def _read(path, count):
    pending = cq.importers.importStep(str(path)).vals()
    bodies = []
    while pending:
        item = pending.pop()
        if item.ShapeType() == "Compound":
            pending.extend(item)
        elif item.ShapeType() == "Solid" and item.isValid() and item.Volume(1e-7) > 0:
            bodies.append(item)
        else:
            raise ValueError(f"{path.name}: invalid or non-solid STEP component")
    if len(bodies) != count:
        raise ValueError(f"{path.name}: expected {count} solids, got {len(bodies)}")
    return bodies


def _volume(operation, a, b):
    result = operation(a.wrapped, b.wrapped)
    if not result.IsDone() or result.Shape().IsNull():
        raise ValueError("CAD Boolean failed")
    shape = cq.Shape.cast(result.Shape())
    if not shape.isValid():
        raise ValueError("Invalid CAD Boolean result")
    return sum(abs(s.Volume(1e-7)) for s in shape.Solids())


def _match(name, a, b):
    diff = [_volume(BRepAlgoAPI_Cut, x, y) for x, y in ((a, b), (b, a))]
    if not (sum(diff) <= VOLUME_MM3 and abs(a.Volume(1e-7) - b.Volume(1e-7)) <= VOLUME_MM3):
        raise ValueError(f"{name}: material differs by {diff} mm3")
    return diff


def verify(folder):
    names = ["upper", "base", "knob_left", "knob_mid", "knob_main"]
    contacts = [("upper", "base")]
    for i in range(1, 5):
        lug, side, bottom = f"lug_{i}", f"side_{i}", f"bottom_{i}"
        names.extend([lug, side, bottom])
        contacts.extend([("upper", lug), ("base", lug), ("upper", side),
                         (lug, side), ("base", bottom), (lug, bottom)])
    expected = {frozenset(pair) for pair in contacts}
    paths = {name: folder/"finished"/f"{name}.step" for name in names}
    if set((folder/"finished").glob("*.step")) != set(paths.values()):
        raise ValueError("Mismatched finished STEP file list")

    assembly = folder/"assembly.step"
    solids = _read(assembly, len(names))
    parts, assembly_diff, lug_diff = {}, {}, {}
    for name, path in paths.items():
        part, = _read(path, 1)
        parts[name] = part
        matches = [s for s in solids if (part.Center() - s.Center()).Length <= DISTANCE_MM]
        if len(matches) != 1:
            raise ValueError(f"{name}: no unique registered assembly solid")
        assembly_diff[name] = _match(name, part, matches[0])
        solids.remove(matches[0])

    lugs = {name: shape for name, shape in parts.items() if name.startswith("lug_")}
    if sum(s.Center().x < 0 for s in lugs.values()) != 2:
        raise ValueError("Expected two lugs on each side")
    for name, lug in lugs.items():
        centered = lug.translate(-lug.Center())
        if lug.Center().x < 0:
            centered = centered.rotate((0, 0, 0), (0, 0, 1), 180)
        if name == "lug_1":
            reference = centered
        else:
            lug_diff[name] = _match(name, reference, centered)

    pairs = []
    for a, b in combinations(names, 2):
        overlap = _volume(BRepAlgoAPI_Common, parts[a], parts[b])
        gap = parts[a].distance(parts[b])
        contact = frozenset((a, b)) in expected
        if not overlap <= VOLUME_MM3 or not math.isfinite(gap) or (gap <= DISTANCE_MM) != contact:
            raise ValueError(f"{a}/{b}: expected contact={contact}, gap {gap} mm, overlap {overlap} mm3")
        pairs.append(dict(parts=[a, b], contact=contact, gap_mm=gap, overlap_mm3=overlap))

    hashes = {p.relative_to(folder).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest()
              for p in [assembly, *paths.values()]}
    report = dict(solid_count=len(parts), pair_count=len(pairs), contacts=len(expected),
                  max_overlap_mm3=max(p["overlap_mm3"] for p in pairs),
                  minimum_noncontact_mm=min(p["gap_mm"] for p in pairs if not p["contact"]),
                  assembly_differences_mm3=assembly_diff, lug_differences_mm3=lug_diff,
                  distance_threshold_mm=DISTANCE_MM, volume_threshold_mm3=VOLUME_MM3,
                  pairs=pairs, sha256=hashes, ready_for_production=False)
    target = folder/"checks.json"
    if target.exists():
        if json.loads(target.read_bytes()) != report:
            raise ValueError("Saved checks differ from this verification")
    else:
        with target.open("x", encoding="utf8") as stream:
            json.dump(report, stream, indent=2, allow_nan=False)
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    checks = verify(parser.parse_args().folder)
    print(json.dumps({k: checks[k] for k in ("solid_count", "pair_count", "contacts",
                                             "max_overlap_mm3", "minimum_noncontact_mm")}))
