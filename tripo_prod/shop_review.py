"""Review one STEP part in mm against a proposed process. No manufacturing release."""

import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path

import cadquery as cq
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut


def read_part(path):
    objects = cq.importers.importStep(str(path)).vals()
    if len(objects) == 1:
        shape = objects[0]
        while shape.ShapeType() == "Compound" and len(list(shape)) == 1:
            shape = next(iter(shape))
        if shape.ShapeType() == "Solid" and shape.isValid() and shape.Volume() > 0:
            return shape
    raise ValueError(f"Expected one valid positive STEP solid in {path}")


def _cut(stock, tool):
    op = BRepAlgoAPI_Cut(stock.wrapped, tool.wrapped)
    if not op.IsDone() or op.Shape().IsNull():
        raise ValueError("Failed CAD subtraction")
    result = cq.Shape.cast(op.Shape())
    if not result.isValid():
        raise ValueError("Invalid CAD subtraction result")
    return result


def _difference(a, b):
    """Two directed differences. Equal scalar volume alone can hide a shifted bore."""
    return [sum(abs(s.Volume(1e-7)) for s in _cut(x, y).Solids()) for x, y in ((a, b), (b, a))]


def compare_stage(stock, cutters, target):
    """Replay removal on the exported stock. Cutters represent voids, not CAM paths."""
    removed = []
    for cutter in cutters:
        after = _cut(stock, cutter)
        volume = stock.Volume(1e-7) - after.Volume(1e-7)
        if len(after.Solids()) != 1 or not math.isfinite(volume) or volume <= 1e-6:
            raise ValueError("Empty or disconnected machining step")
        removed.append(volume)
        stock = after
    excess, missing = _difference(stock, target)
    if not removed or not (excess + missing <= 1e-5 and abs(stock.Volume(1e-7)-target.Volume(1e-7)) <= 1e-5):
        raise ValueError("Replayed part differs from target STEP")
    return dict(removed_mm3=removed, excess_mm3=excess, missing_mm3=missing)


def turning_review(solid, axis, origin):
    """Rotation about the specified spindle is necessary for pure concentric turning."""
    if (len(axis) != 3 or len(origin) != 3 or not all(math.isfinite(x) for x in [*axis, *origin])
            or not 0 < math.hypot(*axis) < math.inf):
        raise ValueError("Expected a finite spindle origin and nonzero direction")
    unit = [x / math.hypot(*axis) for x in axis]
    end = [p + d for p, d in zip(origin, unit)]
    differences = {}
    for angle in (90, 37):
        other = solid.rotate(tuple(origin), tuple(end), angle)
        differences[str(angle)] = sum(_difference(solid, other))
    largest = max(differences.values())
    return dict(axis=unit, origin_mm=list(origin), symmetric_difference_mm3=differences,
                max_difference_mm3=largest, rotation_invariant_at_probes=largest <= 1e-5,
                limits="Two rotations only. Tool reach, workholding and machine capability unverified.")


def radial_stack(bore, stem, bore_pm, stem_pm, eccentricity, buildup):
    """Diameter ± limits, combined radial offset and total finish closing one radial gap."""
    values = (bore, stem, bore_pm, stem_pm, eccentricity, buildup)
    if (any(isinstance(v, bool) or not math.isfinite(v) or v < 0 for v in values)
            or bore <= bore_pm or stem <= stem_pm):
        raise ValueError("Invalid diameter or tolerance")
    nominal = (bore-stem)/2
    gap = nominal - (bore_pm+stem_pm)/2 - eccentricity - buildup
    return dict(bore_mm=bore, stem_mm=stem, bore_pm_mm=bore_pm, stem_pm_mm=stem_pm,
                eccentricity_mm=eccentricity, finish_loss_mm=buildup,
                nominal_radial_mm=nominal, min_radial_mm=gap)


def review_file(path, axis, *, origin=None, draft_deg=None):
    if (origin is None) == (draft_deg is None):
        raise ValueError("Specify a spindle origin OR a minimum draft")
    part = read_part(path)
    if origin is not None:
        process = "turning"
        result = turning_review(part, axis, origin)
    else:
        from .step_pull import pull_review
        process = "straight_pull"
        result = pull_review(part, axis, draft_deg)
    return dict(file=path.name, sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                volume_mm3=part.Volume(1e-7), faces=dict(Counter(f.geomType() for f in part.Faces())),
                process=process, result=result, ready_for_tooling=False, ready_for_production=False)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("part", type=Path)
    cli.add_argument("--axis", type=float, nargs=3, required=True)
    process = cli.add_mutually_exclusive_group(required=True)
    process.add_argument("--origin-mm", type=float, nargs=3, help="Concentric turning spindle origin")
    process.add_argument("--draft-deg", type=float, help="Straight pull draft screening angle")
    cli.add_argument("-o", "--out", type=Path, required=True)
    args = cli.parse_args()
    report = review_file(args.part, args.axis, origin=args.origin_mm, draft_deg=args.draft_deg)
    with args.out.open("x", encoding="utf8") as stream:
        stream.write(json.dumps(report, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
