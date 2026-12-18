"""Propose visible, gently curved patches in a calibrated GLB or STL."""
import argparse
import json
from pathlib import Path

import numpy as np

from .corner_scan import _depths, _sample
from .exterior_audit import _locator
from .patch_tool import digest, load_surface


def _window(field, step):
    """Largest centred rectangle without silhouettes, ledges or steep slopes."""
    u, v = np.gradient(field, step)
    okay = (np.hypot(u, v) < .9) & np.isfinite(field)
    for slope in (u, v):
        okay &= np.hypot(*np.gradient(slope, step)) < .20
    k = len(field)//2
    # Collapse the four quadrants onto positive radii. An expanding rectangle
    # is admissible only while every enclosed sample is admissible.
    quarter = okay[k:, k:] & okay[k::-1, k:] & okay[k:, k::-1] & okay[k::-1, k::-1]
    valid = np.logical_and.accumulate(np.logical_and.accumulate(quarter, axis=0), axis=1)
    i, j = np.where(valid)
    good = (2*step*np.minimum(i, j) >= 14) & (np.maximum(i, j) <= 3*np.minimum(i, j))
    if not good.any():
        return
    i, j = i[good], j[good]
    winner = np.argmax(i*j)
    return i[winner], j[winner]


def _directions(basis):
    # Uniform directions relative to the principal axes of the surface.
    i = np.arange(72)+.5
    h = 1.-2*i/len(i)
    r = np.sqrt(1.-h*h)
    phi = i*np.pi*(3.-np.sqrt(5.))
    sphere = np.column_stack([r*np.cos(phi), r*np.sin(phi), h])
    return np.vstack([basis, -basis, sphere @ basis])


def _seeds(tree, points, basis, span):
    for n in _directions(basis):
        yield points[(points @ n).argmax()], n
    # Saddles may have all support points on their rims. Also start at
    # the first hit seen along each principal axis from outside the part.
    for n in np.vstack([basis, -basis]):
        depth = _depths(tree, np.zeros((1, 3)), n, 2*span)[0]
        if np.isfinite(depth):
            yield depth*n, n


def scan_surfaces(mesh):
    """Suggest tangent windows, ranked by visible projected area."""
    p, normals, _ = _sample(mesh)
    basis = np.linalg.eigh(np.cov(p.T))[1][:, ::-1].T
    tree = _locator(mesh)
    span = mesh.scale
    step = float(np.clip(mesh.extents.max()/84, .65, 2.))
    grid = np.arange(-32, 33)*step
    x, y = np.meshgrid(grid, grid, indexing="ij")
    rows = []
    for centre, seed in _seeds(tree, p, basis, span):
        neighbours = (np.linalg.norm(p-centre, axis=1) < 4*step) & (normals @ seed > .5)
        if neighbours.sum() < 10:
            continue
        n = normals[neighbours].mean(axis=0)
        if np.linalg.norm(n) < .91:
            continue
        n /= np.linalg.norm(n)
        # A first hit down an open cup may be its inside wall. Automatic
        # proposals stay near the outer support plane, even on a saddle.
        if (p @ n).max()-centre @ n > .08*mesh.extents.max():
            continue
        u = basis[0] if abs(basis[0] @ n) < .9 else basis[1]
        u = u-(u @ n)*n
        u /= np.linalg.norm(u)
        points = centre+x.ravel()[:, None]*u+y.ravel()[:, None]*np.cross(n, u)
        field = _depths(tree, points, n, 2*span).reshape(x.shape)
        if not abs(field[32, 32]) < .1:
            continue
        win = _window(field, step)
        if win is None:
            continue
        i, j = win
        region = np.s_[32-i:33+i, 32-j:33+j]
        # Report departure from the best plane separately from ripple.
        z = field[region].ravel()
        design = np.column_stack([np.ones_like(z), x[region].ravel(), y[region].ravel()])
        dev = z-design @ np.linalg.lstsq(design, z, rcond=None)[0]
        sag = float(np.sqrt(np.mean(dev**2)))
        if sag < .08:
            continue
        size = 2*step*np.array(win)
        guide = dict(center_mm=centre.tolist(), normal=n.tolist(), u_axis=u.tolist(),
                     width_mm=float(size[0]), height_mm=float(size[1]))
        rows.append(dict(guide=guide, plane_rms_mm=sag, area_mm2=float(np.prod(size))))
    selected = []
    for row in sorted(rows, key=lambda t: -t["area_mm2"]):
        p0 = np.array(row["guide"]["center_mm"])
        if not any(np.linalg.norm(p0-t["guide"]["center_mm"]) < .55*np.sqrt(t["area_mm2"])
                   for t in selected):
            selected.append(row)
    return selected


def run(source, out, *, size_mm, max_move_mm, min_wall_mm=0., protected_boxes_mm=(),
        retriangulate_collinear=False, orient_isolated=False, repair=0, contact_budget_mm=None,
        puncture_gap_mm=None, reconstruct_punctures=False, cluster_wall_mm=None, section_plan=None,
        mirror_punctures=False, local_mirror_plane=None, improve_folds=False):
    """Generate standalone review plans and optionally verify one combined STL."""
    if (not np.isfinite([max_move_mm, min_wall_mm]).all() or max_move_mm <= 0
            or min_wall_mm < 0 or type(repair) is not int or repair < 0):
        raise ValueError("invalid_scan_limits")
    if contact_budget_mm is not None and not 0 <= contact_budget_mm <= max_move_mm:
        raise ValueError("invalid_contact_budget")
    if puncture_gap_mm is not None or reconstruct_punctures is not False or cluster_wall_mm is not None:
        from .contact_repair import validate_gap

        validate_gap(puncture_gap_mm, contact_budget_mm, reconstruct_punctures, cluster_wall_mm)
    limits = dict(source_sha256=digest(source), size_mm=size_mm, max_move_mm=max_move_mm,
                  min_wall_mm=min_wall_mm, protected_boxes_mm=protected_boxes_mm,
                  retriangulate_collinear=retriangulate_collinear)
    if improve_folds is not False:
        from .contact_repair import validate_folds

        validate_folds(improve_folds, contact_budget_mm)
        limits["improve_folds"] = True
    if mirror_punctures is not False or local_mirror_plane is not None:
        from .contact_repair import validate_mirror

        validate_mirror(mirror_punctures, cluster_wall_mm, section_plan is not None, local_mirror_plane)
        if mirror_punctures:
            limits["mirror_punctures"] = True
        else:
            limits["local_mirror_plane"] = list(local_mirror_plane)
    if section_plan is not None:
        from .section_guide import load_sections

        if cluster_wall_mm is None:
            raise ValueError("section_requires_cluster_wall")
        limits["section_plan"] = load_sections(section_plan, limits["source_sha256"], size_mm)
    if orient_isolated is True:
        limits["orient_isolated"] = True
    if contact_budget_mm is not None:
        limits["contact_budget_mm"] = contact_budget_mm
    if puncture_gap_mm is not None:
        limits["puncture_gap_mm"] = puncture_gap_mm
    if reconstruct_punctures:
        limits["reconstruct_punctures"] = True
    if cluster_wall_mm is not None:
        limits["cluster_wall_mm"] = cluster_wall_mm
    mesh, removed = load_surface(source, size_mm)
    rows = scan_surfaces(mesh)
    del mesh
    out.mkdir(parents=True, exist_ok=False)
    report = dict(source=source.name, **limits, collapsed_faces_removed=removed,
                  candidates=[], requested=repair, exported=False, ready_for_production=False)
    for i, row in enumerate(rows, 1):
        name = f"plan_{i:02d}.json"
        spec = dict(limits, **row["guide"])
        (out/name).write_text(json.dumps(spec, indent=2, allow_nan=False), encoding="utf8")
        report["candidates"].append(dict(plan=name, area_mm2=row["area_mm2"],
                                         plane_rms_mm=row["plane_rms_mm"]))
    if not rows:
        report["reason"] = "no_supported_window"
    elif repair > len(rows):
        report["reason"] = "insufficient_candidates"
    elif repair:
        from .freeform_tool import run as optimize

        plan = out/"plan_01.json"
        if repair > 1:
            plan = out/"group.json"
            group = dict(limits, patches=[r["guide"] for r in rows[:repair]])
            plan.write_text(json.dumps(group, indent=2, allow_nan=False), encoding="utf8")
        result = optimize(source, plan, out/"result")
        report["exported"] = result["passed"]
        if not report["exported"]:
            report["reason"] = result["reason"]
    (out/"review.json").write_text(json.dumps(report, indent=2, allow_nan=False), encoding="utf8")
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--size-mm", required=True, type=float)
    parser.add_argument("--max-move-mm", required=True, type=float)
    parser.add_argument("--min-wall-mm", default=0., type=float)
    parser.add_argument("--contact-budget-mm", type=float,
                        help="check self-intersections, 0 to reject, positive to unfold isolated slivers")
    parser.add_argument("--improve-folds", action="store_true",
                        help="improve the worst triangle in each isolated fold within budget")
    parser.add_argument("--puncture-gap-mm", type=float,
                        help="opt in to single-tip puncture repair with this local minimum clearance")
    parser.add_argument("--reconstruct-punctures", action="store_true",
                        help="estimate tip height from two intact rings, requires --puncture-gap-mm")
    parser.add_argument("--cluster-wall-mm", type=float,
                        help="also reconstruct adjacent punctures with this local wall minimum")
    parser.add_argument("--section-plan", type=Path, help="registered section JSON for all puncture clusters")
    parser.add_argument("--mirror-punctures", action="store_true",
                        help="use a verified bilateral counterpart for adjacent punctures")
    parser.add_argument("--local-mirror-plane", type=float, nargs=4, metavar=("NX", "NY", "NZ", "D"),
                        help="local symmetry plane, unit normal dot centred position = D in mm")
    parser.add_argument("--protected-box", type=float, nargs=6, action="append", default=[],
                        help="centred minimum XYZ, maximum XYZ in mm, repeatable")
    parser.add_argument("--retriangulate-collinear", action="store_true")
    parser.add_argument("--orient-isolated", action="store_true",
                        help="reverse only isolated triangles with three inconsistent edges")
    parser.add_argument("--repair", type=int, default=0, metavar="N",
                        help="try the largest N windows as one product, default only writes plans")
    args = vars(parser.parse_args())
    boxes = args.pop("protected_box")
    result = run(**args, protected_boxes_mm=[[b[:3], b[3:]] for b in boxes])
    print(json.dumps(result, indent=2))
    raise SystemExit(int(bool(result["requested"]) and not result["exported"]))
