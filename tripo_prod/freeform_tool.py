"""Fair a curved graph over its local tangent plane and audit the reloaded STL."""
import argparse
import json
from pathlib import Path

import numpy as np
import trimesh
import vtk
from scipy import ndimage as ndi
from scipy.signal import savgol_filter

from .exterior_audit import _locator
from .feature_fit import _distance, residual
from .multiview_tool import _keepout, _pin, _project
from .patch_tool import _topology
from .skin_tool import _displacements, _export_product, _grid, _run, _slivers, frame_of


def _smooth(field, pitch, radius):
    # Tensor-product cubic regression preserves slopes, saddles and cubic
    # changes of curvature. All filter lengths are specified in millimetres.
    for axis, step in enumerate(pitch):
        width = 2*max(2, round(radius/step))+1
        field = savgol_filter(field, width, 3, axis=axis)
    return field


def _target(raw, pitch, local, size):
    if not np.isfinite(raw).all():
        raise ValueError("incomplete_projection")
    fine = _smooth(raw, pitch, .7)
    smooth = _smooth(raw, pitch, 2.2)
    seeds = (abs(raw-fine) > .035) | (abs(raw-smooth) > .075)
    seeds |= np.hypot(*np.gradient(raw, *pitch)) > 1.15

    # Check the unsampled vertices as well: a lip or groove can fall between
    # two rays. Only consider discrepancies in the first sheet's tolerance.
    uv = local[:, :2]/size+.5
    in_window = ((uv > 0) & (uv < 1)).all(axis=1)
    coords = uv[in_window]*(np.array(raw.shape)-1)
    error = abs(local[in_window, 2]-ndi.map_coordinates(raw, coords.T, order=1))
    gap = (error > .025) & (error <= .35*max(pitch))
    seeds[tuple(np.rint(coords[gap]).astype(int).T)] = True
    distance = _distance(seeds, pitch, periodic=False)
    locked = distance <= 1.
    # Keep the full square regression stencil clear of fixed features.
    t = np.clip((distance-1.)/2.3, 0., 1.)
    weight = t**3*(10-15*t+6*t*t)
    near = np.where(distance > 1., fine, raw)
    return near+weight*(smooth-near), locked


def _rays(points, faces, grid, touched):
    """First and next material crossing, measured from outside the whole part."""
    tree = _locator(trimesh.Trimesh(points, faces, process=False))
    top, bottom = points[:, 2].max()+1., points[:, 2].min()-1.
    front = np.full(tuple(map(len, grid)), np.nan)
    back = np.full_like(front, np.nan)
    cells = np.full(front.shape, -1, dtype=int)
    t, p, uvw = vtk.reference(0.), [0.]*3, [0.]*3
    sub, cell, obj = vtk.reference(0), vtk.reference(0), vtk.vtkGenericCell()
    hit = tree.IntersectWithLine
    # A thin fold may fall entirely between two verification rays.
    for x, y, z in points[faces[touched]].mean(axis=1):
        if (not hit([x, y, top], [x, y, bottom], 1e-8, t, p, uvw, sub, cell, obj)
                or abs(p[2]-z) > 1e-5):
            raise ValueError("occluded_triangle")
    for i, x in enumerate(grid[0]):
        for j, y in enumerate(grid[1]):
            end = [x, y, bottom]
            if not hit([x, y, top], end, 1e-8, t, p, uvw, sub, cell, obj):
                continue
            front[i, j], cells[i, j] = p[2], int(cell)
            if hit([x, y, p[2]-1e-5], end, 1e-8, t, p, uvw, sub, cell, obj):
                back[i, j] = p[2]
    return front, back, cells


def _folds(local, faces, raw, size):
    # Freeze folds and near-tangent slivers before fitting. A sub-pixel
    # projected width makes the side of the sheet ambiguous even when the
    # projected triangle happens to have positive signed area.
    uv = local[:, :2]/size+.5
    ids = np.flatnonzero(((uv >= 0) & (uv <= 1)).all(axis=1))
    shape = np.array(raw.shape)-1
    depth = ndi.map_coordinates(raw, (uv[ids]*shape).T, order=1, mode="nearest")
    near = np.zeros(len(local), bool)
    near[ids] = abs(depth-local[ids, 2]) <= max(size/shape)
    tri = faces[near[faces].any(axis=1)]
    points = local[tri]
    edges = np.roll(points, -1, axis=1)-points
    unsafe = _slivers(edges, np.cross(edges[:, 0], edges[:, 1]))
    fixed = np.zeros(len(local), bool)
    fixed[tri[unsafe]] = True
    return fixed[faces].any(axis=1)


def _contact_change(original, baseline, budget, minimum):
    # Contact repair can affect either side of a shell. Keep its depth
    # budget distinct from the no-back-wall-motion rule for smoothing.
    first, second, _ = original
    front, back, _ = baseline
    if (not np.isfinite([first, front]).all()
            or not np.array_equal(np.isfinite(second), np.isfinite(back))):
        raise ValueError("contact_ray_coverage")
    df, db = abs(front-first), abs(back-second)
    mask = (df > 1e-5) | (db > 1e-5)
    gap = (front-back)[mask]
    if not np.isfinite(gap).all() or (gap <= 0).any() or (gap < minimum).any():
        raise ValueError("contact_ray_wall")
    a, b = float(df[mask].max(initial=0)), float(db[mask].max(initial=0))
    if max(a, b) > budget:
        raise ValueError("contact_ray_budget")
    return dict(first_changed=int((df > 1e-5).sum()), second_changed=int((db > 1e-5).sum()),
                max_first_change_mm=a, max_second_change_mm=b,
                min_ray_wall_after_mm=float(gap.min()) if gap.size else None)


def _review(original, repaired, touched, size, budget, minimum):
    before, inner, cells = original
    after, other, _ = repaired
    if not np.isfinite([before, after]).all():
        raise ValueError("incomplete_review")
    delta = after-before
    if abs(delta).max() > budget:
        raise ValueError("export_depth_budget")
    wall = touched[cells] | (abs(delta) > 1e-5)
    if not wall.any() or not np.isfinite([inner[wall], other[wall]]).all():
        raise ValueError("missing_inner_surface")
    if abs(inner-other)[wall].max() > 1e-5:
        raise ValueError("changed_inner_surface")
    thickness = float((after-other)[wall].min())
    if thickness <= 0 or thickness < minimum:
        raise ValueError("wall_below_minimum")

    pitch = size/np.array(before.shape)
    drift = float(abs(ndi.gaussian_filter(delta, 2./pitch)).max())
    if drift > min(.025, .25*budget):
        raise ValueError("shape_drift")
    # Measure every offset-grid sample including locked features and borders.
    a, b = [residual(d, pitch, .5, periodic=False) for d in (before, after)]
    u, v = np.array(a.shape)//2
    regions = {}
    for key, mask in zip(("sw", "se", "nw", "ne"),
                         (np.s_[:u, :v], np.s_[u:, :v], np.s_[:u, v:], np.s_[u:, v:])):
        x, y = [float(np.sqrt(np.mean(d[mask]**2))) for d in (a, b)]
        if x < .0001 or y >= x:
            raise ValueError(f"no_ripple_improvement:{key}")
        regions[key] = dict(samples=int(a[mask].size), before_rms_mm=x, after_rms_mm=y)
    return dict(regions=regions, pitch_mm=pitch.tolist(), wall_samples=int(wall.sum()),
                min_ray_wall_before_mm=float((before-inner)[wall].min()),
                min_ray_wall_after_mm=thickness, max_shape_drift_mm=drift,
                max_depth_change_mm=float(abs(delta).max()))


def _fit(mesh, guide, budget, keepout):
    center, frame = frame_of(guide)
    size = np.array([guide["width_mm"], guide["height_mm"]], float)
    if (not np.isfinite(size).all() or size.min() < 12 or size.max() > mesh.scale
            or not 0 < budget < size.min()/10):
        raise ValueError("invalid_freeform_limits")
    local = (mesh.vertices-center) @ frame
    step = max(.10, size.max()/640)
    grid = _grid(size, step)
    cells = np.full(tuple(map(len, grid)), -1, dtype=int)
    raw = _project(local, mesh.faces, grid, cells)
    pitch = size/(np.array(raw.shape)-1)
    target, locked = _target(raw, pitch, local, size)
    fixed, pinned = _pin(mesh.faces, local, size, cells, locked, mesh.scale, keepout)
    folds = _folds(local, mesh.faces, raw, size)
    pinned |= folds
    fixed[mesh.faces[folds]] = True
    delta, editable, motion = _displacements(local, mesh.faces, size, raw, target, None, None,
                                             budget, protected=fixed)
    motion["fold_guard_faces"] = int(folds.sum())
    touched = editable[mesh.faces].any(axis=1)
    if (touched & pinned).any() or editable[keepout].any():
        raise ValueError("changed_protected_surface")
    return center, frame, size, delta[editable] @ frame.T, editable, touched, pinned, motion


def _orient_isolated(mesh, keepout):
    # On a closed two-manifold a lone reversed triangle has three edges
    # used twice in the same direction. Never propagate edits across a seam.
    if not mesh.is_watertight:
        raise ValueError("input_not_closed")
    u, v = mesh.edges.T
    inverse = mesh.edges_unique_inverse
    conflict = np.bincount(inverse, np.sign(u-v)) != 0
    rows = np.flatnonzero(conflict[inverse].reshape(-1, 3).all(axis=1))
    incident = np.bincount(inverse.reshape(-1, 3)[rows].ravel(), minlength=len(conflict))
    if not np.array_equal(incident, conflict):
        raise ValueError("nonisolated_winding")
    faces = mesh.faces[rows]
    if keepout[faces].any():
        raise ValueError("protected_winding")
    mesh.faces[rows] = faces[:, ::-1]
    return rows.tolist()


def _build(source, mesh, spec, work):
    if "section_length_mm" in spec or any("section_length_mm" in p for p in spec.get("patches", [])):
        raise ValueError("section_strip_requires_standalone_repair")
    keepout = _keepout(mesh, spec.get("protected_boxes_mm", []))
    reoriented = []
    if spec.get("orient_isolated") is True and not mesh.is_winding_consistent:
        reoriented = _orient_isolated(mesh, keepout)
    topology = _topology(mesh)
    if not topology["closed_volume"]:
        raise ValueError("input_not_closed")
    budget = float(spec["max_move_mm"])
    minimum = float(spec.get("min_wall_mm", 0.))
    guides = spec.get("patches", [spec])
    if not np.isfinite([budget, minimum]).all() or minimum < 0 or not guides:
        raise ValueError("invalid_freeform_limits")
    owner = np.zeros(len(mesh.faces), dtype=np.int32)
    pinned = np.zeros(len(owner), bool)
    editable = np.zeros(len(mesh.vertices), bool)
    directions = np.zeros((len(owner), 3))
    delta = np.zeros_like(mesh.vertices)
    fits = []
    for i, guide in enumerate(guides, 1):
        if "patches" in spec and any(k in guide for k in (
                "max_move_mm", "min_wall_mm", "protected_boxes_mm", "retriangulate_collinear",
                "size_mm", "source_sha256", "orient_isolated", "contact_budget_mm", "puncture_gap_mm",
                "reconstruct_punctures", "cluster_wall_mm", "section_plan", "mirror_punctures",
                "local_mirror_plane", "improve_folds")):
            raise ValueError("patch_limits_must_be_shared")
        center, frame, size, shift, active, touched, locked, motion = _fit(mesh, guide, budget, keepout)
        if owner[touched | locked].any() or pinned[touched].any():
            raise ValueError("overlapping_patches")
        pinned |= locked
        editable |= active
        delta[active] = shift
        owner[touched] = i
        directions[touched] = frame[:, 2]
        fits.append((center, frame, size, motion))

    changes = []
    if spec.get("retriangulate_collinear") is True:
        from .collinear import retriangulate

        fixed = keepout | editable
        fixed[mesh.faces[pinned]] = True
        changes = retriangulate(mesh, fixed)
    contacts = {}
    reconstruct = spec.get("reconstruct_punctures", False)
    cluster_wall = spec.get("cluster_wall_mm")
    mirror = spec.get("mirror_punctures", False)
    plane = spec.get("local_mirror_plane")
    improve = spec.get("improve_folds", False)
    sections = ()
    if "section_plan" in spec:
        from .section_guide import load_sections

        if cluster_wall is None:
            raise ValueError("section_requires_cluster_wall")
        sections = load_sections(spec["section_plan"], spec["source_sha256"], spec["size_mm"])["sections"]
    if "contact_budget_mm" not in spec and (
            "puncture_gap_mm" in spec or reconstruct is not False or cluster_wall is not None
            or mirror is not False or plane is not None or improve is not False):
        raise ValueError("invalid_puncture_gap")
    if "contact_budget_mm" in spec:
        from .contact_repair import checked_export, validate_gap

        limit = float(spec["contact_budget_mm"])
        if not 0 <= limit <= budget:
            raise ValueError("invalid_contact_budget")
        if cluster_wall is not None:
            validate_gap(spec.get("puncture_gap_mm"), limit, reconstruct, cluster_wall)
            cluster_wall = max(cluster_wall, minimum)
        other, rotation, audit = checked_export(source, mesh, work, topology, delta, editable,
                                                directions, spec.get("protected_boxes_mm", []), limit,
                                                spec.get("puncture_gap_mm"), reconstruct, cluster_wall, sections,
                                                mirror, plane, improve)
        contacts["contacts"] = audit
        for edit in audit["edits"]:
            owner[edit["affected_faces"]] = -1
    else:
        other, rotation = _export_product(source, mesh, np.eye(3), delta, editable, work, topology,
                                          face_directions=directions)
    degenerate = 0
    for start in range(0, len(other.faces), 65536):
        a, b, c = other.vertices[other.faces[start:start+65536]].transpose(1, 0, 2)
        degenerate += int((np.cross(b-a, c-a) == 0).all(axis=1).sum())
    if degenerate and spec.get("retriangulate_collinear") is True:
        raise ValueError("degenerate_export")

    patches = []
    for i, (center, frame, size, motion) in enumerate(fits, 1):
        check = _grid(size, max(.16, size.max()/480), offset=True)
        touched = owner == i
        reference = mesh.vertices.astype("f").astype(float)
        original = _rays((reference-center) @ frame, mesh.faces, check, touched)
        evidence = {}
        if contacts and audit["edits"]:
            for edit in audit["edits"]:
                reference[edit["vertex"]] = edit["after_mm"]
            baseline = _rays((reference-center) @ frame, mesh.faces, check, touched)
            motion["contact_rays"] = _contact_change(original, baseline, limit, minimum)
            evidence = dict(source=original[0], source_back=original[1], baseline_back=baseline[1])
            original = baseline
        repaired = _rays((other.vertices @ rotation-center) @ frame, other.faces, check, touched)
        review = _review(original, repaired, touched, size, budget, minimum)
        name = f"patch_{i:02d}.npz" if "patches" in spec else "fields.npz"
        np.savez_compressed(work/name, before=original[0], after=repaired[0], u=check[0], v=check[1], **evidence)
        patches.append(dict(motion=motion, review=review, field=name))
    detail = dict(patches=patches) if "patches" in spec else patches[0]
    return dict(topology=topology, rotation_to_output=rotation.tolist(), **detail, **contacts,
                protected_faces_checked=int((owner == 0).sum()-2*len(changes)),
                pinned_faces=int(pinned.sum()), box_vertices_checked=int(keepout.sum()),
                retriangulated=changes, reoriented_faces=reoriented, degenerate_export_faces=degenerate)


def run(source, plan, out):
    return _run(source, plan, out, _build)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("plan", type=Path)
    parser.add_argument("out", type=Path)
    result = run(**vars(parser.parse_args()))
    print(json.dumps(result, indent=2))
    raise SystemExit(0 if result["passed"] else 1)
