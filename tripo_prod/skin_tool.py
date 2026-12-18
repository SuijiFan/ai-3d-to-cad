"""Fit one reviewed panel on a Tripo GLB/STL and return it to the complete mesh."""
import argparse
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import trimesh
from scipy.ndimage import map_coordinates

from .exterior_audit import _depth, _locator
from .panel_step import export_panel
from .patch_tool import _topology, digest, load_surface
from .skin_fit import basis, fit_skin, greville, ripple_rms


def frame_of(spec):
    c, u, n = (np.asarray(spec[key], dtype=float)
               for key in ("center_mm", "u_axis", "normal"))
    if (any(a.shape != (3,) for a in (c, u, n)) or not np.isfinite([c, u, n]).all()
            or np.linalg.norm(n) < 1e-8):
        raise ValueError("invalid_panel_frame")
    n = n/np.linalg.norm(n)
    u = u - n*(n @ u)
    if np.linalg.norm(u) < 1e-8:
        raise ValueError("invalid_panel_frame")
    u /= np.linalg.norm(u)
    return c, np.stack((u, np.cross(n, u), n), axis=1)


def _sample(points, faces, grid):
    mesh = trimesh.Trimesh(points, faces, process=False)
    z = _depth(_locator(mesh), 2, grid, mesh.bounds[1, 2]+1., mesh.bounds[0, 2]-1.)
    if not np.isfinite(z).all():
        raise ValueError("incomplete_projection")
    return z


def _slivers(edges, cross, projected=None):
    longest2 = np.max(np.sum(edges**2, axis=2), axis=1)
    area = cross[:,2] if projected is None else projected
    return area < np.maximum(.008*longest2, .18*np.linalg.norm(cross, axis=1))


def _align(points, tri, locked):
    # Restore orientation in the chart by nudging the middle point of a
    # projected sliver across its longest free edge. The outer ring is immutable.
    for _ in range(8):
        t = points[tri]
        edges = np.roll(t, -1, axis=1)-t
        lengths = np.sum(edges**2, axis=2)
        cross = np.cross(edges[:,0],edges[:,1])
        bad = _slivers(edges, cross)
        if not bad.any():
            break
        if np.linalg.norm(cross[bad],axis=1).sum() > .001*cross[:,2].sum():
            raise ValueError("not_a_height_chart")
        for f,lens in zip(tri[bad], lengths[bad]):
            lens[np.roll(locked[f], -2)] = -1.
            a, b, c = np.roll(f, -int(lens.argmax()))
            if locked[c]:
                continue
            v = points[b,:2]-points[a,:2]
            if v@v < 1e-14:
                raise ValueError("collapsed_edge")
            side = np.array([-v[1],v[0]])
            side /= np.linalg.norm(side)
            signed = (points[c,:2]-points[a,:2]) @ side
            fraction = (points[c,:2]-points[a,:2]) @ v/(v@v)
            sag = points[c,2] - points[a,2] - (points[b,2]-points[a,2])*fraction
            target = max(.022*np.linalg.norm(v), .34*abs(sag))
            if signed < target:
                points[c,:2] += (target-signed)*side


def _displacements(points, faces, size, raw, coeff, ku, kv, budget, *, protected=None):
    uv = points[:, :2]/size + .5
    inside = ((uv > 0) & (uv < 1)).all(axis=1)
    if protected is not None:
        inside &= ~protected
    ids = np.flatnonzero(inside)
    # Select only the first visible layer. A nearby return or a partly hidden
    # triangle requires a different chart, not a through-wall deformation.
    ref = map_coordinates(raw, (uv[ids]*(np.array(raw.shape)-1)).T, order=1, mode="nearest")
    dist = np.abs(points[ids, 2]-ref)
    tol = .35*max(size/(np.array(raw.shape)-1))
    if np.any((dist > tol) & (dist <= tol+budget)):
        raise ValueError("ambiguous_sheet")
    ids = ids[dist <= tol]
    if len(ids) < 64:
        raise ValueError("sparse_surface")
    visible = np.zeros(len(points), bool)
    visible[ids] = True
    selected = faces[visible[faces].any(axis=1)]
    if (inside[selected] & ~visible[selected]).any():
        raise ValueError("occlusion_in_chart")

    # Anchor every triangle straddling a boundary. The quintic transition also
    # has zero first and second derivatives at either end.
    anchor = np.zeros(len(points), bool)
    anchor[selected[~visible[selected].all(axis=1)]] = True
    inner = selected[~anchor[selected].all(axis=1)]
    fixed = points.copy()
    _align(fixed, inner, anchor)
    pair = fixed[ids, :2]/size + .5
    if (pair <= 0).any() or (pair >= 1).any():
        raise ValueError("escaped_panel")
    t = np.clip(np.minimum(pair, 1-pair)/.12, 0., 1.)
    weights = np.prod(t**3*(10-15*t+6*t*t), axis=1)
    weights[anchor[ids]] = 0.
    if np.sum(weights == 1.) < 32:
        raise ValueError("insufficient_interior")
    for batch in np.array_split(np.arange(len(ids)), 1+len(ids)//32768):
        x, y = pair[batch].T
        if ku is not None:
            heights = np.sum((basis(x, ku) @ coeff)*basis(y, kv), axis=1)
        else:
            # A discontinuous feature field has no shared spline knot vector.
            heights = map_coordinates(coeff, (pair[batch]*(np.array(raw.shape)-1)).T,
                                      order=1, mode="nearest")
        diff = heights-points[ids[batch], 2]
        if np.abs(diff).max() > budget:
            raise ValueError("vertex_displacement_budget")
        fixed[ids[batch], 2] += diff*weights[batch]

    delta = fixed-points
    shift = np.linalg.norm(delta[ids], axis=1)
    if shift.max() > budget:
        raise ValueError("total_displacement_budget")

    def normals(vertices):
        a,b,c = vertices[inner].transpose(1,0,2)
        return np.cross(b-a, c-a)

    before, after = normals(points), normals(fixed)
    raw_tri = points[inner]
    sliver = _slivers(np.roll(raw_tri, -1, axis=1)-raw_tri, before)
    reversed_normal = np.sum(before*after, axis=1) <= 0
    if np.any(after[:,2] <= 0) or np.any(reversed_normal & ~sliver):
        raise ValueError("fold_or_flip")
    return delta, visible & ~anchor, dict(visible_vertices=len(ids), locked_perimeter_vertices=int(anchor[ids].sum()),
                       locked_triangles=int(np.sum(~visible[selected].all(axis=1))),
                       reversed_before=int(np.sum(before[:,2] <= 0)), reversed_after=0,
                       slivers_reoriented_over_90_deg=int(np.sum(reversed_normal & sliver)),
                       adjusted_xy=int(np.count_nonzero(np.any(delta[ids,:2], axis=1))),
                       moved_vertices=int(np.count_nonzero(shift)), max_move_mm=float(shift.max()))


def _grid(size, step, offset=False):
    result = []
    for length in size:
        count = max(64, int(np.ceil(length/step)))
        grid = np.linspace(-length/2, length/2, count+1)
        result.append((grid[1:] + grid[:-1])*.5 if offset else grid)
    return result


def _review(before, after, size, budget):
    pitch = size/np.array(before.shape)
    sigma = min(1.5, size.min()/24)
    a, b = [ripple_rms(g, pitch, sigma) for g in (before, after)]
    diff = abs(before-after)
    if not np.isfinite([a, b]).all() or b > a + 1e-6 or diff.max() > budget:
        raise ValueError("exported_mesh_failed_fidelity_or_ripple")
    border = np.r_[diff[0], diff[-1], diff[1:-1,0], diff[1:-1,-1]]
    return dict(grid=list(before.shape), pitch_mm=pitch.tolist(), scale_mm=float(sigma),
                first_row_max_mm=float(border.max()),
                ripple_before_mm=a, ripple_after_mm=b, max_change_mm=float(diff.max()),
                change_p95_mm=float(np.percentile(diff, 95)))


def _check_export(path, mesh, moved, rotation, editable, normal, radial_center=None):
    # Check every binary STL vertex against its intended float32 coordinates.
    # An unchanged vertex must also match the original after the same rounding.
    record = np.dtype([("normal", "<3f4"), ("v", "<9f4"), ("attr", "<u2")])
    data = np.memmap(path, dtype=record, mode="r", offset=84)
    if len(data) != len(mesh.faces):
        raise ValueError("export_triangle_count")
    for i in range(0, len(data), 32768):
        f = mesh.faces[i:i+32768]
        tri = data["v"][i:i+32768].reshape(-1, 3, 3)
        if not np.array_equal(tri, moved[f].astype(np.float32)):
            raise ValueError("export_coordinate_mismatch")
        movable = editable[f]
        original = (mesh.vertices[f[~movable]] @ rotation.T).astype(np.float32)
        if not np.array_equal(original, tri[~movable]):
            raise ValueError("export_changed_protected_vertex")
        a,b,c = tri[movable.any(axis=1)].astype(float).transpose(1,0,2)
        direction = normal if normal.ndim == 1 else normal[i:i+len(f)][movable.any(axis=1)]
        if radial_center is not None:
            offset = (a+b+c)/3 - radial_center
            direction = offset - (offset @ normal)[:, None]*normal
        if np.any(np.sum(np.cross(b-a, c-a)*direction, axis=1) <= 0):
            raise ValueError("export_reversed_projection")


def _fit_panel(mesh, center, frame, size, budget):
    if not np.isfinite(size).all() or np.any(size <= 0) or size.max() > 1.01*mesh.scale:
        raise ValueError("invalid_panel_dimensions")
    local = (mesh.vertices-center) @ frame
    step = max(.35, size.max()/640)
    raw = _sample(local, mesh.faces, _grid(size, step))
    if abs(raw[raw.shape[0]//2, raw.shape[1]//2]) > size.min()*.25:
        raise ValueError("center_not_on_visible_side")
    coeff, ku, kv, fitting = fit_skin(raw, *size, budget)
    delta, editable, motion = _displacements(local, mesh.faces, size, raw, coeff, ku, kv, budget)
    u, v = np.meshgrid((greville(ku)-.5)*size[0], (greville(kv)-.5)*size[1], indexing="ij")
    poles = np.stack([u, v, coeff], axis=2) @ frame.T + center
    return delta, editable, (poles, ku, kv), dict(fit=fitting, motion=motion)


def _export_product(source, mesh, frame, delta, editable, work, topology, *,
                    radial_center=None, face_directions=None):
    # Work in the same physical frame for the patch, the coupon and the product.
    rotation = np.eye(3)
    if source.suffix.lower() in (".glb", ".gltf"):
        rotation = np.array([[1.,0.,0.],[0.,0.,-1.],[0.,1.,0.]])
    normal = rotation @ frame[:,2] if face_directions is None else face_directions @ rotation.T
    moved = (mesh.vertices + delta @ frame.T) @ rotation.T
    product = trimesh.Trimesh(moved, mesh.faces, process=False)
    path = work/"product.stl"
    product.export(path)
    origin = None if radial_center is None else rotation @ radial_center
    _check_export(path, mesh, moved, rotation, editable, normal, origin)
    del product
    other = trimesh.load_mesh(path)
    if _topology(other) != topology:
        raise ValueError("export_changed_topology")
    return other, rotation


def _review_panel(mesh, other, rotation, center, frame, size, budget):
    check_grid = _grid(size, max(.35, size.max()/640), offset=True)
    before = _sample((mesh.vertices-center) @ frame, mesh.faces, check_grid)
    after = _sample((other.vertices @ rotation-center) @ frame, other.faces, check_grid)
    review = _review(before, after, size, budget)
    return review, dict(before=before, after=after, u=check_grid[0], v=check_grid[1])


def _build(source, mesh, spec, work):
    center, frame = frame_of(spec)
    size = np.array([spec["width_mm"], spec["height_mm"]], dtype=float)
    budget = spec["max_move_mm"]
    topology = _topology(mesh)
    if not topology["closed_volume"]:
        raise ValueError("input_not_closed")
    delta, editable, (poles, ku, kv), stats = _fit_panel(mesh, center, frame, size, budget)
    other, rotation = _export_product(source, mesh, frame, delta, editable, work, topology)
    review, fields = _review_panel(mesh, other, rotation, center, frame, size, budget)
    cad = export_panel(work, poles @ rotation.T, ku, kv, spec["thickness_mm"], normal=rotation @ frame[:,2])
    (work/"parts").mkdir()
    (work/"coupon.stl").rename(work/"parts/coupon.stl")
    np.savez_compressed(work/"fields.npz", **fields)
    return dict(topology=topology, **stats, review=review,
                rotation_to_output=rotation.tolist(), panel=cad["panel"], coupon=cad["coupon"])


def _run(source, plan, out, build):
    spec = plan if isinstance(plan, dict) else json.loads(plan.read_bytes())
    if digest(source) != spec["source_sha256"]:
        raise ValueError("plan_source_mismatch")
    mesh, removed = load_surface(source, spec["size_mm"])
    out.mkdir(parents=True, exist_ok=False)
    report = dict(source=source.name, plan=spec, collapsed_faces_removed=removed,
                  passed=False, ready_for_production=False)
    # Do not leave a plausible-looking manufacturing file after a failed check.
    with TemporaryDirectory(dir=out) as temp:
        work = Path(temp)
        try:
            detail = build(source, mesh, spec, work)
        except ValueError as exc:
            report["reason"] = str(exc)
        else:
            for path in work.iterdir():
                path.rename(out/path.name)
            report.update(detail, passed=True)
    report["sha256"] = {p.relative_to(out).as_posix(): digest(p) for p in out.rglob("*") if p.is_file()}
    (out/"audit.json").write_text(json.dumps(report, indent=2, allow_nan=False), encoding="utf8")
    return report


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
