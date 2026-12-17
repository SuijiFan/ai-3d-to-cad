"""Rebuild reviewed circumferential bands on a calibrated GLB or STL."""

import argparse
import json
from pathlib import Path

import numpy as np
import trimesh
import vtk
from scipy.ndimage import gaussian_filter, map_coordinates

from .band_fit import fit_band
from .band_proof import export_proof
from .band_step import export_band
from .exterior_audit import _locator
from .patch_tool import _topology
from .skin_fit import basis
from .skin_tool import _align, _export_product, _run, _slivers, frame_of


def _radii(tree, angles, heights, reach, *, cells=None):
    """Measure the outside first hit from a cylindrical grid, axis +Z."""
    t, point, uvw = vtk.reference(0.), [0.]*3, [0.]*3
    sub, cell, obj = vtk.reference(0), vtk.reference(0), vtk.vtkGenericCell()
    result = np.empty((len(angles), len(heights)))
    hit = tree.IntersectWithLine
    for i, a in enumerate(angles):
        start = [reach*np.cos(a), reach*np.sin(a), 0.]
        end = [0., 0., 0.]
        for j, h in enumerate(heights):
            start[2] = end[2] = h
            if not hit(start, end, 1e-8, t, point, uvw, sub, cell, obj):
                raise ValueError("incomplete_band")
            result[i,j] = reach*(1-float(t))
            if cells is not None:
                cells[i,j] = int(cell)
    return result


def _apply(points, faces, height, raw, budget, *, spline=None, protected=None, field=None):
    n, m = raw.shape
    radius = np.linalg.norm(points[:,:2], axis=1)
    angle = np.arctan2(points[:,1], points[:,0])
    axial = points[:,2]/height
    inside = (axial > 0.) & (axial < 1.)
    if protected is not None:
        inside &= ~protected
    ids = np.flatnonzero(inside)
    ref = map_coordinates(raw, [angle[ids]*n/(2*np.pi), axial[ids]*(m-1)],
                          order=1, mode="grid-wrap")
    pitch = max(2*np.pi*np.median(raw)/n, height/(m-1))
    dist = abs(radius[ids]-ref)
    if np.any((dist > .35*pitch) & (dist <= .35*pitch+budget)):
        raise ValueError("ambiguous_sheet")
    visible = np.zeros(len(points), bool)
    visible[ids[dist <= .35*pitch]] = True
    selected = faces[visible[faces].any(axis=1)]
    if (inside[selected] & ~visible[selected]).any():
        raise ValueError("occlusion_in_band")
    locked = ~visible
    locked[selected[~visible[selected].all(axis=1)]] = True
    ids = np.flatnonzero(~locked)
    inner = selected[~locked[selected].all(axis=1)]
    if len(ids) < 64 or len(inner) < 64:
        raise ValueError("sparse_band")

    # Put the angular branch cut opposite each half while repairing slivers.
    # Both halves use the same vertex array, including their shared edges.
    scale = np.median(raw)
    chart = np.column_stack([angle*scale, points[:,2], radius])
    halves = points[inner[:,0],0] < 0
    for side in (False, True):
        tri = inner[halves == side]
        if len(tri) == 0:
            raise ValueError("incomplete_half")
        if side:
            chart[:,0] %= 2*np.pi*scale
        if np.ptp(chart[tri,0], axis=1).max() > np.pi*scale/2:
            raise ValueError("invalid_angular_span")
        _align(chart, tri, locked)

    quarter = (chart[ids,0]*(2/(np.pi*scale))) % 4.
    quarter[quarter == 4.] = 0.
    v = chart[ids,1]/height
    if np.any((v <= 0) | (v >= 1)):
        raise ValueError("escaped_band")
    w = np.clip(np.minimum(v, 1-v)/.12, 0., 1.)
    w = w**3*(10 - 15*w + 6*w*w)
    delta = np.zeros_like(points)
    # Keep the full in-plane sliver correction even where fairing fades out.
    theta = quarter*np.pi/2
    aligned = np.column_stack([radius[ids]*np.cos(theta), radius[ids]*np.sin(theta), chart[ids,1]])
    if field is not None:
        r = map_coordinates(field, [quarter*(n/4), v*(m-1)], order=1, mode="grid-wrap")
        target = np.column_stack([r*np.cos(theta), r*np.sin(theta), chart[ids,1]])
    else:
        panels, ku, kv = spline
        target = np.empty((len(ids), 3))
        for i, net in enumerate(panels):
            mask = (quarter >= i) & (quarter < i+1)
            a, b = basis(quarter[mask]-i, ku), basis(v[mask], kv)
            target[mask] = np.einsum("ki,ijc,kj->kc", a, net, b, optimize=True)
    delta[ids] = aligned-points[ids] + (target-aligned)*w[:,None]
    shift = np.linalg.norm(delta[ids], axis=1)
    if shift.max() > budget:
        raise ValueError("vertex_displacement_budget")

    t = points[inner]
    edges = np.roll(t,-1,axis=1)-t
    before = np.cross(edges[:,0], edges[:,1])
    a,b,c = (t+delta[inner]).transpose(1,0,2)
    after = np.cross(b-a,c-a)
    radial = t.mean(axis=1)
    radial[:,2] = 0.
    radial /= np.linalg.norm(radial, axis=1)[:,None]
    projected = np.sum(radial*before, axis=1)
    sliver = _slivers(edges, before, projected)
    if np.any((np.sum(before*after, axis=1) <= 0) & ~sliver):
        raise ValueError("fold_or_flip")
    return delta, ~locked, dict(moved_vertices=int(np.count_nonzero(shift)),
                               locked_vertices=int(locked.sum()), max_move_mm=float(shift.max()),
                               reversed_before=int((projected <= 0).sum()), reversed_after=0)


def _review(before, after, height, budget):
    n, m = before.shape
    pitch = np.array([2*np.pi*np.median(before)/n, height/m])
    scale = min(1.5, height/24)
    crop = int(np.ceil(6*scale/pitch[1]))

    def ripple(r):
        def smooth(s):
            return gaussian_filter(r, s/pitch, mode=("wrap", "reflect"))
        d = r - (4*smooth(scale)-smooth(2*scale))/3
        d = d[:,crop:-crop]**2
        width = min(n//8, max(1, round(3.5/pitch[0])))
        joints = np.roll(d, width, axis=0).reshape(4, n//4, -1)[:,:2*width]
        return float(np.sqrt(d.mean())), np.sqrt(joints.mean(axis=(1,2)))

    a, sa = ripple(before)
    b, sb = ripple(after)
    diff = abs(before-after)
    if not np.isfinite([a,b,*sa,*sb]).all() or b > a+1e-6 or np.any(sb > sa+1e-6):
        raise ValueError("exported_band_ripple")
    if diff.max() > budget:
        raise ValueError("exported_band_displacement")
    return dict(pitch_mm=pitch.tolist(), scale_mm=scale, ripple_before_mm=a, ripple_after_mm=b,
                seam_before_mm=sa.tolist(), seam_after_mm=sb.tolist(),
                max_change_mm=float(diff.max()), edge_change_mm=float(diff[:,[0,-1]].max()))


def _setup(mesh, spec):
    center, frame = frame_of(spec)
    budget = float(spec["max_move_mm"])
    spans = np.asarray(spec["bands_mm"], float)
    if (spans.ndim != 2 or spans.shape[1] != 2 or not len(spans) or not np.isfinite(spans).all()
            or np.any(np.diff(spans.ravel()) <= 0) or spans[-1,1]-spans[0,0] > mesh.scale
            or not np.isfinite(budget) or budget <= 0):
        raise ValueError("invalid_band_dimensions")
    topology = _topology(mesh)
    if not topology["closed_volume"]:
        raise ValueError("input_not_closed")
    return center, frame, budget, spans, topology


def _sampling(local, faces):
    reach = float(np.linalg.norm(local[:,:2], axis=1).max()+1)
    tree = _locator(trimesh.Trimesh(local, faces, process=False))
    n = 4*int(np.clip(np.ceil(2*np.pi*reach/.35/4), 40, 480))
    theta = np.arange(n)*(2*np.pi/n)
    return tree, reach, theta


def _build(source, mesh, spec, work):
    center, frame, budget, spans, topology = _setup(mesh, spec)
    local = (mesh.vertices-center) @ frame
    tree, reach, theta = _sampling(local, mesh.faces)
    n = len(theta)
    delta = np.zeros_like(local)
    editable = np.zeros(len(local), bool)
    fits = []
    for lo, hi in spans:
        height = float(hi-lo)
        m = int(np.clip(np.ceil(height/.35), 64, 480))
        z = np.linspace(lo, hi, m+1)
        raw = _radii(tree, theta, z, reach)
        panels, ku, kv, fit = fit_band(raw, height, budget)
        shift, active, motion = _apply(local-[0,0,lo], mesh.faces, height, raw, budget,
                                       spline=(panels, ku, kv))
        delta += shift
        editable |= active
        fits.append((z, panels, ku, kv, fit, motion))
    other, rotation = _export_product(source, mesh, frame, delta, editable, work, topology,
                                      radial_center=center)
    after_tree = _locator(trimesh.Trimesh((other.vertices @ rotation-center) @ frame,
                                         other.faces, process=False))
    results = []
    (work/"parts").mkdir()
    for i, (z, panels, ku, kv, fit, motion) in enumerate(fits, 1):
        folder = work/f"band_{i:02d}"
        check = (theta+np.pi/n, (z[1:]+z[:-1])/2, reach)
        before, after = [_radii(t, *check) for t in (tree, after_tree)]
        review = _review(before, after, z[-1]-z[0], budget)
        world = ((np.array(panels)+[0,0,z[0]]) @ frame.T+center) @ rotation.T
        cad = export_band(folder, world, ku, kv)
        proof = export_proof(folder, panels, ku, kv)
        (folder/"parts/proof.stl").rename(work/"parts"/f"proof_{i:02d}.stl")
        (folder/"parts").rmdir()
        np.savez_compressed(folder/"fields.npz", before=before, after=after, theta=check[0], z=check[1])
        controls = dict(poles=world.tolist(), knots_u=ku.tolist(), knots_v=kv.tolist())
        (folder/"controls.json").write_text(json.dumps(controls, allow_nan=False), encoding="utf8")
        results.append(dict(folder=folder.name, fit=fit, motion=motion, review=review, band=cad, proof=proof))
    return dict(topology=topology, bands=results, protected_vertices_checked=int((~editable).sum()),
                protected_triangles_checked=int((~editable[mesh.faces].any(axis=1)).sum()),
                rotation_to_output=rotation.tolist())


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
