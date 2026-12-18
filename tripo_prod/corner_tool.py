"""Fair two walls and their convex round-over in one continuous coordinate system."""
import argparse
import json
from pathlib import Path

import numpy as np
import trimesh
import vtk

from .exterior_audit import _locator
from .feature_fit import _distance, _fair, residual
from .multiview_tool import _fill, _keepout, _pin
from .patch_tool import _topology
from .skin_tool import _displacements, _export_product, _grid, _run, frame_of


class _Corner:
    def __init__(self, spec, scale):
        self.center, self.frame = frame_of(dict(center_mm=spec["center_mm"],
                                                normal=spec["axis"], u_axis=spec["normal"]))
        self.radius = float(spec["radius_mm"])
        self.angle = np.deg2rad(float(spec["angle_deg"]))
        self.arc = self.radius*self.angle
        left, right, length = (float(spec[k]) for k in ("before_mm", "after_mm", "length_mm"))
        self.mid = (self.arc+right-left)/2
        self.size = np.array([left+self.arc+right, length])
        self.limit = .45*self.radius
        if (not np.isfinite([*self.size, self.radius, self.angle]).all()
                or not 0 < self.angle < np.pi or min(left, right, self.arc) < 3
                or length < 12 or self.size.max() > 2*scale):
            raise ValueError("invalid_corner_dimensions")

    def grid(self, offset=False):
        # Small radii need finer sampling across the bend to avoid erasing
        # shallow facets when interpolating the measured section back to STL.
        step = max(.06, self.size[0]/1200, min(.32, self.radius/48))
        s, = _grid(self.size[:1], step, offset)
        z, = _grid(self.size[1:], max(.32, self.size[1]/800), offset)
        return s+self.mid, z

    def profile(self, s):
        # The tangent distance extends the cylinder at both ends. Its derivative
        # matches that of the arc at s = 0 and s = arc.
        angle = np.clip(s/self.radius, 0., self.angle)
        normals = np.column_stack([np.cos(angle), np.sin(angle)])
        tangents = np.column_stack([-normals[:, 1], normals[:, 0]])
        xy = self.radius*normals + (s-self.radius*angle)[:, None]*tangents
        return xy, normals

    def unwrap(self, points):
        x, y, z = points.T
        # Put the angular discontinuity behind the part, away from both flats.
        theta = np.arctan2(y, x)
        theta[theta < self.angle/2-np.pi] += 2*np.pi
        a = np.clip(theta, 0., self.angle)
        s = self.radius*a + y*np.cos(a)-x*np.sin(a)
        h = x*np.cos(a)+y*np.sin(a)-self.radius
        return np.column_stack([s-self.mid, z, h])

    def wrap(self, chart):
        xy, normal = self.profile(chart[:, 0]+self.mid)
        return np.column_stack([xy+chart[:, 2:]*normal, chart[:, 1]])

    def cast(self, points, faces, *, review=False):
        s, z = self.grid(review)
        tree = _locator(trimesh.Trimesh(points, faces, process=False))
        reach = np.linalg.norm(np.abs(points[:, :2]).max(axis=0))+self.radius+1.
        xy, normals = self.profile(s)
        depth = np.full((len(s), len(z)), np.nan)
        cells = np.full(depth.shape, -1, dtype=np.int64)
        back = np.full_like(depth, np.nan)
        exits = np.full_like(cells, -1)
        hit = tree.IntersectWithLine
        t, p, uvw = vtk.reference(0.), [0.]*3, [0.]*3
        sub, cell, obj = vtk.reference(0), vtk.reference(0), vtk.vtkGenericCell()
        for i, (q, n) in enumerate(zip(xy, normals)):
            start = [*(q+reach*n), 0.]
            end = [*(q-reach*n), 0.]
            for j, v in enumerate(z):
                start[2] = end[2] = v
                if not hit(start, end, 1e-8, t, p, uvw, sub, cell, obj):
                    continue
                depth[i, j] = reach*(1-2*float(t))
                cells[i, j] = int(cell)
                if review:
                    inside = [p[0]-1e-5*n[0], p[1]-1e-5*n[1], v]
                    if hit(inside, end, 1e-8, t, p, uvw, sub, cell, obj):
                        back[i, j] = p[0]*n[0]+p[1]*n[1]-self.radius
                        exits[i, j] = int(cell)
        return depth, cells, back, exits


def _section(field, missing, pitch):
    # A slot spanning most of the axis would become the median profile and
    # appear as an inverse step on both plain ends. Exclude its shoulders.
    steep = missing.copy()
    steep[1:] |= abs(np.diff(field, axis=0)) > 1.8*pitch[0]
    steep[:, 1:] |= abs(np.diff(field, axis=1)) > 1.8*pitch[1]
    clean = ~steep.any(axis=0)
    if clean.mean() >= .15:
        # Use the same axial stations on both sides of the slot.
        return np.median(field[:, clean], axis=1, keepdims=True), steep
    omit = _distance(steep, pitch, periodic=False) <= 2.4
    reference = np.ma.median(np.ma.array(field, mask=omit), axis=1)
    rows = np.flatnonzero(~np.ma.getmaskarray(reference))
    if not len(rows):
        raise ValueError("no_clear_reference_section")
    return np.interp(np.arange(len(field)), rows, reference.data[rows])[:, None], steep


def _locked_cells(locked):
    return locked[1:, 1:] | locked[:-1, 1:] | locked[1:, :-1] | locked[:-1, :-1]


def _review_windows(corner, fixed):
    s, z = corner.grid(True)
    pitch = corner.size/np.array(fixed.shape)
    core = _distance(fixed, pitch, periodic=False) >= 3.5
    core &= (abs(s[:, None]-corner.mid) < .42*corner.size[0]) & (abs(z) < .38*corner.size[1])
    band = min(1.5, corner.arc/4)
    labels = np.digitize(s, [-band, band, corner.arc-band, corner.arc+band])
    windows = {}
    for i, key in enumerate(("before", "first_tangent", "arc", "second_tangent", "after")):
        mask = core & (labels[:, None] == i)
        if mask.sum() < 32:
            raise ValueError(f"insufficient_review_surface:{key}")
        windows[key] = mask
    return windows, core, s, z, pitch, band


def _review(corner, original, repaired, owners, locked, budget, minimum, *, index=1, paired=False):
    before, cells, inner, exits = original
    after, final_cells, other, final_exits = repaired
    hits = np.isfinite(before)
    if not np.array_equal(hits, np.isfinite(after)):
        raise ValueError("changed_silhouette")
    change = abs(after-before)
    if change[hits].max() > budget:
        raise ValueError("export_depth_budget")
    missing = ~hits | (abs(before) > corner.limit)
    fixed = _locked_cells(locked) | missing
    if change[fixed & hits].max(initial=0.) > 1e-5:
        raise ValueError("changed_protected_depth")
    # Include stationary samples whose first triangle belongs to the edit.
    wall = hits & ((owners[cells] == index) | (change > 1e-5))
    if not wall.any() or not np.isfinite([inner[wall], other[wall]]).all():
        raise ValueError("missing_inner_surface")
    drift = abs(inner-other)
    moved = wall & (drift > 1e-5)
    interval_change = abs((after-other)-(before-inner))
    if moved.any():
        # On a solid block the second hit can be the other designated exterior.
        # Its triangle ID may change, but both endpoints must retain ownership.
        opposite = 2 if index == 1 else 1
        if not paired or not (np.all(owners[cells[moved]] == index)
                              and np.all(owners[final_cells[moved]] == index)
                              and np.all(owners[exits[moved]] == opposite)
                              and np.all(owners[final_exits[moved]] == opposite)):
            raise ValueError("changed_inner_surface")
        if max(drift[moved].max(), interval_change[moved].max()) > budget:
            raise ValueError("opposite_wall_budget")
    wall_before = float((before-inner)[wall].min())
    wall_after = float((after-other)[wall].min())
    if wall_after <= 0 or wall_after < minimum:
        raise ValueError("wall_below_minimum")

    windows, core, s, z, pitch, band = _review_windows(corner, fixed)
    reference, _ = _section(_fill(before, missing), missing, pitch)
    errors = [residual(_fill(d, missing)-reference, pitch, 1.2, periodic=False) for d in (before, after)]
    regions = {}
    for key, mask in windows.items():
        a, b = [float(np.sqrt(np.mean(e[mask]**2))) for e in errors]
        if not np.isfinite([a, b]).all() or b >= a:
            raise ValueError(f"no_ripple_improvement:{key}")
        regions[key] = dict(samples=int(mask.sum()), before_rms_mm=a, after_rms_mm=b)
    audit = dict(regions=regions, tangent_half_width_mm=float(band), pitch_mm=pitch.tolist(),
                 ripple_scale_mm=1.2, core_fraction=float(core.mean()),
                 wall_samples=int(wall.sum()), min_ray_wall_before_mm=wall_before,
                 min_ray_wall_after_mm=wall_after, paired_exit_changes=int(moved.sum()),
                 max_exit_change_mm=float(drift[wall].max()),
                 max_interval_change_mm=float(interval_change[wall].max()),
                 max_depth_change_mm=float(change[hits].max()))
    return audit, dict(before=before, after=after, s=s, z=z, core=core, locked=fixed,
                       wall_mm=np.where(wall, after-other, np.nan))


def _profile_features(profile, step):
    # A continuous axial groove or bead is part of the median section.
    # It disappears from the residual, while interpolation can still move
    # its off-grid vertices. Protect local extrema before subtraction.
    width = max(1, round(.35/step))
    middle = profile[width:-width]
    a, b = profile[:-2*width]-middle, profile[2*width:]-middle
    peaks = np.zeros(len(profile), bool)
    peaks[width:-width] = (a*b > 0) & (np.minimum(abs(a), abs(b)) >= .06)
    return _distance(peaks, [step], periodic=False) <= .8


def _sample_field(mesh, c, budget):
    local = (mesh.vertices-c.center) @ c.frame
    raw, cells, _, _ = c.cast(local, mesh.faces)
    missing = ~np.isfinite(raw) | (abs(raw) > c.limit)
    if missing.mean() > .5:
        raise ValueError("insufficient_visible_surface")
    pitch = c.size/(np.array(raw.shape)-1)
    filled = _fill(raw, missing)
    # The guide radius defines coordinates only. Retain the measured section
    # so a slightly elliptical wall is not forced onto a circular cylinder.
    reference, steep = _section(filled, missing, pitch)
    axial = _profile_features(reference[:, 0], pitch[0])
    target, locked = _fair(filled-reference, pitch, budget, missing=steep)
    locked[axial] = True
    return local, cells, filled, target+reference, locked


def _fit(mesh, c, budget, keepout):
    local, cells, filled, target, locked = _sample_field(mesh, c, budget)
    chart = c.unwrap(local)
    fixed, pinned = _pin(mesh.faces, chart, c.size, cells, locked, c.limit, keepout)
    shift, active, motion = _displacements(chart, mesh.faces, c.size, filled, target,
                                           None, None, budget, protected=fixed)
    delta = (c.wrap(chart[active]+shift[active])-local[active]) @ c.frame.T
    motion["max_move_mm"] = float(np.linalg.norm(delta, axis=1).max())
    if motion["max_move_mm"] > budget:
        raise ValueError("corner_displacement_budget")
    touched = active[mesh.faces].any(axis=1)
    if (pinned & touched).any() or active[keepout].any():
        raise ValueError("unlocked_feature")
    _, normals = c.profile(chart[mesh.faces[touched], 0].mean(axis=1)+c.mid)
    return active, delta, touched, normals @ c.frame[:, :2].T, pinned, locked, motion


def _remove_flat_tetras(mesh, budget, keepout, *, allow_doublets=False):
    """Remove flat tetrahedra and optionally reverse pairs on one attachment edge."""
    inverse = mesh.edges_unique_inverse
    counts = np.bincount(inverse)
    if (counts[counts != 2] != 4).any():
        raise ValueError("input_not_closed")
    bad = np.flatnonzero(counts == 4)
    incidents = np.flatnonzero(counts[inverse] == 4)
    groups = incidents[np.argsort(inverse[incidents])].reshape(-1, 4)//3
    degree = np.bincount(mesh.faces.ravel())
    removed = np.zeros(len(mesh.faces), bool)
    doublets = []
    anchors = np.zeros(len(mesh.vertices), bool)
    bound = 0.
    for edge, rows in zip(mesh.edges_unique[bad], groups):
        # Every free tip must belong exclusively to this attachment.
        opposite = np.setdiff1d(mesh.faces[rows], edge)
        pair = allow_doublets and len(opposite) == 3
        tips = opposite[degree[opposite] == (2 if pair else 3)]
        if (not pair and len(opposite) != 4) or len(tips) != (1 if pair else 2):
            raise ValueError("ambiguous_attachment")
        ids = np.r_[edge, tips]
        if keepout[ids].any():
            raise ValueError("protected_attachment")
        a, b = mesh.vertices[edge]
        ab = b-a
        faces = np.flatnonzero(np.isin(mesh.faces, tips).any(axis=1))
        if removed[faces].any():
            raise ValueError("ambiguous_attachment")
        if pair:
            left, right = [np.roll(row, -row.tolist().index(tips[0])) for row in mesh.faces[faces]]
            if set(left) != set(ids) or not np.array_equal(left, right[[0, 2, 1]]):
                raise ValueError("ambiguous_attachment")
            doublets.extend(faces.tolist())
        else:
            c, d = mesh.vertices[tips]
            scale = np.linalg.norm(np.ptp(mesh.vertices[ids], axis=0))
            if abs(np.cross(ab, c-a) @ (d-a)) > 1e-12*scale**3:
                raise ValueError("nonflat_attachment")
            if (len(faces) != 4 or not np.array_equal(
                    np.sort(mesh.faces[faces].ravel()), np.repeat(np.sort(ids), 3))):
                raise ValueError("ambiguous_attachment")
        # Distance to the retained segment is convex. Bounding all four
        # vertices bounds every discarded triangle, even at an obtuse corner.
        delta = mesh.vertices[tips]-a
        t = np.clip(delta @ ab/(ab @ ab), 0., 1.)
        bound = max(bound, float(np.linalg.norm(delta-t[:, None]*ab, axis=1).max()))
        if bound > budget:
            raise ValueError("attachment_exceeds_budget")
        removed[faces] = True
        anchors[edge] = True
    mesh.update_faces(~removed)
    fixed = (anchors | keepout)[mesh.referenced_vertices]
    mesh.remove_unreferenced_vertices()
    cleanup = dict(removed_flat_tetra_faces=np.setdiff1d(np.flatnonzero(removed),
                                                       np.asarray(doublets, int)).tolist(),
                   max_removed_distance_mm=bound)
    if doublets:
        cleanup["removed_doublet_faces"] = sorted(doublets)
    return fixed, cleanup


def _build(source, mesh, spec, work):
    budget = float(spec["max_move_mm"])
    minimum = float(spec.get("min_wall_mm", 0.))
    items = spec.get("corners", [spec])
    if not items:
        raise ValueError("empty_group")
    paired = spec.get("allow_opposite_edits", False)
    if not isinstance(paired, bool) or (paired and len(items) != 2):
        raise ValueError("invalid_opposite_pair")
    keepout = _keepout(mesh, spec.get("protected_boxes_mm", []))
    box_vertices = int(keepout.sum())
    cleanup = {}
    if spec.get("remove_flat_tetrahedra") is True and not mesh.is_watertight:
        keepout, cleanup = _remove_flat_tetras(mesh, budget, keepout)
    topology = _topology(mesh)
    if not topology["closed_volume"]:
        raise ValueError("input_not_closed")
    delta = np.zeros_like(mesh.vertices)
    editable = np.zeros(len(delta), bool)
    owners = np.zeros(len(mesh.faces), np.int32)
    protected = np.zeros(len(mesh.faces), bool)
    directions = np.zeros((len(mesh.faces), 3))
    fits = []
    for i, item in enumerate(items, 1):
        if "corners" in spec and any(k in item for k in (
                "source_sha256", "size_mm", "max_move_mm", "min_wall_mm",
                "protected_boxes_mm", "allow_opposite_edits", "remove_flat_tetrahedra")):
            raise ValueError("corner_limits_must_be_shared")
        c = _Corner(item, mesh.scale)
        if not np.isfinite([budget, minimum]).all() or not 0 < budget < c.limit or minimum < 0:
            raise ValueError("invalid_corner_limits")
        active, shift, touched, normals, pinned, locked, motion = _fit(mesh, c, budget, keepout)
        if owners[touched | pinned].any() or protected[touched].any():
            raise ValueError("overlapping_corners")
        owners[touched] = i
        protected |= pinned
        delta[active] = shift
        editable |= active
        directions[touched] = normals
        fits.append((c, locked, motion))

    other, rotation = _export_product(source, mesh, np.eye(3), delta, editable, work, topology,
                                      face_directions=directions)
    if paired:
        # Ownership uses original face indices. Check that STL reloading and
        # welding kept the same ordered triangles before using the exit IDs.
        xyz = ((mesh.vertices+delta) @ rotation.T).astype("f")
        for start in range(0, len(owners), 65536):
            sl = slice(start, start+65536)
            if not np.array_equal(xyz[mesh.faces[sl]], other.vertices[other.faces[sl]]):
                raise ValueError("reloaded_face_order")
    reports = []
    for i, (c, locked, motion) in enumerate(fits, 1):
        original = c.cast((mesh.vertices.astype("f").astype(float)-c.center) @ c.frame,
                          mesh.faces, review=True)
        repaired = c.cast((other.vertices @ rotation-c.center) @ c.frame, other.faces, review=True)
        review, fields = _review(c, original, repaired, owners, locked, budget, minimum,
                                 index=i, paired=paired)
        name = f"corner_{i:02d}.npz" if "corners" in spec else "corner.npz"
        np.savez_compressed(work/name, **fields)
        reports.append(dict(motion=motion, review=review, field=name))
    detail = dict(corners=reports) if "corners" in spec else reports[0]
    return dict(topology=topology, rotation_to_output=rotation.tolist(), **detail,
                box_vertices_checked=box_vertices, protected_faces_checked=int((owners == 0).sum()),
                **cleanup)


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
