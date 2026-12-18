"""Thicken one selected side of a checked STL. Millimetres in output coordinates."""
import argparse
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import shapely
import trimesh
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import connected_components, dijkstra
from scipy.spatial import cKDTree

from .contact_repair import _normals
from .contact_scan import intersections
from .patch_tool import _topology, digest
from .skin_tool import _export_product


def _near(mesh, lo, hi):
    result = []
    for start in range(0, len(mesh.faces), 65536):
        tri = mesh.vertices[mesh.faces[start:start+65536]]
        overlap = ((tri.min(1) <= hi) & (tri.max(1) >= lo)).all(1)
        result.append(start+np.flatnonzero(overlap))
    return np.concatenate(result)


def _seed_chord(mesh, face, axis, limit):
    """Find the first exit, never skipping a nearer grazing surface."""
    point = mesh.vertices[mesh.faces[face]].mean(axis=0)
    end = point-limit*axis
    rows = _near(mesh, np.minimum(point, end), np.maximum(point, end))
    tri = mesh.vertices[mesh.faces[rows]]
    normals = _normals(tri)[0]
    cosine = normals @ axis
    valid = (rows != face) & (np.abs(cosine) > 1e-10)
    t = np.zeros(len(rows))
    t[valid] = ((point-tri[valid, 0])*normals[valid]).sum(1)/cosine[valid]
    edges = np.roll(tri, -1, axis=1)-tri
    side = np.cross(edges, point-t[:, None, None]*axis-tri)
    inside = ((side*normals[:, None]).sum(2) >= -1e-12).all(axis=1)
    hits = np.flatnonzero(valid & inside & (t > 0) & (t <= limit))
    if not len(hits):
        raise ValueError("missing_wall_witness")
    k = hits[t[hits].argmin()]
    if cosine[k] > -.8:
        raise ValueError("oblique_wall_witness")
    return int(rows[k]), float(t[k])


def _offset(mesh, seed, center, radius, blend, offset, boxes):
    v, faces = np.asarray(mesh.vertices), np.asarray(mesh.faces)
    reach = radius+blend
    rows = _near(mesh, center-reach, center+reach)
    if seed not in rows or np.linalg.norm(v[faces[seed]].mean(0)-center) > radius:
        raise ValueError("wall_seed_outside")
    ids, inv = np.unique(faces[rows], return_inverse=True)
    f = inv.reshape(-1, 3)
    p = v[ids]
    normals, areas = _normals(p[f])
    k = np.searchsorted(rows, seed)
    axis = normals[k]
    radial = np.linalg.norm(p-center, axis=1)
    locked = radial >= reach
    locked[f[normals @ axis <= .45]] = True
    if locked[f[k]].any():
        raise ValueError("wall_seed_on_boundary")

    # Connect only the outward sheet. Stop before a rim, a reverse wall or
    # a disconnected detail. Fade to zero along edges near every locked point.
    i, j = f.ravel(), np.roll(f, -1, axis=1).ravel()
    graph = csr_matrix((np.linalg.norm(p[i]-p[j], axis=1), (i, j)), shape=(len(p), len(p)))
    labels = np.full(len(p), -1)
    labels[~locked] = connected_components(graph[~locked][:, ~locked], directed=False)[1]
    locked |= labels != labels[f[k, 0]]
    dist = dijkstra(graph, directed=False, indices=np.flatnonzero(locked), min_only=True, limit=blend)
    t = np.clip(np.minimum(dist, reach-radial)/blend, 0., 1.)
    moved = (p+(offset*t*t*(3-2*t))[:, None]*axis).astype("f").astype(float)
    changed = (p != moved).any(axis=1)
    touched = changed[f].any(axis=1)
    core = touched & (radial[f].min(axis=1) <= radius)
    if not core[k] or not changed[f[k]].all():
        raise ValueError("wall_no_motion")
    before, after = p[f[touched]], moved[f[touched]]
    for lo, hi in boxes:
        lower = np.minimum(before.min(1), after.min(1))
        upper = np.maximum(before.max(1), after.max(1))
        if ((lower <= hi) & (upper >= lo)).all(axis=1).any():
            raise ValueError("protected_wall")
    new, area = _normals(after)
    ratio = area/areas[touched]
    cosine = (new*normals[touched]).sum(axis=1).min()
    if (cosine < np.cos(np.radians(15)) or ratio.min() < .7 or ratio.max() > 1.4
            or (new @ axis).min() <= 0):
        raise ValueError("wall_distortion")
    delta = np.zeros_like(v)
    delta[ids] = moved-p
    editable = np.zeros(len(v), bool)
    editable[ids] = changed
    directions = np.zeros((len(faces), 3))
    directions[rows[touched]] = normals[touched]
    info = dict(axis=axis.tolist(), core_faces=rows[core].tolist(), affected_faces=rows[touched].tolist(),
                moved_vertices=int(changed.sum()), max_move_mm=float(np.linalg.norm(moved-p, axis=1).max()),
                max_turn_deg=float(np.degrees(np.arccos(np.clip(cosine, -1., 1.)))),
                min_area_ratio=float(ratio.min()), max_area_ratio=float(ratio.max()))
    return delta, editable, directions, info


def _separation(left, right, minimum):
    # Every pair closer than the requested distance survives both bounding
    # sphere filters. A separating projection gives a lower bound on the
    # distance between the complete triangles, including their edges.
    ln, rn = _normals(left)[0], _normals(right)[0]
    lc, rc = left.mean(axis=1), right.mean(axis=1)
    lr = np.linalg.norm(left-lc[:, None], axis=2).max(1)
    rr = np.linalg.norm(right-rc[:, None], axis=2).max(1)
    tree = cKDTree(rc)
    count = 0
    threshold = minimum+1e-7
    for start in range(0, len(lc), 64):
        block = slice(start, start+64)
        candidates = tree.query_ball_point(lc[block], lr[block]+threshold+rr.max())
        i = np.repeat(np.arange(start, start+len(candidates)), [len(o) for o in candidates])
        if not len(i):
            continue
        j = np.concatenate(candidates).astype(int)
        near = np.linalg.norm(lc[i]-rc[j], axis=1) <= lr[i]+threshold+rr[j]
        i, j = i[near], j[near]
        count += len(i)
        safe = np.zeros(len(i), bool)
        for axis in (ln[i], -rn[j], ln[i]-rn[j], lc[i]-rc[j]):
            low = np.einsum("ijk,ik->ij", left[i], axis).min(1)
            high = np.einsum("ijk,ik->ij", right[j], axis).max(1)
            safe |= low-high > threshold*np.linalg.norm(axis, axis=1)
            if safe.all():
                break
        if not safe.all():
            raise ValueError("wall_separation_not_verified")
    return count


def _review(mesh, info, minimum):
    axis = np.array(info["axis"])
    core = mesh.vertices[mesh.faces[info["core_faces"]]]
    # Include every triangle that could be closer than the limit. The
    # extended box also supplies finite backing for the projection test.
    rows = _near(mesh, core.min((0, 1))-3*minimum, core.max((0, 1))+3*minimum)
    tri = mesh.vertices[mesh.faces[rows]]
    back = _normals(tri)[0] @ axis < 0
    other = tri[back]
    if not len(other) or np.intersect1d(rows[back], info["affected_faces"]).size:
        raise ValueError("missing_stationary_wall")
    u = np.cross(axis, np.eye(3)[np.argmin(abs(axis))])
    u /= np.linalg.norm(u)
    frame = np.column_stack((u, np.cross(axis, u)))
    target = shapely.union_all(shapely.polygons(core @ frame))
    backing = shapely.union_all(shapely.polygons(other @ frame))
    if target.area <= 0 or shapely.difference(target, backing).area > 1e-7*target.area:
        raise ValueError("wall_coverage")
    return dict(reference_faces=int(back.sum()), projected_area_mm2=float(target.area),
                tested_pairs=_separation(core, other, minimum), minimum_mm=minimum)


def run(folder, out, *, face, center_mm, radius_mm, blend_mm, offset_mm, min_wall_mm):
    audit = json.loads((folder/"audit.json").read_bytes())
    source = folder/"product.stl"
    center = np.array(center_mm, dtype=float)
    limits = [radius_mm, blend_mm, offset_mm, min_wall_mm]
    if (center.shape != (3,) or not np.isfinite(center).all() or not np.isfinite(limits).all()
            or min(limits) <= 0 or type(face) is not int):
        raise ValueError("invalid_wall_plan")
    sha = digest(source)
    if (audit.get("passed") is not True or audit.get("contacts", {}).get("after_pairs") != []
            or audit["sha256"].get("product.stl") != sha):
        raise ValueError("unverified_wall_input")
    mesh = trimesh.load_mesh(source)
    topology = _topology(mesh)
    if topology != audit["topology"] or not topology["closed_volume"] or not 0 <= face < len(mesh.faces):
        raise ValueError("invalid_wall_input")
    rotation = np.asarray(audit["rotation_to_output"])
    boxes = []
    for box in audit["plan"].get("protected_boxes_mm", []):
        corners = np.array(box) @ rotation.T
        boxes.append((corners.min(0), corners.max(0)))
    out.mkdir(parents=True, exist_ok=False)
    report = dict(source_sha256=sha, passed=False, ready_for_production=False, topology=topology,
                  plan=dict(face=face, center_mm=center.tolist(), radius_mm=radius_mm, blend_mm=blend_mm,
                            offset_mm=offset_mm, min_wall_mm=min_wall_mm), sha256={})
    with TemporaryDirectory(dir=out) as temp:
        work = Path(temp)
        try:
            delta, editable, directions, info = _offset(
                mesh, face, center, radius_mm, blend_mm, offset_mm, boxes)
            axis = np.array(info["axis"])
            back, before = _seed_chord(mesh, face, axis, min_wall_mm)
            if before >= min_wall_mm or editable[mesh.faces[back]].any():
                raise ValueError("invalid_wall_witness")
            other, _ = _export_product(source, mesh, np.eye(3), delta, editable, work, topology,
                                       face_directions=directions)
            del delta, editable, directions, mesh
            review = _review(other, info, min_wall_mm)
            mate, after = _seed_chord(other, face, axis, min_wall_mm+offset_mm+1e-5)
            if mate != back or after < min_wall_mm:
                raise ValueError("wall_witness_not_restored")
            review.update(back_face=back, seed_chord_before_mm=before, seed_chord_after_mm=after)
            if intersections(other.vertices, other.faces):
                raise ValueError("wall_self_intersection")
            if digest(source) != sha:
                raise ValueError("changed_wall_source")
        except ValueError as exc:
            report["reason"] = str(exc)
        else:
            product = work/"product.stl"
            report.update(passed=True, wall=info, review=review, sha256={"product.stl": digest(product)})
            product.rename(out/product.name)
    (out/"audit.json").write_text(json.dumps(report, indent=2, allow_nan=False), encoding="utf8")
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--face", type=int, required=True)
    parser.add_argument("--center-mm", type=float, nargs=3, required=True)
    for name in ("radius-mm", "blend-mm", "offset-mm", "min-wall-mm"):
        parser.add_argument("--"+name, type=float, required=True)
    result = run(**vars(parser.parse_args()))
    print(json.dumps(result.get("review", result.get("reason"))))
    raise SystemExit(0 if result["passed"] else 1)
