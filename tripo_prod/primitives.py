"""Stage 4: Crease-bounded region segmentation, analytical primitive fitting, GlobFit regularization, and sharp intersection refitting."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Tuple

import numpy as np
from scipy.optimize import least_squares
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree
import trimesh

from .config import OptimizationConfig


@dataclass
class PrimitivePatch:
    """Represents a segmented surface patch and its fitted analytical parameters (or freeform)."""

    patch_id: int
    ptype: str  # "plane" | "cylinder" | "sphere" | "cone" | "freeform"
    face_indices: np.ndarray
    area: float
    rms_before: float = 0.0
    rms_after: float = 0.0
    params: Dict[str, Any] = field(default_factory=dict)
    # Plane:    {"normal": (3,), "offset": float}  where x . n = offset
    # Cylinder: {"axis": (3,), "center": (3,), "radius": float, "outward": bool}
    # Sphere:   {"center": (3,), "radius": float, "outward": bool}
    # Cone:     {"apex": (3,), "axis": (3,), "half_angle": float, "outward": bool}


@dataclass
class PrimitiveModel:
    """Full patch decomposition of a mesh."""

    face_patch_ids: np.ndarray  # (F,) integer patch_id per face
    patches: Dict[int, PrimitivePatch]


def _segment_patches(
    mesh: trimesh.Trimesh,
    break_angle_deg: float,
    min_faces: int = 12,
) -> Tuple[np.ndarray, int]:
    """Segment mesh into smooth patches by cutting dual-graph edges across dihedral creases."""
    n_f = len(mesh.faces)
    if n_f == 0:
        return np.zeros(0, dtype=np.int64), 0

    adj = np.asarray(mesh.face_adjacency, dtype=np.int64)
    normals = np.asarray(mesh.face_normals, dtype=np.float64)
    areas = np.asarray(mesh.area_faces, dtype=np.float64)

    if len(adj) > 0:
        dots = np.clip(np.einsum("ij,ij->i", normals[adj[:, 0]], normals[adj[:, 1]]), -1.0, 1.0)
        angles_deg = np.degrees(np.arccos(dots))
        keep = angles_deg < break_angle_deg
        k_adj = adj[keep]
        if len(k_adj) > 0:
            rows = np.concatenate([k_adj[:, 0], k_adj[:, 1]])
            cols = np.concatenate([k_adj[:, 1], k_adj[:, 0]])
            graph = csr_matrix((np.ones(len(rows), dtype=np.int8), (rows, cols)), shape=(n_f, n_f))
            n_comp, labels = connected_components(graph, directed=False, return_labels=True)
        else:
            labels = np.arange(n_f, dtype=np.int64)
            n_comp = n_f
    else:
        labels = np.arange(n_f, dtype=np.int64)
        n_comp = n_f

    # Merge tiny sliver components into best normal-matching neighbor across adj
    counts = np.bincount(labels, minlength=n_comp)
    small_ids = set(np.where(counts < min_faces)[0].tolist())
    if small_ids and len(adj) > 0:
        # Compute mean normal of each component
        comp_n = np.zeros((n_comp, 3), dtype=np.float64)
        np.add.at(comp_n, labels, normals * areas[:, None])
        comp_len = np.linalg.norm(comp_n, axis=1, keepdims=True)
        comp_n = np.divide(comp_n, np.maximum(comp_len, 1e-15))

        # Iterative fast merge for tiny components touching larger ones
        for _ in range(3):
            if not small_ids:
                break
            l0 = labels[adj[:, 0]]
            l1 = labels[adj[:, 1]]
            cross = l0 != l1
            c_adj0 = l0[cross]
            c_adj1 = l1[cross]
            if len(c_adj0) == 0:
                break
            changed = False
            best_target: Dict[int, Tuple[float, int]] = {}
            for a_id, b_id in zip(c_adj0.tolist(), c_adj1.tolist()):
                if a_id in small_ids and b_id not in small_ids:
                    sim = float(np.dot(comp_n[a_id], comp_n[b_id]))
                    if a_id not in best_target or sim > best_target[a_id][0]:
                        best_target[a_id] = (sim, b_id)
                elif b_id in small_ids and a_id not in small_ids:
                    sim = float(np.dot(comp_n[b_id], comp_n[a_id]))
                    if b_id not in best_target or sim > best_target[b_id][0]:
                        best_target[b_id] = (sim, a_id)
            for sid, (_, tid) in best_target.items():
                labels[labels == sid] = tid
                small_ids.discard(sid)
                changed = True
            if not changed:
                break

    # Relabel cleanly 0..K-1 sorted by descending patch area
    uniq, inv = np.unique(labels, return_inverse=True)
    patch_areas = np.bincount(inv, weights=areas)
    order = np.argsort(-patch_areas)
    remap = np.empty_like(order)
    remap[order] = np.arange(len(order))
    labels = remap[inv]
    return labels, len(uniq)


def _is_truly_planar(
    verts: np.ndarray,
    faces: np.ndarray,
    face_indices: np.ndarray,
    face_normals: np.ndarray,
    pn: np.ndarray,
    pd: float,
    rms: float,
    p95: float,
    plane_tol: float,
    max_p90_normal_deg: float = 6.5,
) -> bool:
    """Reject gently curved cushions / domed organic bellies using normal tightness & interior-vs-boundary dome sag."""
    if rms > plane_tol or p95 > 2.4 * plane_tol:
        return False
    dots = np.clip(face_normals[face_indices] @ pn, -1.0, 1.0)
    ang_p90 = float(np.percentile(np.degrees(np.arccos(dots)), 90))
    if ang_p90 > max_p90_normal_deg:
        return False

    # Check interior vs boundary signed distance to detect dome curvature
    sub_f = faces[face_indices]
    edges_01 = np.sort(sub_f[:, [0, 1]], axis=1)
    edges_12 = np.sort(sub_f[:, [1, 2]], axis=1)
    edges_20 = np.sort(sub_f[:, [2, 0]], axis=1)
    all_e = np.vstack([edges_01, edges_12, edges_20])
    max_v = int(len(verts)) + 1
    keys = all_e[:, 0].astype(np.int64) * max_v + all_e[:, 1].astype(np.int64)
    uniq_k, inv, cnts = np.unique(keys, return_index=True, return_counts=True)
    b_edges = all_e[inv[cnts == 1]]
    b_verts = np.unique(b_edges.ravel())
    all_verts = np.unique(sub_f.ravel())
    if len(b_verts) >= 3 and len(all_verts) > len(b_verts) + 6:
        b_mask = np.zeros(len(verts), dtype=bool)
        b_mask[b_verts] = True
        int_verts = all_verts[~b_mask[all_verts]]
        sd_int = float(np.mean((verts[int_verts] @ pn) - pd))
        sd_bnd = float(np.mean((verts[b_verts] @ pn) - pd))
        sag = abs(sd_int - sd_bnd)
        if sag > max(0.32 * plane_tol, 0.14):
            return False
    return True


def _fit_plane(pts: np.ndarray, face_normals: np.ndarray, face_areas: np.ndarray) -> Tuple[np.ndarray, float, float, float]:
    """Fit weighted plane x.n = d. Returns (normal, d, rms, p95)."""
    mean_p = np.mean(pts, axis=0)
    centered = pts - mean_p
    _, _, vt = np.linalg.svd(centered, full_matrices=False)
    n = vt[-1]
    avg_fn = np.sum(face_normals * face_areas[:, None], axis=0)
    if np.dot(n, avg_fn) < 0:
        n = -n
    n = n / np.maximum(np.linalg.norm(n), 1e-15)
    d = float(np.dot(mean_p, n))
    res = np.abs((pts @ n) - d)
    rms = float(np.sqrt(np.mean(res**2)))
    p95 = float(np.percentile(res, 95))
    return n, d, rms, p95


def _orthonormal_basis(axis: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    a = axis / np.maximum(np.linalg.norm(axis), 1e-15)
    ref = np.array([1.0, 0.0, 0.0]) if abs(a[0]) < 0.85 else np.array([0.0, 1.0, 0.0])
    u = np.cross(a, ref)
    u /= np.linalg.norm(u)
    v = np.cross(a, u)
    return u, v, a


def _fit_circle_2d(xy: np.ndarray) -> Tuple[np.ndarray, float]:
    """Algebraic Kasa circle fit returning (center_2d, radius)."""
    x, y = xy[:, 0], xy[:, 1]
    A = np.column_stack([2.0 * x, 2.0 * y, np.ones_like(x)])
    b = x**2 + y**2
    sol, _, _, _ = np.linalg.lstsq(A, b, rcond=None)
    cx, cy, c0 = sol
    r = float(np.sqrt(max(c0 + cx**2 + cy**2, 1e-12)))
    return np.array([cx, cy]), r


def _fit_cylinder(
    pts: np.ndarray,
    face_centers: np.ndarray,
    face_normals: np.ndarray,
    face_areas: np.ndarray,
    diag: float,
) -> Optional[Dict[str, Any]]:
    """Fit cylinder (axis, center, radius, outward) via normal-SVD init + nonlinear least squares."""
    if len(pts) < 12 or len(face_normals) < 6:
        return None
    # Subsample points for fast optimization if patch is huge
    if len(pts) > 2500:
        idx = np.linspace(0, len(pts) - 1, 2500, dtype=int)
        p_sub = pts[idx]
    else:
        p_sub = pts

    # 1. Axis estimate from face normals (cylinder normals lie in plane perpendicular to axis)
    wn = face_normals * np.sqrt(face_areas[:, None])
    _, s_vals, vt = np.linalg.svd(wn, full_matrices=False)
    axis0 = vt[-1]
    axis0 /= np.maximum(np.linalg.norm(axis0), 1e-15)
    # Check that normals aren't all parallel (that's a plane)
    if s_vals[1] < 0.12 * s_vals[0]:
        return None

    u, v, a = _orthonormal_basis(axis0)
    proj = np.column_stack([p_sub @ u, p_sub @ v])
    c2, r0 = _fit_circle_2d(proj)
    if r0 < 0.005 * diag or r0 > 2.5 * diag:
        return None
    mean_axial = float(np.mean(p_sub @ a))
    center0 = c2[0] * u + c2[1] * v + mean_axial * a

    # 2. Nonlinear least squares refinement over tangent axis perturbation (da1, da2), center offset (dc1, dc2), radius
    def pack_state(axis_in: np.ndarray, center_in: np.ndarray, r_in: float):
        u_i, v_i, a_i = _orthonormal_basis(axis_in)
        return u_i, v_i, a_i, center_in, r_in

    def residuals(params: np.ndarray) -> np.ndarray:
        da1, da2, dc1, dc2, dr = params
        ax = a + da1 * u + da2 * v
        ax /= np.maximum(np.linalg.norm(ax), 1e-15)
        cen = center0 + dc1 * u + dc2 * v
        r = max(r0 + dr, 1e-6)
        diff = p_sub - cen
        axial = (diff @ ax)[:, None] * ax[None, :]
        perp = diff - axial
        rad = np.linalg.norm(perp, axis=1)
        return rad - r

    ls = least_squares(residuals, np.zeros(5), max_nfev=25, loss="soft_l1", f_scale=max(0.003 * diag, 0.2))
    da1, da2, dc1, dc2, dr = ls.x
    axis = a + da1 * u + da2 * v
    axis /= np.maximum(np.linalg.norm(axis), 1e-15)
    center = center0 + dc1 * u + dc2 * v
    radius = float(max(r0 + dr, 1e-6))

    # Re-center point along axis at projection of patch mean
    p_mean = np.mean(pts, axis=0)
    center = center + float(np.dot(p_mean - center, axis)) * axis

    if radius < 0.008 * diag or radius > 2.0 * diag:
        return None

    # Full-point residual & angular span & radial normal alignment
    diff_all = pts - center
    perp_all = diff_all - ((diff_all @ axis)[:, None] * axis[None, :])
    res_all = np.abs(np.linalg.norm(perp_all, axis=1) - radius)
    rms = float(np.sqrt(np.mean(res_all**2)))
    p95 = float(np.percentile(res_all, 95))

    # Angular span around cylinder axis
    u_f, v_f, _ = _orthonormal_basis(axis)
    angles = np.arctan2(perp_all @ v_f, perp_all @ u_f)
    angles_sorted = np.sort(angles)
    gaps = np.diff(np.concatenate([angles_sorted, [angles_sorted[0] + 2 * np.pi]]))
    span_deg = float(np.degrees(2 * np.pi - np.max(gaps)))
    if span_deg < 42.0:
        return None

    # Radial normal consistency check
    fc_diff = face_centers - center
    fc_perp = fc_diff - ((fc_diff @ axis)[:, None] * axis[None, :])
    fc_rad = fc_perp / np.maximum(np.linalg.norm(fc_perp, axis=1, keepdims=True), 1e-12)
    ndots = np.einsum("ij,ij->i", face_normals, fc_rad)
    mean_ndot = float(np.mean(ndots))
    if abs(mean_ndot) < 0.88:
        return None

    return {
        "axis": axis,
        "center": center,
        "radius": radius,
        "outward": bool(mean_ndot >= 0),
        "rms": rms,
        "p95": p95,
        "span_deg": span_deg,
    }


def _fit_sphere(
    pts: np.ndarray,
    face_centers: np.ndarray,
    face_normals: np.ndarray,
    diag: float,
) -> Optional[Dict[str, Any]]:
    """Fit sphere (center, radius, outward)."""
    if len(pts) < 16:
        return None
    p_sub = pts[:: max(1, len(pts) // 2000)]
    A = np.column_stack([2.0 * p_sub, np.ones(len(p_sub))])
    b = np.sum(p_sub**2, axis=1)
    sol, _, _, _ = np.linalg.lstsq(A, b, rcond=None)
    c0 = sol[:3]
    r0 = float(np.sqrt(max(sol[3] + np.dot(c0, c0), 1e-12)))
    if r0 < 0.01 * diag or r0 > 1.8 * diag:
        return None

    def res_fn(x: np.ndarray) -> np.ndarray:
        return np.linalg.norm(p_sub - x[:3], axis=1) - max(x[3], 1e-6)

    ls = least_squares(res_fn, np.array([c0[0], c0[1], c0[2], r0]), max_nfev=20, loss="soft_l1", f_scale=max(0.003 * diag, 0.2))
    center = ls.x[:3]
    radius = float(max(ls.x[3], 1e-6))
    if radius < 0.01 * diag or radius > 1.8 * diag:
        return None

    res_all = np.abs(np.linalg.norm(pts - center, axis=1) - radius)
    rms = float(np.sqrt(np.mean(res_all**2)))
    p95 = float(np.percentile(res_all, 95))

    # Reject 2-ring cylinder/extrusion artifacts where vertices sit on one sphere but face centers do not,
    # or where face normals are strictly coplanar (zero curvature along a cylinder axis)
    fc_res = np.abs(np.linalg.norm(face_centers - center, axis=1) - radius)
    if float(np.percentile(fc_res, 95)) > max(0.08 * radius, 0.012 * diag):
        return None
    if len(face_normals) >= 6:
        _, sv_n, _ = np.linalg.svd(face_normals, full_matrices=False)
        if sv_n[-1] < 0.08 * max(sv_n[0], 1e-12):
            return None

    # Normal radial alignment
    fc_dir = face_centers - center
    fc_dir /= np.maximum(np.linalg.norm(fc_dir, axis=1, keepdims=True), 1e-12)
    mean_ndot = float(np.mean(np.einsum("ij,ij->i", face_normals, fc_dir)))
    if abs(mean_ndot) < 0.88:
        return None

    # Solid angle proxy: normals shouldn't concentrate in a tiny cone
    n_spread = float(np.linalg.norm(np.mean(fc_dir, axis=0)))
    if n_spread > 0.94:  # roughly < 40 deg cone half-angle
        return None

    return {
        "center": center,
        "radius": radius,
        "outward": bool(mean_ndot >= 0),
        "rms": rms,
        "p95": p95,
    }


def _fit_cone(
    pts: np.ndarray,
    face_centers: np.ndarray,
    face_normals: np.ndarray,
    face_areas: np.ndarray,
    diag: float,
) -> Optional[Dict[str, Any]]:
    """Fit cone (apex, axis, half_angle, outward) when surface normals trace a small circle on Gauss sphere."""
    if len(pts) < 16 or len(face_normals) < 8:
        return None
    # Cone normals satisfy n . axis = -sin(alpha) (or +sin(alpha)) -> axis is direction with minimal variance of n . axis
    # Center the face normals and SVD to check if they lie on a cone circle vs plane/cylinder
    wn = face_normals * np.sqrt(face_areas[:, None])
    mean_n = np.sum(face_normals * face_areas[:, None], axis=0)
    mean_n /= np.maximum(np.linalg.norm(mean_n), 1e-15)
    _, s_vals, vt = np.linalg.svd(face_normals - np.mean(face_normals, axis=0), full_matrices=False)
    if s_vals[1] < 0.15 * s_vals[0]:
        return None
    axis0 = vt[-1]
    if np.dot(axis0, np.mean(face_normals, axis=0)) < 0:
        axis0 = -axis0
    axis0 /= np.maximum(np.linalg.norm(axis0), 1e-15)

    sin_alpha = float(np.clip(abs(np.mean(face_normals @ axis0)), 0.05, 0.95))
    half_angle0 = float(np.arcsin(sin_alpha))
    if not (np.radians(8.0) <= half_angle0 <= np.radians(75.0)):
        return None

    # Estimate apex from plane normals (n_i . (p_i - apex) = 0)
    A = face_normals
    b = np.einsum("ij,ij->i", face_normals, face_centers)
    apex0, _, _, _ = np.linalg.lstsq(A, b, rcond=None)
    if np.linalg.norm(apex0 - np.mean(pts, axis=0)) > 5.0 * diag:
        return None

    p_sub = pts[:: max(1, len(pts) // 2000)]
    u0, v0, a0 = _orthonormal_basis(axis0)

    def cone_dist(ax: np.ndarray, ap: np.ndarray, ha: float, p: np.ndarray) -> np.ndarray:
        diff = p - ap
        # Make axis point from apex into the cone body
        z = diff @ ax
        perp = np.linalg.norm(diff - z[:, None] * ax[None, :], axis=1)
        # Signed distance to cone surface
        return perp * np.cos(ha) - np.abs(z) * np.sin(ha)

    # Ensure axis points from apex toward patch centroid
    if np.dot(np.mean(p_sub, axis=0) - apex0, a0) < 0:
        a0 = -a0
        u0, v0, a0 = _orthonormal_basis(a0)

    def res_fn(x: np.ndarray) -> np.ndarray:
        ax = a0 + x[0] * u0 + x[1] * v0
        ax /= np.maximum(np.linalg.norm(ax), 1e-15)
        ap = apex0 + x[2:5]
        ha = float(np.clip(half_angle0 + x[5], np.radians(5.0), np.radians(80.0)))
        return cone_dist(ax, ap, ha, p_sub)

    ls = least_squares(res_fn, np.zeros(6), max_nfev=25, loss="soft_l1", f_scale=max(0.003 * diag, 0.2))
    axis = a0 + ls.x[0] * u0 + ls.x[1] * v0
    axis /= np.maximum(np.linalg.norm(axis), 1e-15)
    apex = apex0 + ls.x[2:5]
    half_angle = float(np.clip(half_angle0 + ls.x[5], np.radians(5.0), np.radians(80.0)))

    res_all = np.abs(cone_dist(axis, apex, half_angle, pts))
    rms = float(np.sqrt(np.mean(res_all**2)))
    p95 = float(np.percentile(res_all, 95))

    # Normal alignment check
    diff_fc = face_centers - apex
    z_fc = diff_fc @ axis
    if np.any(z_fc <= 0):
        return None
    perp_fc = diff_fc - z_fc[:, None] * axis[None, :]
    rad_fc = perp_fc / np.maximum(np.linalg.norm(perp_fc, axis=1, keepdims=True), 1e-12)
    exp_n = rad_fc * np.cos(half_angle) - axis[None, :] * np.sin(half_angle)
    mean_ndot = float(np.mean(np.einsum("ij,ij->i", face_normals, exp_n)))
    if abs(mean_ndot) < 0.88:
        return None

    return {
        "apex": apex,
        "axis": axis,
        "half_angle": half_angle,
        "outward": bool(mean_ndot >= 0),
        "rms": rms,
        "p95": p95,
    }


def _apply_globfit(
    patches: Dict[int, PrimitivePatch],
    mesh: trimesh.Trimesh,
    config: OptimizationConfig,
    has_x_sym: bool,
) -> Dict[str, int]:
    """Enforce GlobFit constraints: canonical axis snap, parallelism, orthogonality, coplanarity, coaxiality, equal radii."""
    diag = max(float(np.linalg.norm(mesh.extents)), 1e-6)
    cos_ang = np.cos(np.radians(config.globfit_angle_deg))
    cos_ortho = np.sin(np.radians(config.globfit_angle_deg))
    stats = {
        "canonical_snaps": 0,
        "parallel_clusters": 0,
        "parallel_cyl_axis_snaps": 0,
        "orthogonal_snaps": 0,
        "coplanar_snaps": 0,
        "coaxial_snaps": 0,
        "equal_radius_snaps": 0,
        "symmetry_couples": 0,
        "nominal_snaps": 0,
    }

    canonical_axes = np.array(
        [[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]],
        dtype=np.float64,
    )

    # Gather directional primitives (planes, cylinders, cones)
    dir_items: List[Tuple[int, str, np.ndarray, float]] = []
    for pid, p in patches.items():
        if p.ptype == "plane":
            dir_items.append((pid, "normal", p.params["normal"].copy(), p.area))
        elif p.ptype in ("cylinder", "cone"):
            dir_items.append((pid, "axis", p.params["axis"].copy(), p.area))

    if not dir_items:
        return stats

    # 1. Canonical axis snapping
    non_canon = []
    for pid, key, vec, area in dir_items:
        dots = canonical_axes @ vec
        best_i = int(np.argmax(dots))
        if dots[best_i] >= cos_ang:
            patches[pid].params[key] = canonical_axes[best_i].copy()
            stats["canonical_snaps"] += 1
        else:
            non_canon.append((pid, key, vec, area))

    # 2. Pairwise parallelism & orthogonality on non-canonical axes (up to sign flip for cylinders/cones)
    used = [False] * len(non_canon)
    clusters: List[Tuple[np.ndarray, float, List[Tuple[int, str, int]]]] = []
    for i, (pid_i, key_i, v_i, a_i) in enumerate(non_canon):
        if used[i]:
            continue
        used[i] = True
        members = [(pid_i, key_i, 1)]
        w_sum = v_i * a_i
        a_sum = a_i
        for j in range(i + 1, len(non_canon)):
            if used[j]:
                continue
            pid_j, key_j, v_j, a_j = non_canon[j]
            d = float(np.dot(v_i, v_j))
            # Planes require same sign; cylinders/cones allow antiparallel
            allow_anti = (key_i == "axis" and key_j == "axis")
            if d >= cos_ang or (allow_anti and abs(d) >= cos_ang):
                sign = 1 if d >= 0 else -1
                used[j] = True
                members.append((pid_j, key_j, sign))
                w_sum += (sign * v_j) * a_j
                a_sum += a_j
        mean_v = w_sum / np.maximum(np.linalg.norm(w_sum), 1e-15)
        clusters.append((mean_v, a_sum, members))
        if len(members) > 1:
            stats["parallel_clusters"] += 1

    # Enforce orthogonality to larger clusters (and canonical axes)
    clusters.sort(key=lambda c: -c[1])
    final_dirs: List[np.ndarray] = [np.array([1, 0, 0]), np.array([0, 1, 0]), np.array([0, 0, 1])]
    for idx, (cvec, carea, members) in enumerate(clusters):
        v = cvec.copy()
        for ref in final_dirs:
            if abs(float(np.dot(v, ref))) <= cos_ortho and abs(float(np.dot(v, ref))) > 1e-7:
                v = v - float(np.dot(v, ref)) * ref
                v /= np.maximum(np.linalg.norm(v), 1e-15)
                stats["orthogonal_snaps"] += 1
        final_dirs.append(v)
        for pid, key, sign in members:
            patches[pid].params[key] = sign * v

    # 3. Symmetry coupling across X=0 when Stage 2 established bilateral symmetry
    if has_x_sym:
        # Snap near-X=0 normals/axes or pair mirrored planes/cylinders
        plane_ids = [pid for pid, p in patches.items() if p.ptype == "plane"]
        paired = set()
        for i, pi in enumerate(plane_ids):
            if pi in paired:
                continue
            ni = patches[pi].params["normal"]
            if abs(ni[0]) < 0.03:
                ni = np.array([0.0, ni[1], ni[2]])
                ni /= np.maximum(np.linalg.norm(ni), 1e-15)
                patches[pi].params["normal"] = ni
                continue
            ni_mir = np.array([-ni[0], ni[1], ni[2]])
            for pj in plane_ids[i + 1 :]:
                if pj in paired:
                    continue
                nj = patches[pj].params["normal"]
                if float(np.dot(ni_mir, nj)) >= cos_ang:
                    avg_n = 0.5 * (ni + np.array([-nj[0], nj[1], nj[2]]))
                    avg_n /= np.maximum(np.linalg.norm(avg_n), 1e-15)
                    patches[pi].params["normal"] = avg_n
                    patches[pj].params["normal"] = np.array([-avg_n[0], avg_n[1], avg_n[2]])
                    paired.add(pi)
                    paired.add(pj)
                    stats["symmetry_couples"] += 1
                    break

        # Also couple mirrored off-center cylinders across X=0
        cyl_ids_sym = [pid for pid, p in patches.items() if p.ptype == "cylinder"]
        paired_c = set()
        for i, ci in enumerate(cyl_ids_sym):
            if ci in paired_c:
                continue
            axi = patches[ci].params["axis"]
            ceni = patches[ci].params["center"]
            if abs(axi[0]) < 0.03 and abs(ceni[0]) < 0.015 * diag:
                patches[ci].params["axis"] = np.array([0.0, axi[1], axi[2]]) / max(float(np.hypot(axi[1], axi[2])), 1e-15)
                continue
            axi_mir = np.array([-axi[0], axi[1], axi[2]])
            ceni_mir = np.array([-ceni[0], ceni[1], ceni[2]])
            for cj in cyl_ids_sym[i + 1 :]:
                if cj in paired_c:
                    continue
                axj = patches[cj].params["axis"]
                cenj = patches[cj].params["center"]
                d_m = float(np.dot(axi_mir, axj))
                if abs(d_m) >= cos_ang and float(np.linalg.norm(ceni_mir - cenj)) <= 0.05 * diag:
                    sgn = 1.0 if d_m >= 0.0 else -1.0
                    avg_a = 0.5 * (axi + sgn * np.array([-axj[0], axj[1], axj[2]]))
                    avg_a /= np.maximum(np.linalg.norm(avg_a), 1e-15)
                    patches[ci].params["axis"] = avg_a
                    patches[cj].params["axis"] = sgn * np.array([-avg_a[0], avg_a[1], avg_a[2]])
                    avg_c = 0.5 * (ceni + np.array([-cenj[0], cenj[1], cenj[2]]))
                    patches[ci].params["center"] = avg_c
                    patches[cj].params["center"] = np.array([-avg_c[0], avg_c[1], avg_c[2]])
                    paired_c.add(ci)
                    paired_c.add(cj)
                    stats["symmetry_couples"] += 1
                    break

    # 4. Recompute plane offsets under frozen snapped normals, then enforce coplanarity
    verts = mesh.vertices
    faces = mesh.faces
    planes = [p for p in patches.values() if p.ptype == "plane"]
    for p in planes:
        p_verts = verts[np.unique(faces[p.face_indices].ravel())]
        p.params["offset"] = float(np.mean(p_verts @ p.params["normal"]))

    coplanar_tol = 0.008 * diag
    used_p = set()
    for i, pi in enumerate(planes):
        if pi.patch_id in used_p:
            continue
        group = [pi]
        ni = pi.params["normal"]
        di = pi.params["offset"]
        for pj in planes[i + 1 :]:
            if pj.patch_id in used_p:
                continue
            if float(np.dot(ni, pj.params["normal"])) >= 0.9995 and abs(di - pj.params["offset"]) <= coplanar_tol:
                group.append(pj)
                used_p.add(pj.patch_id)
        if len(group) > 1:
            avg_d = float(sum(g.params["offset"] * g.area for g in group) / sum(g.area for g in group))
            for g in group:
                g.params["offset"] = avg_d
            stats["coplanar_snaps"] += len(group) - 1

    # Snap ground plane strictly to z=0 if seat_ground is enabled
    if config.seat_ground:
        for p in planes:
            n = p.params["normal"]
            if n[2] <= -0.999 and abs(p.params["offset"]) <= max(0.8, 0.005 * diag):
                p.params["normal"] = np.array([0.0, 0.0, -1.0])
                p.params["offset"] = 0.0

    # 5. Cylinder parallel-axis alignment, coaxiality & equal-radii regularization
    cyls = [p for p in patches.values() if p.ptype == "cylinder"]
    used_ax = set()
    for i, ci in enumerate(cyls):
        if ci.patch_id in used_ax:
            continue
        ax_grp = [ci]
        ai = ci.params["axis"]
        for cj in cyls[i + 1 :]:
            if cj.patch_id in used_ax:
                continue
            if abs(float(np.dot(ai, cj.params["axis"]))) >= cos_ang:
                ax_grp.append(cj)
                used_ax.add(cj.patch_id)
        if len(ax_grp) > 1:
            w_ax = np.zeros(3, dtype=np.float64)
            for g in ax_grp:
                sgn = 1.0 if float(np.dot(g.params["axis"], ai)) >= 0.0 else -1.0
                w_ax += sgn * g.params["axis"] * g.area
            w_ax /= np.maximum(np.linalg.norm(w_ax), 1e-15)
            for g in ax_grp:
                sgn = 1.0 if float(np.dot(g.params["axis"], ai)) >= 0.0 else -1.0
                g.params["axis"] = sgn * w_ax
            stats["parallel_cyl_axis_snaps"] += len(ax_grp) - 1

    coaxial_tol = 0.012 * diag
    used_c = set()
    for i, ci in enumerate(cyls):
        if ci.patch_id in used_c:
            continue
        grp = [ci]
        ai = ci.params["axis"]
        ci_pt = ci.params["center"]
        for cj in cyls[i + 1 :]:
            if cj.patch_id in used_c:
                continue
            aj = cj.params["axis"]
            if abs(float(np.dot(ai, aj))) >= 0.9995:
                diff = cj.params["center"] - ci_pt
                perp_dist = float(np.linalg.norm(diff - np.dot(diff, ai) * ai))
                if perp_dist <= coaxial_tol:
                    grp.append(cj)
                    used_c.add(cj.patch_id)
        if len(grp) > 1:
            w_tot = sum(g.area for g in grp)
            avg_c = sum(g.params["center"] * g.area for g in grp) / w_tot
            for g in grp:
                # Keep axial projection along g's own height while sharing perpendicular axis location
                c_g = g.params["center"]
                g.params["center"] = avg_c + float(np.dot(c_g - avg_c, ai)) * ai
            stats["coaxial_snaps"] += len(grp) - 1

    # Equal radii clustering
    cyls_sorted = sorted(cyls, key=lambda c: -c.area)
    rad_used = set()
    for i, ci in enumerate(cyls_sorted):
        if ci.patch_id in rad_used:
            continue
        r_grp = [ci]
        ri = ci.params["radius"]
        for cj in cyls_sorted[i + 1 :]:
            if cj.patch_id in rad_used:
                continue
            if abs(cj.params["radius"] - ri) / max(ri, 1e-6) <= config.globfit_radius_rel:
                r_grp.append(cj)
                rad_used.add(cj.patch_id)
        if len(r_grp) > 1:
            avg_r = float(sum(g.params["radius"] * g.area for g in r_grp) / sum(g.area for g in r_grp))
            for g in r_grp:
                g.params["radius"] = avg_r
            stats["equal_radius_snaps"] += len(r_grp) - 1

    # 6. Optional nominal mm rounding
    if config.snap_nominal_mm > 0:
        step = float(config.snap_nominal_mm)
        for p in patches.values():
            if p.ptype == "cylinder":
                p.params["radius"] = float(max(step, round(p.params["radius"] / step) * step))
                stats["nominal_snaps"] += 1
            elif p.ptype == "plane":
                if abs(p.params["offset"]) > 1e-6:
                    p.params["offset"] = float(round(p.params["offset"] / step) * step)
                    stats["nominal_snaps"] += 1

    return stats


def _project_point_to_primitive(pt: np.ndarray, patch: PrimitivePatch) -> np.ndarray:
    if patch.ptype == "plane":
        n = patch.params["normal"]
        d = patch.params["offset"]
        return pt - (float(np.dot(pt, n)) - d) * n
    if patch.ptype == "cylinder":
        a = patch.params["axis"]
        c = patch.params["center"]
        r = patch.params["radius"]
        diff = pt - c
        axial = float(np.dot(diff, a)) * a
        perp = diff - axial
        plen = float(np.linalg.norm(perp))
        if plen < 1e-12:
            return pt
        return c + axial + (r / plen) * perp
    if patch.ptype == "sphere":
        c = patch.params["center"]
        r = patch.params["radius"]
        diff = pt - c
        dlen = float(np.linalg.norm(diff))
        if dlen < 1e-12:
            return pt
        return c + (r / dlen) * diff
    if patch.ptype == "cone":
        ap = patch.params["apex"]
        ax = patch.params["axis"]
        ha = patch.params["half_angle"]
        diff = pt - ap
        z = float(np.dot(diff, ax))
        perp = diff - z * ax
        plen = float(np.linalg.norm(perp))
        if plen < 1e-12:
            return pt
        rad_dir = perp / plen
        # Nearest point on generator ray (cos(ha)*ax + sin(ha)*rad_dir)
        gen = np.cos(ha) * ax + np.sin(ha) * rad_dir
        t = max(float(np.dot(diff, gen)), 0.0)
        return ap + t * gen
    return pt


def _primitive_local_normal(pt: np.ndarray, patch: PrimitivePatch) -> np.ndarray:
    """Return the signed unit surface normal of an analytical primitive at `pt`."""
    if patch.ptype == "plane":
        n = np.asarray(patch.params["normal"], dtype=np.float64)
        return n / max(float(np.linalg.norm(n)), 1e-15)
    sgn = 1.0 if patch.params.get("outward", True) else -1.0
    if patch.ptype == "cylinder":
        ax = np.asarray(patch.params["axis"], dtype=np.float64)
        cen = np.asarray(patch.params["center"], dtype=np.float64)
        diff = pt - cen
        perp = diff - float(np.dot(diff, ax)) * ax
        plen = float(np.linalg.norm(perp))
        if plen < 1e-12:
            return np.array([0.0, 0.0, 1.0], dtype=np.float64)
        return sgn * (perp / plen)
    if patch.ptype == "sphere":
        cen = np.asarray(patch.params["center"], dtype=np.float64)
        diff = pt - cen
        dlen = float(np.linalg.norm(diff))
        if dlen < 1e-12:
            return np.array([0.0, 0.0, 1.0], dtype=np.float64)
        return sgn * (diff / dlen)
    if patch.ptype == "cone":
        ap = np.asarray(patch.params["apex"], dtype=np.float64)
        ax = np.asarray(patch.params["axis"], dtype=np.float64)
        ha = float(patch.params["half_angle"])
        diff = pt - ap
        perp = diff - float(np.dot(diff, ax)) * ax
        plen = float(np.linalg.norm(perp))
        if plen < 1e-12:
            return -sgn * ax
        rad_dir = perp / plen
        exp_n = rad_dir * np.cos(ha) - ax * np.sin(ha)
        nlen = float(np.linalg.norm(exp_n))
        return sgn * (exp_n / max(nlen, 1e-15))
    return np.array([0.0, 0.0, 1.0], dtype=np.float64)


def _intersect_planes_or_alternating(pt: np.ndarray, patch_list: List[PrimitivePatch]) -> Optional[np.ndarray]:
    """Compute exact intersection projection for vertices shared by 2-3 analytical primitives."""
    # Exact 3-plane intersection if linearly independent
    if len(patch_list) == 3 and all(p.ptype == "plane" for p in patch_list):
        A = np.vstack([p.params["normal"] for p in patch_list])
        if abs(np.linalg.det(A)) > 1e-3:
            b = np.array([p.params["offset"] for p in patch_list])
            return np.linalg.solve(A, b)

    # Exact 2-plane line projection
    if len(patch_list) == 2 and patch_list[0].ptype == "plane" and patch_list[1].ptype == "plane":
        n1, d1 = patch_list[0].params["normal"], patch_list[0].params["offset"]
        n2, d2 = patch_list[1].params["normal"], patch_list[1].params["offset"]
        dir_l = np.cross(n1, n2)
        if np.linalg.norm(dir_l) > 1e-3:
            # Solve minimum-norm point on line via [n1; n2; dir_l]
            dir_l /= np.linalg.norm(dir_l)
            A = np.vstack([n1, n2, dir_l])
            b = np.array([d1, d2, float(np.dot(pt, dir_l))])
            return np.linalg.solve(A, b)

    # General alternating projection onto 2-3 intersecting analytical primitives
    cur = pt.copy()
    for _ in range(8):
        for p in patch_list:
            cur = _project_point_to_primitive(cur, p)
    return cur


def _patch_rms(pts: np.ndarray, patch: PrimitivePatch) -> float:
    if len(pts) == 0 or patch.ptype == "freeform":
        return 0.0
    if patch.ptype == "plane":
        res = np.abs((pts @ patch.params["normal"]) - patch.params["offset"])
        return float(np.sqrt(np.mean(res**2)))
    if patch.ptype == "cylinder":
        diff = pts - patch.params["center"]
        ax = patch.params["axis"]
        perp = diff - ((diff @ ax)[:, None] * ax[None, :])
        res = np.abs(np.linalg.norm(perp, axis=1) - patch.params["radius"])
        return float(np.sqrt(np.mean(res**2)))
    if patch.ptype == "sphere":
        res = np.abs(np.linalg.norm(pts - patch.params["center"], axis=1) - patch.params["radius"])
        return float(np.sqrt(np.mean(res**2)))
    if patch.ptype == "cone":
        ap, ax, ha = patch.params["apex"], patch.params["axis"], patch.params["half_angle"]
        diff = pts - ap
        z = diff @ ax
        perp = np.linalg.norm(diff - z[:, None] * ax[None, :], axis=1)
        res = np.abs(perp * np.cos(ha) - np.abs(z) * np.sin(ha))
        return float(np.sqrt(np.mean(res**2)))
    return 0.0


def _supports_quadric(patch, centers, normals, areas, diag):
    """A small residual relative to the whole model can hide a badly fitted small feature."""
    if patch.ptype not in ("cylinder", "sphere", "cone"):
        return True
    if patch.ptype == "cone":
        offset = centers[patch.face_indices] - patch.params["apex"]
        axis = patch.params["axis"]
        radius = np.median(np.linalg.norm(offset - (offset @ axis)[:, None] * axis, axis=1))
    else:
        radius = patch.params["radius"]
    if patch.rms_before > min(0.0012 * diag, 0.02 * radius):
        return False
    # Sample by area so dense bevels and sparse flat caps both have a vote.
    ids = patch.face_indices
    weights = np.cumsum(areas[ids])
    idx = ids[np.searchsorted(weights, (np.arange(512) + 0.5) * weights[-1] / 512)]
    predicted = np.array([_primitive_local_normal(pt, patch) for pt in centers[idx]])
    cosines = np.einsum("ij,ij->i", predicted, normals[idx])
    return np.mean(cosines < np.cos(np.radians(15))) <= 0.10


def _guard_projection(mesh, proposal, patches, labels, vertex_ids, original, crease_deg):
    """Test the same smooth edges before/after, including any that became sharp.

    Revert whole patches, not isolated vertices. Re-check shared boundaries after
    each rollback, since a move that was safe with both neighbours may now fold.
    """
    v, f = np.asarray(mesh.vertices), np.asarray(mesh.faces)
    adj, normals = mesh.face_adjacency, np.asarray(mesh.face_normals)
    smooth = adj[mesh.face_adjacency_angles < np.radians(crease_deg)]
    # Local folds cannot detect collisions between disconnected shells. Retain
    # their original geometry if swept component bounds cannot prove separation.
    edges = mesh.edges_unique
    graph = csr_matrix((np.ones(len(edges), dtype=np.int8), edges.T), shape=(len(v), len(v)))
    count, component = connected_components(graph, directed=False)
    unsafe = set()
    if count > 1:
        lo, hi = np.full((count, 3), np.inf), np.full((count, 3), -np.inf)
        np.minimum.at(lo, component, np.minimum(v, proposal))
        np.maximum.at(hi, component, np.maximum(v, proposal))
        for i in np.unique(component[np.any(v != proposal, axis=1)]):
            overlaps = np.all((lo <= hi[i]) & (hi >= lo[i]), axis=1)
            if np.count_nonzero(overlaps) > 1:
                unsafe.add(i)

    def energy(n):
        diff = n[smooth[:, 0]] - n[smooth[:, 1]]
        squared = np.einsum("ij,ij->i", diff, diff)
        return np.bincount(labels[smooth].ravel(), np.repeat(squared, 2), minlength=max(patches) + 1)

    baseline = energy(normals)
    reverted = set()
    for _ in range(4):
        a, b, c = proposal[f[:, 0]], proposal[f[:, 1]], proposal[f[:, 2]]
        cross = np.cross(b - a, c - a)
        lengths = np.linalg.norm(cross, axis=1)
        new_n = cross / np.maximum(lengths[:, None], 1e-15)
        flipped = (np.einsum("ij,ij->i", normals, new_n) < 0.05) | (lengths < 2e-14)
        bad = set(labels[flipped])
        if unsafe:
            bad.update(pid for pid, ids in vertex_ids.items() if component[ids[0]] in unsafe)
            unsafe.clear()
        # A boundary edge contributes to both incident patches. Its freeform
        # side is fixed and cannot be rolled back independently.
        bad.update(set(np.flatnonzero(energy(new_n) > baseline + 1e-10)).intersection(vertex_ids))
        for pid, ids in vertex_ids.items():
            if _patch_rms(proposal[ids], patches[pid]) > patches[pid].rms_before + 1e-8:
                bad.add(pid)
        if not bad:
            return proposal, len(reverted)
        # Every freeform boundary is locked, so an unresolvable conflict is rare.
        failed = bad.intersection(vertex_ids).difference(reverted)
        if not failed:
            break
        for pid in failed:
            ids = vertex_ids[pid]
            proposal[ids] = v[ids]
            patches[pid].params = original[pid]
        reverted.update(failed)
    for pid in vertex_ids:
        patches[pid].params = original[pid]
    return v.copy(), len(vertex_ids)


def fit_and_regularize_primitives(
    mesh: trimesh.Trimesh,
    config: OptimizationConfig,
    has_x_sym: bool = False,
    resolved_mode: Optional[str] = None,
) -> Tuple[trimesh.Trimesh, PrimitiveModel, Dict[str, Any]]:
    """Segment mesh into analytical primitives + freeform, apply GlobFit, and refit sharp intersections."""
    v = np.asarray(mesh.vertices, dtype=np.float64).copy()
    f = np.asarray(mesh.faces, dtype=np.int64)
    n_f = len(f)
    diag = max(float(np.linalg.norm(mesh.extents)), 1e-6)
    areas = np.asarray(mesh.area_faces, dtype=np.float64)
    total_area = max(float(np.sum(areas)), 1e-9)

    eff_mode = (resolved_mode or config.mode or "auto").strip().lower()
    is_organic = eff_mode == "organic"

    labels, n_patches = _segment_patches(mesh, break_angle_deg=config.patch_break_angle_deg)
    cap_plane = 1.4 if eff_mode == "hard-surface" else (0.45 if is_organic else 0.75)
    plane_tol = min(config.plane_rms_ratio * diag, cap_plane)
    if is_organic:
        plane_tol = min(plane_tol, 0.0022 * diag)
    cyl_tol = config.cyl_rms_ratio * diag
    quadric_rms_lim = min(cyl_tol, 0.0012 * diag) if is_organic else cyl_tol
    quadric_p95_lim = min(2.8 * cyl_tol, 0.0025 * diag) if is_organic else (2.8 * cyl_tol)
    min_patch_area = config.min_patch_area_ratio * total_area
    max_p90_normal = 8.0 if eff_mode == "hard-surface" else (5.0 if is_organic else 6.5)

    patches: Dict[int, PrimitivePatch] = {}
    face_centers = np.asarray(mesh.triangles_center, dtype=np.float64)
    face_normals = np.asarray(mesh.face_normals, dtype=np.float64)

    for pid in range(n_patches):
        f_idx = np.where(labels == pid)[0]
        if len(f_idx) == 0:
            continue
        p_area = float(np.sum(areas[f_idx]))
        v_idx = np.unique(f[f_idx].ravel())
        pts = v[v_idx]

        if not config.enable_primitives or p_area < min_patch_area or len(f_idx) < 8:
            patches[pid] = PrimitivePatch(patch_id=pid, ptype="freeform", face_indices=f_idx, area=p_area)
            continue

        # 1. Try Plane with strict normal tightness + zero-dome-sag gate
        pn, pd, p_rms, p_p95 = _fit_plane(pts, face_normals[f_idx], areas[f_idx])
        if _is_truly_planar(v, f, f_idx, face_normals, pn, pd, p_rms, p_p95, plane_tol, max_p90_normal_deg=max_p90_normal):
            patches[pid] = PrimitivePatch(
                patch_id=pid,
                ptype="plane",
                face_indices=f_idx,
                area=p_area,
                rms_before=p_rms,
                params={"normal": pn, "offset": pd},
            )
            continue

        # 2. Try Cylinder / Sphere / Cone and pick the lowest valid RMS fit
        candidates: List[Tuple[float, str, Dict[str, Any]]] = []
        cyl = _fit_cylinder(pts, face_centers[f_idx], face_normals[f_idx], areas[f_idx], diag)
        if cyl is not None and cyl["rms"] <= quadric_rms_lim and cyl["p95"] <= quadric_p95_lim and cyl["rms"] < 0.7 * p_rms:
            candidates.append(
                (
                    cyl["rms"],
                    "cylinder",
                    {
                        "axis": cyl["axis"],
                        "center": cyl["center"],
                        "radius": cyl["radius"],
                        "outward": cyl["outward"],
                    },
                )
            )

        sph = _fit_sphere(pts, face_centers[f_idx], face_normals[f_idx], diag)
        if sph is not None and sph["rms"] <= quadric_rms_lim and sph["p95"] <= quadric_p95_lim and sph["rms"] < 0.7 * p_rms:
            candidates.append(
                (
                    sph["rms"],
                    "sphere",
                    {
                        "center": sph["center"],
                        "radius": sph["radius"],
                        "outward": sph["outward"],
                    },
                )
            )

        cone = _fit_cone(pts, face_centers[f_idx], face_normals[f_idx], areas[f_idx], diag)
        if cone is not None and cone["rms"] <= quadric_rms_lim and cone["p95"] <= quadric_p95_lim and cone["rms"] < 0.7 * p_rms:
            candidates.append(
                (
                    cone["rms"],
                    "cone",
                    {
                        "apex": cone["apex"],
                        "axis": cone["axis"],
                        "half_angle": cone["half_angle"],
                        "outward": cone["outward"],
                    },
                )
            )

        if candidates:
            candidates.sort(key=lambda t: t[0])
            best_rms, best_type, best_params = candidates[0]
            patches[pid] = PrimitivePatch(
                patch_id=pid,
                ptype=best_type,
                face_indices=f_idx,
                area=p_area,
                rms_before=best_rms,
                params=best_params,
            )
        else:
            patches[pid] = PrimitivePatch(patch_id=pid, ptype="freeform", face_indices=f_idx, area=p_area)

    # 2a. Sub-patch plane extraction inside large freeform patches bridged by soft fillets/chamfers
    adj = np.asarray(mesh.face_adjacency, dtype=np.int64)
    if config.enable_primitives and len(adj) > 0:
        large_free = [pid for pid, p in patches.items() if p.ptype == "freeform" and p.area >= 0.06 * total_area]
        next_pid = (max(patches.keys()) + 1) if patches else 0
        cos_sub = np.cos(np.radians(8.0 if config.mode == "hard-surface" else 6.5))
        # Build fast global edge lookup for connected components inside subsets
        for fid in large_free:
            fp = patches[fid]
            rem_mask = np.zeros(n_f, dtype=bool)
            rem_mask[fp.face_indices] = True
            for _ in range(12):
                cur_faces = np.where(rem_mask)[0]
                if len(cur_faces) < 20 or float(np.sum(areas[cur_faces])) < min_patch_area:
                    break
                # Find dominant normal direction via quantized histogram / weighted top face directions
                cf_n = face_normals[cur_faces]
                cf_a = areas[cur_faces]
                # Sample up to 36 high-area seed directions
                order_cf = np.argsort(-cf_a)
                seeds = cur_faces[order_cf[:: max(1, len(order_cf) // 36)][:36]]
                best_comp = None
                best_area = 0.0
                best_params = None

                for sf_i in seeds:
                    ref_n = face_normals[sf_i]
                    aligned_mask = rem_mask & ((face_normals @ ref_n) >= cos_sub)
                    if float(np.sum(areas[aligned_mask])) < min_patch_area:
                        continue
                    # Distance consistency to plane through seed centroid
                    ref_d = float(np.dot(face_centers[sf_i], ref_n))
                    on_p_mask = aligned_mask & (np.abs((face_centers @ ref_n) - ref_d) <= 1.8 * plane_tol)
                    if float(np.sum(areas[on_p_mask])) < min_patch_area:
                        continue
                    # Extract connected component(s) within on_p_mask
                    sub_e = adj[on_p_mask[adj[:, 0]] & on_p_mask[adj[:, 1]]]
                    if len(sub_e) == 0:
                        continue
                    rows = np.concatenate([sub_e[:, 0], sub_e[:, 1]])
                    cols = np.concatenate([sub_e[:, 1], sub_e[:, 0]])
                    g = csr_matrix((np.ones(len(rows), dtype=np.int8), (rows, cols)), shape=(n_f, n_f))
                    _, comp_lbl = connected_components(g, directed=False, return_labels=True)
                    c_faces = np.where(on_p_mask & (comp_lbl == comp_lbl[sf_i]))[0]
                    c_area = float(np.sum(areas[c_faces]))
                    req_sub_area = min_patch_area if eff_mode == "hard-surface" else max(min_patch_area * 1.8, 0.025 * total_area)
                    if c_area > best_area and c_area >= req_sub_area and len(c_faces) >= 12:
                        c_v = v[np.unique(f[c_faces].ravel())]
                        pn, pd, p_rms, p_p95 = _fit_plane(c_v, face_normals[c_faces], areas[c_faces])
                        if _is_truly_planar(v, f, c_faces, face_normals, pn, pd, p_rms, p_p95, plane_tol, max_p90_normal_deg=max_p90_normal):
                            if eff_mode == "hard-surface" or p_rms <= 0.55 * plane_tol:
                                best_area = c_area
                                best_comp = c_faces
                                best_params = (pn, pd, p_rms)

                if best_comp is None:
                    break
                pn, pd, p_rms = best_params
                labels[best_comp] = next_pid
                patches[next_pid] = PrimitivePatch(
                    patch_id=next_pid,
                    ptype="plane",
                    face_indices=best_comp,
                    area=best_area,
                    rms_before=p_rms,
                    params={"normal": pn, "offset": pd},
                )
                next_pid += 1
                rem_mask[best_comp] = False

            leftover = np.where(rem_mask)[0]
            if len(leftover) == 0:
                del patches[fid]
            else:
                patches[fid].face_indices = leftover
                patches[fid].area = float(np.sum(areas[leftover]))

    # 2a-cyl. Sub-patch cylindrical bore/boss extraction inside remaining freeform patches
    if config.enable_primitives and len(adj) > 0:
        large_free_cyl = [
            pid for pid, p in list(patches.items())
            if p.ptype == "freeform" and p.area >= max(min_patch_area, 0.03 * total_area)
        ]
        next_pid = (max(patches.keys()) + 1) if patches else 0
        canon_cyl_axes = [
            np.array([1.0, 0.0, 0.0], dtype=np.float64),
            np.array([0.0, 1.0, 0.0], dtype=np.float64),
            np.array([0.0, 0.0, 1.0], dtype=np.float64),
        ]
        for fid in large_free_cyl:
            if fid not in patches:
                continue
            fp = patches[fid]
            rem_mask = np.zeros(n_f, dtype=bool)
            rem_mask[fp.face_indices] = True

            # Add up to 3 local SVD normal-nullspace axes from high-area face neighborhoods for oblique bores
            cand_axes: List[np.ndarray] = list(canon_cyl_axes)
            cur_f_all = np.where(rem_mask)[0]
            if len(cur_f_all) >= 24:
                sub_e_all = adj[rem_mask[adj[:, 0]] & rem_mask[adj[:, 1]]]
                if len(sub_e_all) > 0:
                    order_c = np.argsort(-areas[cur_f_all])
                    seed_cands = cur_f_all[order_c[:: max(1, len(order_c) // 6)][:6]]
                    added_svd = 0
                    for sf_c in seed_cands:
                        ring = np.array([sf_c], dtype=np.int64)
                        for _ in range(2):
                            m_edge = np.isin(sub_e_all[:, 0], ring) | np.isin(sub_e_all[:, 1], ring)
                            if np.any(m_edge):
                                ring = np.unique(np.concatenate([ring, sub_e_all[m_edge].ravel()]))
                        if len(ring) >= 12:
                            wn = face_normals[ring] * np.sqrt(areas[ring, None])
                            _, sv, vt = np.linalg.svd(wn, full_matrices=False)
                            if sv[1] >= 0.14 * max(sv[0], 1e-12):
                                ax_s = vt[-1] / max(float(np.linalg.norm(vt[-1])), 1e-15)
                                if not any(abs(float(np.dot(ax_s, ex))) > 0.996 for ex in cand_axes):
                                    cand_axes.append(ax_s)
                                    added_svd += 1
                                    if added_svd >= 3:
                                        break

            for cand_ax in cand_axes:
                ortho_mask = rem_mask & (np.abs(face_normals @ cand_ax) <= 0.22)
                if float(np.sum(areas[ortho_mask])) < min_patch_area:
                    continue
                sub_e = adj[ortho_mask[adj[:, 0]] & ortho_mask[adj[:, 1]]]
                if len(sub_e) == 0:
                    continue
                rows = np.concatenate([sub_e[:, 0], sub_e[:, 1]])
                cols = np.concatenate([sub_e[:, 1], sub_e[:, 0]])
                g = csr_matrix((np.ones(len(rows), dtype=np.int8), (rows, cols)), shape=(n_f, n_f))
                n_comp_c, comp_lbl = connected_components(g, directed=False, return_labels=True)
                ortho_idx = np.where(ortho_mask)[0]
                lbl_vals, lbl_counts = np.unique(comp_lbl[ortho_idx], return_counts=True)
                comp_sizes = sorted(zip(lbl_vals.tolist(), lbl_counts.tolist()), key=lambda x: -x[1])
                for cl, cnt in comp_sizes[:16]:
                    if cnt < 16:
                        continue
                    c_faces = ortho_idx[comp_lbl[ortho_idx] == cl]
                    c_faces = c_faces[rem_mask[c_faces]]
                    if len(c_faces) < 16:
                        continue
                    c_area = float(np.sum(areas[c_faces]))
                    if c_area < min_patch_area:
                        continue
                    c_v = v[np.unique(f[c_faces].ravel())]
                    pn, pd, p_rms, p_p95 = _fit_plane(c_v, face_normals[c_faces], areas[c_faces])
                    if _is_truly_planar(v, f, c_faces, face_normals, pn, pd, p_rms, p_p95, plane_tol, max_p90_normal_deg=max_p90_normal):
                        continue
                    cyl = _fit_cylinder(c_v, face_centers[c_faces], face_normals[c_faces], areas[c_faces], diag)
                    if cyl is not None and cyl["rms"] <= quadric_rms_lim and cyl["p95"] <= quadric_p95_lim and cyl["rms"] < 0.7 * p_rms:
                        labels[c_faces] = next_pid
                        patches[next_pid] = PrimitivePatch(
                            patch_id=next_pid,
                            ptype="cylinder",
                            face_indices=c_faces,
                            area=c_area,
                            rms_before=cyl["rms"],
                            params={
                                "axis": cyl["axis"],
                                "center": cyl["center"],
                                "radius": cyl["radius"],
                                "outward": cyl["outward"],
                            },
                        )
                        next_pid += 1
                        rem_mask[c_faces] = False

            leftover_cyl = np.where(rem_mask)[0]
            if len(leftover_cyl) == 0:
                del patches[fid]
            else:
                patches[fid].face_indices = leftover_cyl
                patches[fid].area = float(np.sum(areas[leftover_cyl]))

    # 2b. Coplanar / Coaxial small-patch absorption pass (unites boundary slivers back into parent planes/cylinders)
    if config.enable_primitives and len(adj) > 0:
        cos_absorb = np.cos(np.radians(18.0))
        plane_absorb_tol = 2.4 * plane_tol
        cyl_absorb_tol = 2.4 * cyl_tol
        l0 = labels[adj[:, 0]]
        l1 = labels[adj[:, 1]]
        cross = l0 != l1
        neighbors: Dict[int, set] = {}
        for a_id, b_id in zip(l0[cross].tolist(), l1[cross].tolist()):
            neighbors.setdefault(a_id, set()).add(b_id)
            neighbors.setdefault(b_id, set()).add(a_id)

        free_ids = [pid for pid, p in patches.items() if p.ptype == "freeform"]
        for fid in free_ids:
            fp = patches[fid]
            if fp.area >= min_patch_area * 2.5:
                continue
            cand_parents = [patches[nid] for nid in neighbors.get(fid, ()) if nid in patches and patches[nid].ptype in ("plane", "cylinder")]
            if not cand_parents:
                continue
            cand_parents.sort(key=lambda p: -p.area)
            fp_v = v[np.unique(f[fp.face_indices].ravel())]
            fp_n = face_normals[fp.face_indices]
            for parent in cand_parents:
                if parent.ptype == "plane":
                    pn = parent.params["normal"]
                    pd = float(parent.params["offset"])
                    max_d = float(np.max(np.abs((fp_v @ pn) - pd)))
                    mean_cos = float(np.mean(fp_n @ pn))
                    if max_d <= plane_absorb_tol and mean_cos >= cos_absorb:
                        labels[fp.face_indices] = parent.patch_id
                        parent.face_indices = np.concatenate([parent.face_indices, fp.face_indices])
                        parent.area += fp.area
                        del patches[fid]
                        break
                elif parent.ptype == "cylinder":
                    ax = parent.params["axis"]
                    cen = parent.params["center"]
                    rad = float(parent.params["radius"])
                    diff = fp_v - cen
                    perp = diff - ((diff @ ax)[:, None] * ax[None, :])
                    max_d = float(np.max(np.abs(np.linalg.norm(perp, axis=1) - rad)))
                    if max_d <= cyl_absorb_tol:
                        labels[fp.face_indices] = parent.patch_id
                        parent.face_indices = np.concatenate([parent.face_indices, fp.face_indices])
                        parent.area += fp.area
                        del patches[fid]
                        break

        # Refit absorbed analytical patches cleanly before GlobFit
        for p in patches.values():
            if p.ptype == "plane":
                p_v = v[np.unique(f[p.face_indices].ravel())]
                pn, pd, _, _ = _fit_plane(p_v, face_normals[p.face_indices], areas[p.face_indices])
                p.params["normal"] = pn
                p.params["offset"] = pd

    # Preserve local measured geometry before proposing global constraints.
    vertex_ids, original = {}, {}
    guard = {"unsupported_quadrics": 0, "rejected_snaps": 0, "reverted_projections": 0}
    for p in patches.values():
        if p.ptype != "freeform":
            ids = np.unique(f[p.face_indices].ravel())
            p.rms_before = _patch_rms(v[ids], p)
            if not _supports_quadric(p, face_centers, face_normals, areas, diag):
                p.ptype, p.params = "freeform", {}
                guard["unsupported_quadrics"] += 1
                continue
            vertex_ids[p.patch_id] = ids
            original[p.patch_id] = p.params.copy()

    # 3. GlobFit Regularization
    globfit_stats = _apply_globfit(patches, mesh, config, has_x_sym=has_x_sym) if config.enable_primitives else {}
    for pid, ids in vertex_ids.items():
        p = patches[pid]
        # Protect intentional draft angles and stepped levels, including very
        # flat panels where even a sub-degree snap introduces visible rippling.
        if _patch_rms(v[ids], p) > 1.15 * p.rms_before + 1e-8:
            p.params = original[pid]
            guard["rejected_snaps"] += 1

    # 4. Guided projection & exact analytical intersection edge refitting
    if config.enable_primitives and any(p.ptype != "freeform" for p in patches.values()):
        # Build vertex -> incident unique patch IDs
        v_patches: List[set] = [set() for _ in range(len(v))]
        for fi in range(n_f):
            pid = int(labels[fi])
            for vi in f[fi]:
                v_patches[vi].add(pid)

        # Ring counts cause discontinuous displacements on irregularly simplified
        # meshes. Blend over a physical distance and lock smooth patch seams.
        seam = labels[adj[:, 0]] != labels[adj[:, 1]]
        free_faces = np.isin(labels, [pid for pid, p in patches.items() if p.ptype == "freeform"])
        sharp = mesh.face_adjacency_angles >= np.radians(config.crease_angle_deg)
        # A short ridge can be reached around its ends and stay inside one
        # segment. Keep its crest even when both faces share a plane label.
        plane = np.isin(labels[adj[:, 0]], [pid for pid, p in patches.items() if p.ptype == "plane"])
        lock = (seam & (free_faces[adj].any(axis=1) | ~sharp)) | (~seam & sharp & plane)
        boundary = np.unique(mesh.face_adjacency_edges[lock])
        weights = np.ones(len(v))
        if len(boundary):
            t = np.minimum(cKDTree(v[boundary]).query(v)[0] / (0.02 * diag), 1.0)
            weights = t * t * (3.0 - 2.0 * t)

        max_proj_mm = max(2.8 * cyl_tol, 0.015 * diag)
        strength = float(config.project_strength)
        v_new = v.copy()
        cos_crease_proj = float(np.cos(np.radians(max(22.0, 0.72 * float(config.crease_angle_deg)))))

        for vi, pset in enumerate(v_patches):
            if not pset:
                continue
            analyt = [
                patches[pid]
                for pid in pset
                if patches[pid].ptype != "freeform" and (not is_organic or patches[pid].ptype == "plane")
            ]
            has_freeform = any(patches[pid].ptype == "freeform" for pid in pset)
            if not analyt:
                continue
            feather = weights[vi]
            if has_freeform or feather <= 1e-6:
                continue
            if len(analyt) == 1:
                proj = _project_point_to_primitive(v[vi], analyt[0])
                w = strength * feather
            else:
                if len(analyt) > 3:
                    analyt = sorted(analyt, key=lambda x: -x.area)[:3]
                norms_a = [_primitive_local_normal(v[vi], p) for p in analyt]
                min_dot = min(
                    float(np.dot(norms_a[ia], norms_a[ib]))
                    for ia in range(len(norms_a))
                    for ib in range(ia + 1, len(norms_a))
                )
                if min_dot <= cos_crease_proj:
                    inter = _intersect_planes_or_alternating(v[vi], analyt)
                    if inter is None:
                        continue
                    proj = inter
                    w = strength * feather
                else:
                    # Nearly tangential adjacent patches: area-weighted smooth blend instead of ill-conditioned intersection
                    tot_w = max(sum(p.area for p in analyt), 1e-9)
                    proj = sum(p.area * _project_point_to_primitive(v[vi], p) for p in analyt) / tot_w
                    w = strength * feather

            delta = proj - v[vi]
            dlen = float(np.linalg.norm(delta))
            local_cap = min(max_proj_mm, max(2.4 * max(p.rms_before for p in analyt) + 0.12, 1.6 * cyl_tol))
            if dlen > local_cap:
                delta = delta * (local_cap / dlen)
            v_new[vi] = v[vi] + w * delta

        v, guard["reverted_projections"] = _guard_projection(
            mesh, v_new, patches, labels, vertex_ids, original, config.crease_angle_deg)

    out = trimesh.Trimesh(vertices=v, faces=f, process=False)
    out.fix_normals()

    # Compute post-regularization RMS
    plane_rms_b, plane_rms_a = [], []
    cyl_rms_b, cyl_rms_a = [], []
    counts = {"plane": 0, "cylinder": 0, "sphere": 0, "cone": 0, "freeform": 0}
    analyt_area = 0.0
    for p in patches.values():
        counts[p.ptype] += 1
        if p.ptype != "freeform":
            analyt_area += p.area
            p_v = v[np.unique(f[p.face_indices].ravel())]
            p.rms_after = _patch_rms(p_v, p)
            if p.ptype == "plane":
                plane_rms_b.append(p.rms_before)
                plane_rms_a.append(p.rms_after)
            elif p.ptype == "cylinder":
                cyl_rms_b.append(p.rms_before)
                cyl_rms_a.append(p.rms_after)

    prim_model = PrimitiveModel(face_patch_ids=labels, patches=patches)
    meta = {
        "n_patches_total": len(patches),
        "counts": counts,
        "analytical_area_pct": float(100.0 * analyt_area / total_area),
        "plane_rms_before_mm": float(np.mean(plane_rms_b)) if plane_rms_b else 0.0,
        "plane_rms_after_mm": float(np.mean(plane_rms_a)) if plane_rms_a else 0.0,
        "cyl_rms_before_mm": float(np.mean(cyl_rms_b)) if cyl_rms_b else 0.0,
        "cyl_rms_after_mm": float(np.mean(cyl_rms_a)) if cyl_rms_a else 0.0,
        "globfit": globfit_stats,
        "surface_guard": guard,
    }
    return out, prim_model, meta
