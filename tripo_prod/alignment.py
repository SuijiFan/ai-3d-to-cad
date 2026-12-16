"""Stage 2: Ground plane leveling, bilateral symmetry recovery, ground seating, and exact manifold symmetrization."""

from __future__ import annotations

from typing import Any, Dict, Optional, Tuple

import manifold3d as m3d
import numpy as np
from scipy.optimize import minimize
from scipy.spatial import cKDTree
import trimesh

from .config import OptimizationConfig
from .preprocess import from_manifold, to_manifold


def _rodrigues_align(vec_from: np.ndarray, vec_to: np.ndarray) -> np.ndarray:
    """Return 4x4 rotation matrix aligning unit vector vec_from to vec_to."""
    a = vec_from / np.maximum(np.linalg.norm(vec_from), 1e-12)
    b = vec_to / np.maximum(np.linalg.norm(vec_to), 1e-12)
    v = np.cross(a, b)
    c = float(np.clip(np.dot(a, b), -1.0, 1.0))
    s = float(np.linalg.norm(v))
    if s < 1e-9:
        if c > 0:
            return np.eye(4)
        ortho = np.array([1.0, 0.0, 0.0]) if abs(a[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
        axis = np.cross(a, ortho)
        axis /= np.linalg.norm(axis)
        return trimesh.transformations.rotation_matrix(np.pi, axis)
    K = np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])
    R3 = np.eye(3) + K + K @ K * ((1.0 - c) / (s * s))
    T = np.eye(4)
    T[:3, :3] = R3
    return T


def _estimate_ground_tilt_rotation(mesh: trimesh.Trimesh, max_tilt_deg: float) -> Tuple[np.ndarray, float]:
    """Find stable bottom resting plane via convex-hull support facets (handles both flat bases and multi-leg products)."""
    bounds = mesh.bounds
    z_min, z_max = float(bounds[0, 2]), float(bounds[1, 2])
    height = max(z_max - z_min, 1e-6)
    cos_lim = np.cos(np.radians(max_tilt_deg))
    target = np.array([0.0, 0.0, -1.0])

    # 1. Inspect downward convex hull facets near z_min (naturally spans across legs & flat bases!)
    try:
        hull = mesh.convex_hull
        hc = hull.triangles_center
        hn = hull.face_normals
        ha = hull.area_faces
        com_xy = mesh.center_mass[:2] if mesh.is_watertight else np.mean(mesh.vertices[:, :2], axis=0)
        cand = (hc[:, 2] <= z_min + 0.18 * height) & (hn[:, 2] <= -cos_lim)
        if np.any(cand):
            cand_idx = np.where(cand)[0]
            # Cluster nearly coplanar hull facets and pick the one closest to containing COM XY (with largest support area)
            best_score = -1e9
            best_n = None
            for idx in cand_idx:
                ref_n = hn[idx]
                copl = cand & ((hn @ ref_n) >= np.cos(np.radians(4.0)))
                grp_a = float(np.sum(ha[copl]))
                if grp_a < 1e-6:
                    continue
                grp_n = np.sum(hn[copl] * ha[copl, None], axis=0)
                grp_n /= np.maximum(np.linalg.norm(grp_n), 1e-12)
                # Bonus if COM XY lies inside convex hull of this facet group's vertices
                tri_pts = hull.vertices[hull.faces[copl]].reshape(-1, 3)[:, :2]
                in_hull_bonus = 2.0 if (
                    tri_pts[:, 0].min() <= com_xy[0] <= tri_pts[:, 0].max()
                    and tri_pts[:, 1].min() <= com_xy[1] <= tri_pts[:, 1].max()
                ) else 0.0
                score = in_hull_bonus + grp_a / max(float(hull.area), 1e-9) - 0.1 * (hc[idx, 2] - z_min) / height
                if score > best_score:
                    best_score = score
                    best_n = grp_n
            if best_n is not None:
                tilt_deg = float(np.degrees(np.arccos(np.clip(np.dot(best_n, target), -1.0, 1.0))))
                if 0.1 < tilt_deg <= max_tilt_deg:
                    return _rodrigues_align(best_n, target), tilt_deg
                if tilt_deg <= 0.1:
                    return np.eye(4), 0.0
    except Exception:
        pass

    # 2. Fallback to direct bottom-face area-weighted cluster
    centroids = mesh.triangles_center
    normals = mesh.face_normals
    areas = mesh.area_faces
    cand = (centroids[:, 2] <= z_min + 0.12 * height) & (normals[:, 2] <= -cos_lim)
    if not np.any(cand):
        return np.eye(4), 0.0
    avg_n = np.sum(normals[cand] * areas[cand, None], axis=0)
    norm_len = float(np.linalg.norm(avg_n))
    if norm_len < 1e-9:
        return np.eye(4), 0.0
    avg_n /= norm_len
    tilt_deg = float(np.degrees(np.arccos(np.clip(np.dot(avg_n, target), -1.0, 1.0))))
    if tilt_deg <= 0.1 or tilt_deg > max_tilt_deg:
        return np.eye(4), 0.0
    return _rodrigues_align(avg_n, target), tilt_deg


def _mirror_error_stats(
    pts: np.ndarray,
    tree: cKDTree,
    theta: float,
    x_shift: float,
    roll_rad: float,
) -> Tuple[float, float, float, float, float]:
    """Evaluate mean, p90, p95, p99, and p99.8 symmetric distance for plane defined by yaw theta, x_shift, and small roll."""
    c_t, s_t = np.cos(-theta), np.sin(-theta)
    x0 = pts[:, 0] * c_t - pts[:, 1] * s_t
    y0 = pts[:, 0] * s_t + pts[:, 1] * c_t
    z0 = pts[:, 2]

    if abs(roll_rad) > 1e-7:
        c_r, s_r = np.cos(roll_rad), np.sin(roll_rad)
        xr = x0 * c_r - z0 * s_r
        zr = x0 * s_r + z0 * c_r
        p_rot = np.column_stack([xr - x_shift, y0, zr])
    else:
        p_rot = np.column_stack([x0 - x_shift, y0, z0])

    # Mirror in rotated frame: x -> -x, then transform back to original frame
    p_mir = p_rot.copy()
    p_mir[:, 0] = -p_mir[:, 0]

    if abs(roll_rad) > 1e-7:
        p_mir[:, 0] += x_shift
        c_r, s_r = np.cos(-roll_rad), np.sin(-roll_rad)
        xm = p_mir[:, 0] * c_r - p_mir[:, 2] * s_r
        zm = p_mir[:, 0] * s_r + p_mir[:, 2] * c_r
        ym = p_mir[:, 1]
    else:
        xm = p_mir[:, 0] + x_shift
        ym = p_mir[:, 1]
        zm = p_mir[:, 2]

    c_p, s_p = np.cos(theta), np.sin(theta)
    p_back = np.column_stack([xm * c_p - ym * s_p, xm * s_p + ym * c_p, zm])
    dists, _ = tree.query(p_back, k=1)
    p90, p95, p99, p998 = np.percentile(dists, [90, 95, 99, 99.8])
    return float(np.mean(dists)), float(p90), float(p95), float(p99), float(p998)


def _mirror_error(pts: np.ndarray, tree: cKDTree, theta: float, x_shift: float, roll_rad: float) -> Tuple[float, float]:
    """Evaluate mean and p90 symmetric distance for plane defined by yaw theta, x_shift, and small roll."""
    m_d, p90_d, _, _, _ = _mirror_error_stats(pts, tree, theta, x_shift, roll_rad)
    return m_d, p90_d


def _find_symmetry_plane(mesh: trimesh.Trimesh, max_roll_deg: float = 5.0) -> Dict[str, Any]:
    """Search global bilateral symmetry plane (yaw in [0, pi), x_shift, small roll)."""
    n_pts = min(9000, max(2000, len(mesh.faces)))
    pts, _ = trimesh.sample.sample_surface(mesh, n_pts, seed=42)
    center_xy = np.mean(pts[:, :2], axis=0)
    pts_c = pts.copy()
    pts_c[:, :2] -= center_xy
    tree = cKDTree(pts_c)

    thetas = np.radians(np.arange(0.0, 180.0, 3.0))
    scores = []
    for th in thetas:
        mean_d, p90_d = _mirror_error(pts_c, tree, float(th), 0.0, 0.0)
        scores.append((mean_d, p90_d, float(th)))
    scores.sort(key=lambda t: t[0])

    best_params = (scores[0][2], 0.0, 0.0)
    best_mean, best_p90 = scores[0][0], scores[0][1]
    max_roll_rad = np.radians(max_roll_deg)

    # Fine refinement around top 2 local minima
    candidates = [scores[0][2]]
    for _, _, th in scores[1:]:
        diff = min(abs(th - candidates[0]), np.pi - abs(th - candidates[0]))
        if diff > np.radians(15.0):
            candidates.append(th)
            break

    for th0 in candidates:
        def obj(vec: np.ndarray) -> float:
            th, xs, rr = vec
            if abs(rr) > max_roll_rad:
                return 1e6 + abs(rr) * 1e4
            m_d, p_d = _mirror_error(pts_c, tree, float(th), float(xs), float(rr))
            return m_d + 0.15 * p_d

        res = minimize(
            obj,
            np.array([th0, 0.0, 0.0]),
            method="Nelder-Mead",
            options={"maxiter": 120, "xatol": 1e-4, "fatol": 1e-4},
        )
        m_d, p_d = _mirror_error(pts_c, tree, float(res.x[0]), float(res.x[1]), float(res.x[2]))
        # Tie-breaker: if two near-orthogonal planes have virtually equal mirror error, prefer placing wider extent along X
        diag_local = max(float(np.linalg.norm(mesh.extents)), 1e-6)
        if m_d + 0.006 * diag_local < best_mean:
            best_mean, best_p90 = m_d, p_d
            best_params = (float(res.x[0]), float(res.x[1]), float(res.x[2]))
        elif abs(m_d - best_mean) <= 0.006 * diag_local:
            # Measure rotated X span for candidate vs current best
            def x_span(theta_val: float) -> float:
                c_t, s_t = np.cos(-theta_val), np.sin(-theta_val)
                xr = pts_c[:, 0] * c_t - pts_c[:, 1] * s_t
                return float(np.max(xr) - np.min(xr))
            if x_span(float(res.x[0])) > x_span(best_params[0]) * 1.02:
                best_mean, best_p90 = m_d, p_d
                best_params = (float(res.x[0]), float(res.x[1]), float(res.x[2]))

    best_mean, best_p90, best_p95, best_p99, best_p998 = _mirror_error_stats(
        pts_c, tree, float(best_params[0]), float(best_params[1]), float(best_params[2])
    )
    diag = max(float(np.linalg.norm(mesh.extents)), 1e-6)
    return {
        "center_xy": center_xy,
        "yaw_rad": best_params[0],
        "x_shift": best_params[1],
        "roll_rad": best_params[2],
        "mean_dist_mm": best_mean,
        "p90_dist_mm": best_p90,
        "p95_dist_mm": best_p95,
        "p99_dist_mm": best_p99,
        "p998_dist_mm": best_p998,
        "mean_ratio": best_mean / diag,
        "p90_ratio": best_p90 / diag,
        "p95_ratio": best_p95 / diag,
        "p99_ratio": best_p99 / diag,
        "p998_ratio": best_p998 / diag,
    }


def _translation_matrix(tx: float, ty: float, tz: float) -> np.ndarray:
    T = np.eye(4, dtype=np.float64)
    T[:3, 3] = [float(tx), float(ty), float(tz)]
    return T


def _apply_symmetry_frame_with_matrix(mesh: trimesh.Trimesh, sym_info: Dict[str, Any]) -> Tuple[trimesh.Trimesh, np.ndarray]:
    """Transform mesh so detected symmetry plane aligns with X=0 and return the exact 4x4 transform."""
    out = mesh.copy()
    T = np.eye(4, dtype=np.float64)

    cx, cy = sym_info["center_xy"]
    T_cxy = _translation_matrix(-cx, -cy, 0.0)
    out.apply_translation([-cx, -cy, 0.0])
    T = T_cxy @ T

    # Rotate -yaw around Z
    Rz = trimesh.transformations.rotation_matrix(-sym_info["yaw_rad"], [0.0, 0.0, 1.0])
    out.apply_transform(Rz)
    T = Rz @ T

    # Apply small roll around Y if needed
    if abs(sym_info["roll_rad"]) > 1e-6:
        Ry = trimesh.transformations.rotation_matrix(sym_info["roll_rad"], [0.0, 1.0, 0.0])
        out.apply_transform(Ry)
        T = Ry @ T

    T_xs = _translation_matrix(-sym_info["x_shift"], 0.0, 0.0)
    out.apply_translation([-sym_info["x_shift"], 0.0, 0.0])
    T = T_xs @ T

    # Orient Y consistently: prefer functional control/display front at -Y for flat slabs, else +Y center-of-mass
    b = out.bounds
    y_mid = 0.5 * (b[0, 1] + b[1, 1])
    T_ym = _translation_matrix(0.0, -y_mid, 0.0)
    out.apply_translation([0.0, -y_mid, 0.0])
    T = T_ym @ T

    ext_o = np.asarray(out.extents, dtype=np.float64)
    flip_y_180 = bool(out.center_mass[1] < -1e-4)
    if float(ext_o[1]) <= 0.65 * max(float(ext_o[0]), 1e-6) and abs(float(out.center_mass[1])) <= 0.10 * max(float(ext_o[1]), 1e-6):
        fc_o = np.asarray(out.triangles_center, dtype=np.float64)
        fn_o = np.asarray(out.face_normals, dtype=np.float64)
        fa_o = np.asarray(out.area_faces, dtype=np.float64)
        if len(fc_o) > 0 and len(fa_o) == len(fc_o):
            neg_y_flat = float(np.sum(fa_o[(fc_o[:, 1] < 0.0) & (fn_o[:, 1] < -0.94)]))
            pos_y_flat = float(np.sum(fa_o[(fc_o[:, 1] > 0.0) & (fn_o[:, 1] > 0.94)]))
            if pos_y_flat > 2.2 * max(neg_y_flat, 25.0):
                # Large flat back faces +Y, so functional screen/controls already face -Y: keep as-is
                flip_y_180 = False
            elif neg_y_flat > 2.2 * max(pos_y_flat, 25.0):
                # Large flat back sits on -Y -> rotate 180 deg so screen/controls face -Y
                flip_y_180 = True

    if flip_y_180:
        Rz_pi = trimesh.transformations.rotation_matrix(np.pi, [0.0, 0.0, 1.0])
        out.apply_transform(Rz_pi)
        T = Rz_pi @ T
    return out, T


def _apply_symmetry_frame(mesh: trimesh.Trimesh, sym_info: Dict[str, Any]) -> trimesh.Trimesh:
    """Transform mesh so detected symmetry plane aligns with X=0 and center sits at origin XY."""
    out, _ = _apply_symmetry_frame_with_matrix(mesh, sym_info)
    return out


def _seat_on_ground(mesh: trimesh.Trimesh, flat_tol_mm: float) -> Tuple[trimesh.Trimesh, int]:
    """Translate min(z)=0 and flatten bottom support vertices within tolerance."""
    out = mesh.copy()
    z_min = float(out.bounds[0, 2])
    out.apply_translation([0.0, 0.0, -z_min])
    snapped = 0
    if flat_tol_mm > 0:
        v = np.asarray(out.vertices, dtype=np.float64).copy()
        vn = np.asarray(out.vertex_normals, dtype=np.float64)
        mask = (v[:, 2] <= flat_tol_mm) & (vn[:, 2] < -0.55)
        if np.any(mask):
            v_new = v.copy()
            v_new[mask, 2] = 0.0
            cand = trimesh.Trimesh(vertices=v_new, faces=out.faces, process=False)
            # Only commit if no degenerate/inverted faces were introduced
            if np.all(cand.area_faces > 1e-10):
                snapped = int(np.sum(mask))
                out = cand
                out.fix_normals()
    return out, snapped


def _enforce_manifold_symmetry(mesh: trimesh.Trimesh) -> Tuple[trimesh.Trimesh, Dict[str, Any]]:
    """Slice cleaner half at X=0 using manifold3d and mirror-union for exact bilateral symmetry."""
    man = to_manifold(mesh)
    if man is None:
        return mesh, {"applied": False, "reason": "non_manifold_input"}

    orig_vol = float(man.volume())
    # Evaluate which half (x >= 0 vs x <= 0) has lower normal noise / smoother surface
    fc = mesh.triangles_center
    n = mesh.face_normals
    adj = mesh.face_adjacency
    pos_score = 0.0
    neg_score = 0.0
    if len(adj) > 0:
        dots = np.clip(np.einsum("ij,ij->i", n[adj[:, 0]], n[adj[:, 1]]), -1.0, 1.0)
        ang = np.degrees(np.arccos(dots))
        mid_x = 0.5 * (fc[adj[:, 0], 0] + fc[adj[:, 1], 0])
        pos_m = mid_x > 0
        neg_m = mid_x < 0
        pos_score = float(np.mean(ang[pos_m])) if np.any(pos_m) else 1e9
        neg_score = float(np.mean(ang[neg_m])) if np.any(neg_m) else 1e9

    keep_positive = pos_score <= neg_score
    normal = [1.0, 0.0, 0.0] if keep_positive else [-1.0, 0.0, 0.0]

    try:
        half = man.trim_by_plane(normal, 0.0)
        mirrored = half.mirror([1.0, 0.0, 0.0])
        sym_man = half + mirrored
        if sym_man.status() != m3d.Error.NoError or sym_man.num_tri() == 0:
            return mesh, {"applied": False, "reason": "manifold_union_error"}
        sym_vol = float(sym_man.volume())
        if orig_vol > 1e-9 and not (0.85 <= (sym_vol / orig_vol) <= 1.15):
            return mesh, {
                "applied": False,
                "reason": "volume_mismatch",
                "orig_vol": orig_vol,
                "sym_vol": sym_vol,
            }
        sym_mesh = from_manifold(sym_man)
        return sym_mesh, {
            "applied": True,
            "kept_half": "+X" if keep_positive else "-X",
            "volume_ratio": float(sym_vol / max(orig_vol, 1e-9)),
        }
    except Exception as exc:
        return mesh, {"applied": False, "reason": str(exc)}


def align_and_symmetrize(
    mesh: trimesh.Trimesh,
    config: OptimizationConfig,
    resolved_mode: Optional[str] = None,
) -> Tuple[trimesh.Trimesh, Dict[str, Any]]:
    """Level bottom support, align bilateral symmetry plane to X=0, seat on Z=0, and mirror if genuinely symmetric."""
    cur = mesh.copy()
    T_align = np.eye(4, dtype=np.float64)

    # 1. Ground plane leveling
    T_level, tilt_deg = _estimate_ground_tilt_rotation(cur, max_tilt_deg=config.level_max_tilt_deg)
    if tilt_deg > 0.1:
        cur.apply_transform(T_level)
        T_align = T_level @ T_align

    # 2. Symmetry plane search & frame alignment
    sym_info = _find_symmetry_plane(cur, max_roll_deg=5.0)
    cur, T_sym = _apply_symmetry_frame_with_matrix(cur, sym_info)
    T_align = T_sym @ T_align

    # 3. Ground seating & bottom vertex flattening
    snapped_ground = 0
    z_shift_1 = -float(cur.bounds[0, 2])
    if config.seat_ground:
        cur, snapped_ground = _seat_on_ground(cur, flat_tol_mm=config.ground_flat_tol_mm)
    else:
        cur.apply_translation([0.0, 0.0, z_shift_1])
    T_align = _translation_matrix(0.0, 0.0, z_shift_1) @ T_align

    # 4. Decide and enforce bilateral symmetry with P95/P99 tail asymmetry guard
    eff_mode = (resolved_mode or config.mode or "auto").strip().lower()
    if eff_mode == "auto":
        # Lightweight sharp-dihedral check when align_and_symmetrize is invoked directly with mode="auto"
        try:
            if len(cur.faces) <= 40000 and len(cur.face_adjacency_angles) > 0:
                sh_r = float(np.mean(cur.face_adjacency_angles > np.radians(28.0)))
                eff_mode = "organic" if sh_r < 0.012 else "hybrid"
            else:
                eff_mode = "hybrid"
        except Exception:
            eff_mode = "hybrid"

    if eff_mode == "organic":
        mean_lim = min(float(config.sym_auto_mean_ratio), 0.0081)
        p90_lim = min(float(config.sym_auto_p90_ratio), 0.0135)
        p95_lim = 0.0151
        p99_lim = 0.0225
        p998_lim = 0.0225
    else:
        mean_lim = min(float(config.sym_auto_mean_ratio), 0.0150)
        p90_lim = min(float(config.sym_auto_p90_ratio), 0.0220)
        p95_lim = 0.0240
        p99_lim = 0.0340
        p998_lim = 0.0420

    p95_r = max(float(sym_info["p95_ratio"]), 1e-6)
    p99_r = float(sym_info["p99_ratio"])
    p998_r = float(sym_info["p998_ratio"])
    # Preserve genuine localized asymmetric functional clusters (<5% area such as D-pad vs ABXY/thumbstick)
    localized_feature_spike = bool(
        p998_r >= 0.0225 and ((p998_r / p95_r) >= 2.35 or (p99_r / p95_r) >= 1.75)
    )

    auto_tail_pass = (
        sym_info["mean_ratio"] <= mean_lim
        and sym_info["p90_ratio"] <= p90_lim
        and sym_info["p95_ratio"] <= p95_lim
        and sym_info["p99_ratio"] <= p99_lim
        and sym_info["p998_ratio"] <= p998_lim
        and (not localized_feature_spike)
    )
    should_sym = (config.symmetry == "force") or (config.symmetry == "auto" and auto_tail_pass)
    skip_reason = None
    if config.symmetry == "off":
        skip_reason = "symmetry_off"
    elif not should_sym:
        prefix = "localized_control_asymmetry_preserved" if localized_feature_spike else "asymmetric_tail_preserved"
        skip_reason = (
            f"{prefix}(mode={eff_mode},mean={sym_info['mean_ratio']:.4f},"
            f"p95={sym_info['p95_ratio']:.4f},p99={sym_info['p99_ratio']:.4f},p998={sym_info['p998_ratio']:.4f})"
        )

    sym_enforce_meta: Dict[str, Any] = {"applied": False, "reason": skip_reason or "skipped_by_mode_or_threshold"}
    if should_sym and config.symmetry != "off":
        cur, sym_enforce_meta = _enforce_manifold_symmetry(cur)
        # Ensure still seated cleanly at z=0
        if sym_enforce_meta.get("applied") and config.seat_ground:
            dz2 = -float(cur.bounds[0, 2])
            cur.apply_translation([0.0, 0.0, dz2])
            T_align = _translation_matrix(0.0, 0.0, dz2) @ T_align

    # Re-verify final mirror error after alignment & symmetry (fast subsampled check on dense meshes)
    m_verts = cur.vertices.copy()
    m_verts[:, 0] = -m_verts[:, 0]
    eval_v = m_verts if len(m_verts) <= 3000 else m_verts[np.linspace(0, len(m_verts) - 1, 3000, dtype=int)]
    has_embree = bool(getattr(trimesh.ray, "has_embree", False))
    if len(cur.faces) <= 35000 or has_embree:
        try:
            _, v2m_dists, _ = trimesh.proximity.closest_point(cur, eval_v)
        except Exception:
            pts_final, _ = trimesh.sample.sample_surface(cur, min(60000, max(800, len(cur.faces))), seed=7)
            v2m_dists, _ = cKDTree(pts_final).query(eval_v, k=1)
    else:
        v_ref = (
            cur.vertices
            if len(cur.vertices) <= 400000
            else cur.vertices[np.linspace(0, len(cur.vertices) - 1, 200000, dtype=int)]
        )
        s_pts, _ = trimesh.sample.sample_surface(cur, min(40000, len(cur.faces)), seed=7)
        ref_cloud = np.vstack([np.asarray(v_ref, dtype=np.float64), np.asarray(s_pts, dtype=np.float64)])
        v2m_dists, _ = cKDTree(ref_cloud).query(eval_v, k=1)

    meta = {
        "level_tilt_corrected_deg": float(tilt_deg),
        "detected_yaw_deg": float(np.degrees(sym_info["yaw_rad"])),
        "pre_sym_mean_dist_mm": float(sym_info["mean_dist_mm"]),
        "pre_sym_mean_ratio": float(sym_info["mean_ratio"]),
        "pre_sym_p90_ratio": float(sym_info["p90_ratio"]),
        "pre_sym_p95_ratio": float(sym_info["p95_ratio"]),
        "pre_sym_p99_ratio": float(sym_info["p99_ratio"]),
        "pre_sym_p998_ratio": float(sym_info["p998_ratio"]),
        "post_sym_mean_dist_mm": float(np.mean(v2m_dists)),
        "post_sym_p90_dist_mm": float(np.percentile(v2m_dists, 90)),
        "ground_vertices_snapped": snapped_ground,
        "symmetry_enforced": bool(sym_enforce_meta.get("applied", False)),
        "skip_reason": None if sym_enforce_meta.get("applied", False) else sym_enforce_meta.get("reason"),
        "symmetry_details": sym_enforce_meta,
        "align_matrix": T_align.tolist(),
    }
    return cur, meta
