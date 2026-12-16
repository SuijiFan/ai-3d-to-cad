"""Stage 5: Manufacturing & 3D-printing conditioning (watertight manifold, SDF hollowing, DFM audit)."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import fast_simplification
import manifold3d as m3d
import numpy as np
from scipy.ndimage import distance_transform_edt, gaussian_filter, label, maximum_filter, zoom
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from shapely.geometry import MultiPoint, Point
import trimesh

from .blender_backend import run_blender_sdf_shell
from .config import OptimizationConfig
from .diagnostics import build_distance_proxy
from .preprocess import from_manifold, to_manifold, vtk_isosurface, vtk_voxelize_solid


def punch_paired_drain_and_vent_holes(
    mesh: trimesh.Trimesh,
    wall_mm: float = 3.0,
    hole_diam_mm: float = 4.5,
) -> Tuple[trimesh.Trimesh, Dict[str, Any]]:
    """Punch paired bottom drain hole and top/rear vent hole through a closed hollow shell for SLA/SLS escape."""
    man = to_manifold(mesh)
    if man is None or len(mesh.faces) == 0:
        return mesh.copy(), {"holes_added": 0, "reason": "invalid_manifold"}

    bmin, bmax = mesh.bounds
    ext = bmax - bmin
    cx, cy = 0.5 * float(bmin[0] + bmax[0]), 0.5 * float(bmin[1] + bmax[1])
    r = max(float(hole_diam_mm) * 0.5, 1.2)
    depth = max(float(wall_mm) * 3.0, 6.0)

    drain_cyl = m3d.Manifold.cylinder(depth, r, r, 36, True).translate([cx, cy, float(bmin[2]) + float(wall_mm) * 0.5])
    vent_xy = (cx, cy + 0.22 * float(ext[1]))
    vent_z = float(bmax[2]) - float(wall_mm) * 0.5
    try:
        v_arr = np.asarray(mesh.vertices, dtype=np.float64)
        near_m = (np.abs(v_arr[:, 0] - vent_xy[0]) <= max(r * 2.5, 4.0)) & (
            np.abs(v_arr[:, 1] - vent_xy[1]) <= max(r * 2.5, 4.0)
        )
        if np.any(near_m):
            vent_z = float(np.max(v_arr[near_m, 2])) - float(wall_mm) * 0.5
        else:
            ray_p = build_distance_proxy(mesh, max_exact_faces=12000)
            locs, _, _ = ray_p.ray.intersects_location(
                ray_origins=np.array([[vent_xy[0], vent_xy[1], float(bmax[2]) + 10.0]]),
                ray_directions=np.array([[0.0, 0.0, -1.0]]),
                multiple_hits=False,
            )
            if len(locs) > 0:
                vent_z = float(locs[0][2]) - float(wall_mm) * 0.5
    except Exception:
        pass
    vent_cyl = m3d.Manifold.cylinder(depth, r * 0.85, r * 0.85, 32, True).translate([vent_xy[0], vent_xy[1], vent_z])

    res = man - drain_cyl - vent_cyl
    if res.status() != m3d.Error.NoError or res.num_tri() == 0:
        return mesh.copy(), {"holes_added": 0, "reason": "boolean_error"}

    out_mesh = from_manifold(res)
    return out_mesh, {
        "holes_added": 2,
        "hole_diam_mm": float(hole_diam_mm),
        "drain_xy_mm": [cx, cy],
        "vent_xyz_mm": [float(vent_xy[0]), float(vent_xy[1]), float(vent_z)],
        "watertight": bool(out_mesh.is_watertight),
    }


def prune_trapped_internal_cavities(
    mesh: trimesh.Trimesh,
    min_void_volume_mm3: float = 0.05,
) -> Tuple[trimesh.Trimesh, Dict[str, Any]]:
    """Detect and seal completely enclosed internal void shells (trapped SLA resin / SLS powder) within connected solids."""
    man = to_manifold(mesh)
    if man is None or len(mesh.faces) == 0:
        return mesh.copy(), {
            "trapped_cavities_pruned": 0,
            "pruned_volume_mm3": 0.0,
            "watertight": bool(mesh.is_watertight),
        }

    solids_out: List[m3d.Manifold] = []
    pruned_count = 0
    pruned_vol = 0.0
    for comp in man.decompose():
        cvol = float(comp.volume())
        if cvol < -float(min_void_volume_mm3):
            pruned_count += 1
            pruned_vol += abs(cvol)
            continue
        if cvol <= 1e-4:
            continue
        cm = from_manifold(comp)
        # Fast O(F) vertex-connectivity pre-check avoids 45s trimesh.split() face-adjacency graph on 500k+ Gyroid shells
        if len(cm.faces) > 80_000 and len(cm.vertices) > 0:
            f_c = np.asarray(cm.faces, dtype=np.int32)
            rows = np.concatenate([f_c[:, 0], f_c[:, 1], f_c[:, 2]])
            cols = np.concatenate([f_c[:, 1], f_c[:, 2], f_c[:, 0]])
            adj_v = coo_matrix((np.ones(len(rows), dtype=np.int8), (rows, cols)), shape=(len(cm.vertices), len(cm.vertices)))
            n_vcomp, _ = connected_components(adj_v, directed=False)
            if n_vcomp <= 1:
                solids_out.append(comp)
                continue
        shells = cm.split(only_watertight=False)
        if len(shells) <= 1:
            solids_out.append(comp)
            continue

        outer_shells: List[trimesh.Trimesh] = []
        for s in shells:
            sv = float(s.volume) if s.is_watertight else 0.0
            if sv < -float(min_void_volume_mm3):
                pruned_count += 1
                pruned_vol += abs(sv)
            else:
                outer_shells.append(s)

        if not outer_shells:
            solids_out.append(comp)
            continue
        outer_dom = max(outer_shells, key=lambda x: abs(float(x.volume)) if x.is_watertight else len(x.faces))
        om = to_manifold(outer_dom)
        solids_out.append(om if (om is not None and om.volume() > 1e-4) else comp)

    if not solids_out:
        return mesh.copy(), {
            "trapped_cavities_pruned": 0,
            "pruned_volume_mm3": 0.0,
            "watertight": bool(mesh.is_watertight),
        }

    merged = solids_out[0] if len(solids_out) == 1 else m3d.Manifold.compose(solids_out)
    out_mesh = from_manifold(merged)
    return out_mesh, {
        "trapped_cavities_pruned": int(pruned_count),
        "pruned_volume_mm3": round(float(pruned_vol), 3),
        "watertight": bool(out_mesh.is_watertight),
    }


def _python_sdf_shell_fallback(
    mesh: trimesh.Trimesh,
    wall_mm: float,
    voxel_mm: float,
    open_bottom: bool = False,
    drain_hole_mm: Optional[float] = None,
    adaptive_wall: bool = False,
    infill_lattice: str = "none",
    gyroid_period_mm: float = 16.0,
    gyroid_wall_mm: float = 1.4,
    return_meta: bool = False,
) -> Any:
    """Pure-Python SDF hollowing fallback supporting medial-radius adaptive walls & connected Gyroid TPMS lattice."""
    bmin, bmax = mesh.bounds
    pad = max(3.0 * voxel_mm, wall_mm)
    grid_min = bmin - pad
    grid_max = bmax + pad
    lat_mode = (infill_lattice or "none").strip().lower()
    if lat_mode == "gyroid":
        voxel_mm = min(float(voxel_mm), max(0.32, 0.42 * float(gyroid_wall_mm)))
    shape = np.ceil((grid_max - grid_min) / voxel_mm).astype(int) + 1
    max_voxels = 230**3 if lat_mode == "gyroid" else 320**3
    target_voxels = 205**3 if lat_mode == "gyroid" else 290**3
    if np.prod(shape) > max_voxels:
        scale_up = float((np.prod(shape) / target_voxels) ** (1.0 / 3.0))
        voxel_mm *= scale_up
        shape = np.ceil((grid_max - grid_min) / voxel_mm).astype(int) + 1

    mesh_vox = mesh
    if len(mesh.faces) > 80_000:
        try:
            vs_v, fs_v = fast_simplification.simplify(
                np.asarray(mesh.vertices, dtype=np.float64),
                np.asarray(mesh.faces, dtype=np.int64),
                target_count=65_000,
                agg=5,
            )
            cand_v = trimesh.Trimesh(vertices=vs_v, faces=fs_v, process=False)
            cand_v.update_faces(cand_v.nondegenerate_faces())
            cand_v.remove_unreferenced_vertices()
            if len(cand_v.faces) >= 100:
                mesh_vox = cand_v
        except Exception:
            mesh_vox = mesh

    occ = vtk_voxelize_solid(mesh_vox, origin=grid_min, spacing=voxel_mm, shape=tuple(int(s) for s in shape))

    dist_in = (distance_transform_edt(occ) * voxel_mm).astype(np.float32)
    max_dist = float(np.max(dist_in))
    s_meta: Dict[str, Any] = {
        "adaptive_wall": bool(adaptive_wall),
        "wall_min_target_mm": round(float(wall_mm), 3),
        "wall_max_target_mm": round(float(wall_mm), 3),
        "infill_lattice": lat_mode,
        "gyroid_active": False,
        "voxel_mm_used": round(float(voxel_mm), 4),
    }

    if adaptive_wall:
        w_min = max(1.2, 0.72 * float(wall_mm))
        w_max = max(w_min + 0.2, 1.45 * float(wall_mm))
        r_win = max(3, min(15, int(round(2.0 * float(wall_mm) / max(float(voxel_mm), 1e-3)))))
        d_half = dist_in[::2, ::2, ::2]
        r_half = max(2, min(8, (r_win + 1) // 2))
        loc_half = gaussian_filter(maximum_filter(d_half, size=r_half), sigma=0.9)
        loc_thick = zoom(
            loc_half,
            (
                dist_in.shape[0] / max(loc_half.shape[0], 1),
                dist_in.shape[1] / max(loc_half.shape[1], 1),
                dist_in.shape[2] / max(loc_half.shape[2], 1),
            ),
            order=1,
        ).astype(np.float32)
        alpha_w = np.clip((loc_thick - 1.5 * float(wall_mm)) / max(2.8 * float(wall_mm), 1e-3), 0.0, 1.0)
        w_field = (w_min + (w_max - w_min) * alpha_w).astype(np.float32)
        phi_cav = (dist_in - w_field).astype(np.float32)
        s_meta["wall_min_target_mm"] = round(float(w_min), 3)
        s_meta["wall_max_target_mm"] = round(float(w_max), 3)
        if max_dist <= w_min:
            return (mesh, s_meta) if return_meta else mesh
    else:
        if max_dist <= float(wall_mm):
            return (mesh, s_meta) if return_meta else mesh
        phi_cav = (dist_in - float(wall_mm)).astype(np.float32)

    phi_void = phi_cav
    if lat_mode == "gyroid":
        ext_z = float(bmax[2] - bmin[2])
        if ext_z > 2.5 * float(wall_mm):
            k_g = float(2.0 * np.pi / max(float(gyroid_period_mm), 6.0))
            xs = grid_min[0] + np.arange(shape[0], dtype=np.float32) * float(voxel_mm)
            ys = grid_min[1] + np.arange(shape[1], dtype=np.float32) * float(voxel_mm)
            zs = grid_min[2] + np.arange(shape[2], dtype=np.float32) * float(voxel_mm)
            sx, cx = np.sin(k_g * xs), np.cos(k_g * xs)
            sy, cy = np.sin(k_g * ys), np.cos(k_g * ys)
            sz, cz = np.sin(k_g * zs), np.cos(k_g * zs)
            G = (
                sx[:, None, None] * cy[None, :, None]
                + sy[None, :, None] * cz[None, None, :]
                + sz[None, None, :] * cx[:, None, None]
            ).astype(np.float32)
            grad_sc = float(np.sqrt(1.5) * k_g)
            tau = float(min(0.58, 0.5 * max(float(gyroid_wall_mm), 0.8) * grad_sc))
            phi_gyr = ((np.abs(G) - tau) / max(grad_sc, 1e-6)).astype(np.float32)

            # Top and bottom open plenum galleries unite both Gyroid channels for drainability
            w_plen = float(s_meta["wall_max_target_mm"]) + 4.2
            z_bot_plen = float(bmin[2]) + w_plen
            z_top_plen = float(bmax[2]) - w_plen
            if z_top_plen > z_bot_plen + 2.0:
                plen_z = (zs <= z_bot_plen) | (zs >= z_top_plen)
                phi_gyr[:, :, plen_z] = np.float32(10.0)
                phi_void = np.minimum(phi_cav, phi_gyr)
                s_meta["gyroid_active"] = True
                s_meta["gyroid_period_mm"] = round(float(gyroid_period_mm), 2)
                s_meta["gyroid_wall_mm"] = round(float(gyroid_wall_mm), 2)

    # Suppress sub-drainable hairline micro-bubbles / clogged sub-millimeter pockets before isosurface
    cav_mask = phi_void > 0.0
    if not np.any(cav_mask):
        return (mesh, s_meta) if return_meta else mesh
    min_pocket_voxels = max(8, int(np.ceil(max(20.0, 2.0 * (float(wall_mm) ** 3)) / max(float(voxel_mm) ** 3, 1e-6))))
    lbl, n_comp = label(cav_mask)
    if n_comp > 1:
        counts = np.bincount(lbl.ravel())
        keep_ids = np.where(counts >= min_pocket_voxels)[0]
        keep_ids = keep_ids[keep_ids > 0]
        if len(keep_ids) > 0:
            kept_mask = np.isin(lbl, keep_ids)
            phi_void = np.where(
                cav_mask & (~kept_mask),
                np.minimum(phi_void, np.float32(-0.35 * float(voxel_mm))),
                phi_void,
            )

    inner_mesh = vtk_isosurface(phi_void, origin=grid_min, spacing=voxel_mm, level=0.0)
    if len(inner_mesh.faces) == 0:
        return (mesh, s_meta) if return_meta else mesh

    outer_for_bool = mesh
    if lat_mode == "gyroid" and len(mesh.faces) > 130_000:
        try:
            vs_o, fs_o = fast_simplification.simplify(
                np.asarray(mesh.vertices, dtype=np.float64),
                np.asarray(mesh.faces, dtype=np.int64),
                target_count=110_000,
                agg=5,
            )
            cand_o = trimesh.Trimesh(vertices=vs_o, faces=fs_o, process=False)
            cand_o.update_faces(cand_o.nondegenerate_faces())
            cand_o.remove_unreferenced_vertices()
            cand_o.merge_vertices()
            if to_manifold(cand_o) is not None:
                outer_for_bool = cand_o
        except Exception:
            outer_for_bool = mesh

    if lat_mode == "gyroid" and len(inner_mesh.faces) > 130_000:
        try:
            vs_i, fs_i = fast_simplification.simplify(
                np.asarray(inner_mesh.vertices, dtype=np.float64),
                np.asarray(inner_mesh.faces, dtype=np.int64),
                target_count=110_000,
                agg=5,
            )
            cand_i = trimesh.Trimesh(vertices=vs_i, faces=fs_i, process=False)
            cand_i.update_faces(cand_i.nondegenerate_faces())
            cand_i.remove_unreferenced_vertices()
            cand_i.merge_vertices()
            if to_manifold(cand_i) is not None:
                inner_mesh = cand_i
        except Exception:
            pass

    man_outer = to_manifold(outer_for_bool)
    man_inner = to_manifold(inner_mesh)
    if man_outer is None or man_inner is None:
        return (mesh, s_meta) if return_meta else mesh

    if open_bottom:
        in_mesh = from_manifold(man_inner)
        in_min_z = float(in_mesh.bounds[0, 2]) if len(in_mesh.vertices) else float(bmin[2]) + wall_mm
        slice_h = max(wall_mm * 0.7, 2.5 * voxel_mm)
        bot_plug = man_inner.trim_by_plane([0.0, 0.0, -1.0], -(in_min_z + slice_h))
        drop_total = max((in_min_z - float(bmin[2])) + wall_mm * 0.8, wall_mm * 1.4)
        n_steps = max(2, int(math.ceil(drop_total / max(slice_h * 0.65, voxel_mm))))
        for k in range(1, n_steps + 1):
            man_inner = man_inner + bot_plug.translate([0.0, 0.0, -drop_total * (k / n_steps)])
    res = man_outer - man_inner
    if (not open_bottom) and drain_hole_mm:
        cx, cy = 0.5 * (bmin[0] + bmax[0]), 0.5 * (bmin[1] + bmax[1])
        cutter = m3d.Manifold.cylinder(
            wall_mm * 3.0, drain_hole_mm * 0.5, drain_hole_mm * 0.5, 48, True
        ).translate([cx, cy, bmin[2] + wall_mm * 0.5])
        res = res - cutter

    out_m = from_manifold(res)
    return (out_m, s_meta) if return_meta else out_m


def shell_mesh_organic_sdf(
    mesh: trimesh.Trimesh,
    wall_mm: float = 2.6,
    voxel_mm: float = 0.55,
    open_bottom: bool = False,
    drain_hole_mm: Optional[float] = 4.5,
    adaptive_wall: bool = True,
    infill_lattice: str = "gyroid",
    gyroid_period_mm: float = 16.0,
    gyroid_wall_mm: float = 1.4,
) -> Tuple[trimesh.Trimesh, Dict[str, Any]]:
    """Organic adaptive-wall SDF shelling with optional connected TPMS Gyroid lattice & cavity pruning."""
    cur, s_meta = _python_sdf_shell_fallback(
        mesh,
        wall_mm=wall_mm,
        voxel_mm=voxel_mm,
        open_bottom=open_bottom,
        drain_hole_mm=None,
        adaptive_wall=adaptive_wall,
        infill_lattice=infill_lattice,
        gyroid_period_mm=gyroid_period_mm,
        gyroid_wall_mm=gyroid_wall_mm,
        return_meta=True,
    )
    if (not open_bottom) and drain_hole_mm is not None and drain_hole_mm > 0:
        cur, drain_info = punch_paired_drain_and_vent_holes(cur, wall_mm=float(wall_mm), hole_diam_mm=float(drain_hole_mm))
        s_meta["drain_holes"] = drain_info
    if open_bottom or (drain_hole_mm is not None and drain_hole_mm > 0):
        cur, prune_info = prune_trapped_internal_cavities(cur)
        s_meta["trapped_cavity_pruning"] = prune_info
    return cur, s_meta


def audit_dfm(mesh: trimesh.Trimesh, config: OptimizationConfig) -> Dict[str, Any]:
    """Run quantitative DFM audit: wall thickness, overhangs, draft angles, and standing stability."""
    if len(mesh.faces) == 0:
        return {}

    # 1. Wall thickness via inward ray casting
    n_samples = min(3000, max(600, len(mesh.faces) // 10))
    pts, f_idx = trimesh.sample.sample_surface(mesh, n_samples, seed=17)
    normals = mesh.face_normals[f_idx]
    diag = max(float(np.linalg.norm(mesh.extents)), 1e-6)
    eps = max(1e-3, 0.0002 * diag)

    origins = pts - eps * normals
    directions = -normals
    ray_mesh = build_distance_proxy(mesh, max_exact_faces=18000)
    try:
        locs, idx_ray, _ = ray_mesh.ray.intersects_location(
            ray_origins=origins,
            ray_directions=directions,
            multiple_hits=False,
        )
        if len(locs) > 0:
            dists = np.linalg.norm(locs - origins[idx_ray], axis=1) + eps
            # Filter tiny grazing self-hits and huge far skips
            valid = dists > max(0.05, 5.0 * eps)
            dists = dists[valid]
        else:
            dists = np.array([], dtype=np.float64)
    except Exception:
        dists = np.array([], dtype=np.float64)

    if len(dists) > 0:
        wall_stats = {
            "wall_min_mm": float(np.min(dists)),
            "wall_p05_mm": float(np.percentile(dists, 5)),
            "wall_median_mm": float(np.median(dists)),
            "thin_wall_pct": float(100.0 * np.mean(dists < config.min_wall_mm)),
            "ray_samples": int(len(dists)),
        }
    else:
        wall_stats = {
            "wall_min_mm": 0.0,
            "wall_p05_mm": 0.0,
            "wall_median_mm": 0.0,
            "thin_wall_pct": 0.0,
            "ray_samples": 0,
        }

    # 2. Overhang area fraction (build direction +Z, excluding bottom plate contact faces)
    z_min = float(mesh.bounds[0, 2])
    fc = mesh.triangles_center
    fn = mesh.face_normals
    fa = mesh.area_faces
    total_area = max(float(np.sum(fa)), 1e-9)

    cos_oh = np.cos(np.radians(config.overhang_deg))
    non_base = fc[:, 2] > (z_min + 0.5)
    overhang_mask = non_base & (fn[:, 2] < -cos_oh)
    overhang_pct = float(100.0 * np.sum(fa[overhang_mask]) / total_area)

    # 3. Draft angle audit (pull axis Z)
    sin_draft = np.sin(np.radians(config.draft_min_deg))
    zero_draft_mask = np.abs(fn[:, 2]) < sin_draft
    zero_draft_pct = float(100.0 * np.sum(fa[zero_draft_mask]) / total_area)

    # 4. Standing stability & base contact
    v = mesh.vertices
    base_tol = max(0.35, min(1.1, 0.0038 * diag))
    base_pts = v[v[:, 2] <= z_min + base_tol][:, :2]
    base_area = float(np.sum(fa[(fc[:, 2] <= z_min + base_tol) & (fn[:, 2] < -0.9)]))
    com = mesh.center_mass[:2] if mesh.is_watertight else np.mean(v[:, :2], axis=0)

    is_stable = False
    stability_margin_mm = 0.0
    if len(base_pts) >= 3:
        hull = MultiPoint(base_pts).convex_hull
        com_pt = Point(float(com[0]), float(com[1]))
        if hull.geom_type == "Polygon":
            is_stable = bool(hull.contains(com_pt) or hull.touches(com_pt))
            dist_edge = float(hull.exterior.distance(com_pt))
            stability_margin_mm = dist_edge if is_stable else -dist_edge

    return {
        **wall_stats,
        "overhang_area_pct": overhang_pct,
        "zero_draft_area_pct": zero_draft_pct,
        "base_contact_area_mm2": base_area,
        "center_of_mass_xy_mm": [float(com[0]), float(com[1])],
        "standing_stable": is_stable,
        "stability_margin_mm": float(stability_margin_mm),
    }


def _ensure_flat_ground_contact(cur: trimesh.Trimesh, config: OptimizationConfig) -> trimesh.Trimesh:
    """Micro-trim bottom contact tip/lip so rounded feet, slightly tilted pedestals, or voxel rims sit flush on z=0."""
    if not (config.seat_ground and config.ground_flat_tol_mm > 0 and len(cur.faces) > 0):
        return cur
    z_min = float(cur.bounds[0, 2])
    fc_g = cur.triangles_center
    fn_g = cur.face_normals
    fa_g = cur.area_faces
    diag_g = max(float(np.linalg.norm(cur.extents)), 1e-6)
    z_band = max(0.45, min(1.2, 0.004 * diag_g))
    base_area = float(np.sum(fa_g[(fc_g[:, 2] <= z_min + 0.35) & (fn_g[:, 2] < -0.9)]))
    ped_area = float(np.sum(fa_g[(fc_g[:, 2] <= z_min + z_band) & (fn_g[:, 2] < -0.82)]))
    total_area = max(float(np.sum(fa_g)), 1e-9)
    if base_area < 0.01 * total_area or (ped_area > 2.2 * max(base_area, 1.0) and ped_area >= 0.015 * total_area):
        trim_mm = min(z_band, max(float(config.ground_flat_tol_mm), 0.003 * diag_g))
        man_g = to_manifold(cur)
        if man_g is not None:
            try:
                import manifold3d as m3d

                man_trim = man_g.trim_by_plane([0.0, 0.0, 1.0], z_min + trim_mm)
                if man_trim.status() == m3d.Error.NoError and man_trim.num_tri() >= 12:
                    cur = from_manifold(man_trim)
            except Exception:
                pass
    cur.apply_translation([0.0, 0.0, -float(cur.bounds[0, 2])])
    return cur


def condition_for_manufacturing(
    mesh: trimesh.Trimesh,
    config: OptimizationConfig,
    work_dir: Path,
) -> Tuple[trimesh.Trimesh, Dict[str, Any]]:
    """Ensure watertight manifold, perform optional SDF constant-wall shelling, and audit DFM."""
    cur = mesh.copy()
    man = to_manifold(cur)
    if man is None:
        trimesh.repair.fill_holes(cur)
        trimesh.repair.fix_normals(cur)
        man = to_manifold(cur)
    if man is not None:
        cur = from_manifold(man)

    # Flush ground-contact micro-trim before shelling
    cur = _ensure_flat_ground_contact(cur, config)

    pre_vol = float(cur.volume) if cur.is_watertight else 0.0
    shell_meta: Dict[str, Any] = {"shelled": False}

    if config.shell_wall_mm is not None and config.shell_wall_mm > 0:
        diag = max(float(np.linalg.norm(cur.extents)), 1e-6)
        voxel_mm = config.sdf_voxel_mm
        if voxel_mm is None:
            voxel_mm = float(np.clip(min(config.shell_wall_mm / 4.0, diag / 240.0), 0.35, 1.5))

        used_backend = "none"
        want_organic_sdf = bool(
            getattr(config, "adaptive_wall", False)
            or str(getattr(config, "infill_lattice", "none")).strip().lower() != "none"
        )
        if (not want_organic_sdf) and config.use_blender and Path(config.blender_exe).exists():
            work_dir.mkdir(parents=True, exist_ok=True)
            in_stl = work_dir / "_tmp_pre_shell.stl"
            out_stl = work_dir / "_tmp_post_shell.stl"
            cur.export(str(in_stl))
            try:
                bstats = run_blender_sdf_shell(
                    blender_exe=config.blender_exe,
                    in_stl=in_stl,
                    out_stl=out_stl,
                    wall_mm=config.shell_wall_mm,
                    voxel_mm=voxel_mm,
                    open_bottom=config.open_bottom,
                    drain_hole_mm=None,
                    fillet_iters=config.sdf_fillet_iters,
                    mean_iters=config.sdf_mean_iters,
                )
                shelled = trimesh.load(str(out_stl), force="mesh", process=False)
                shelled.merge_vertices()
                trimesh.repair.fix_winding(shelled)
                trimesh.repair.fix_normals(shelled)
                s_man = to_manifold(shelled)
                if s_man is not None and s_man.volume() > 0:
                    cur = from_manifold(s_man)
                    used_backend = "blender_sdf"
                    shell_meta.update(bstats)
            finally:
                for tmp in (in_stl, out_stl):
                    try:
                        tmp.unlink()
                    except OSError:
                        pass
        else:
            cur, py_s_meta = _python_sdf_shell_fallback(
                cur,
                wall_mm=config.shell_wall_mm,
                voxel_mm=voxel_mm,
                open_bottom=config.open_bottom,
                drain_hole_mm=None,
                adaptive_wall=bool(getattr(config, "adaptive_wall", False)),
                infill_lattice=str(getattr(config, "infill_lattice", "none")),
                gyroid_period_mm=float(getattr(config, "gyroid_period_mm", 16.0)),
                gyroid_wall_mm=float(getattr(config, "gyroid_wall_mm", 1.4)),
                return_meta=True,
            )
            used_backend = "python_organic_edt_sdf" if want_organic_sdf else "python_edt_sdf"
            shell_meta.update(py_s_meta)

        if (not config.open_bottom) and config.drain_hole_mm is not None and config.drain_hole_mm > 0:
            cur, drain_info = punch_paired_drain_and_vent_holes(
                cur,
                wall_mm=float(config.shell_wall_mm),
                hole_diam_mm=float(config.drain_hole_mm),
            )
            shell_meta["drain_holes"] = drain_info

        if config.open_bottom or (config.drain_hole_mm is not None and config.drain_hole_mm > 0):
            cur, prune_info = prune_trapped_internal_cavities(cur)
            shell_meta["trapped_cavity_pruning"] = prune_info

        post_vol = float(cur.volume) if cur.is_watertight else 0.0
        shell_meta.update(
            {
                "shelled": True,
                "backend": used_backend,
                "target_wall_mm": float(config.shell_wall_mm),
                "voxel_mm": float(voxel_mm),
                "open_bottom": bool(config.open_bottom),
                "volume_before_mm3": pre_vol,
                "volume_after_mm3": post_vol,
                "material_saved_pct": float(100.0 * (pre_vol - post_vol) / max(pre_vol, 1e-9)),
            }
        )

    # Flush trim + re-seat strictly on z=0 after any shelling/filtering
    cur = _ensure_flat_ground_contact(cur, config)

    dfm = audit_dfm(cur, config)
    meta = {
        "watertight": bool(cur.is_watertight),
        "n_verts": int(len(cur.vertices)),
        "n_faces": int(len(cur.faces)),
        "volume_mm3": float(cur.volume) if cur.is_watertight else 0.0,
        "shell": shell_meta,
        "dfm": dfm,
    }
    return cur, meta
