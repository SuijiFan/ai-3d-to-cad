"""Actionable 3D-printing orientation, drain holes, calibration coupon, and real Bambu Studio CLI slicing."""

from __future__ import annotations

import json
import math
from pathlib import Path
import re
import shutil
import tempfile
from typing import Any, Dict, List, Optional, Tuple
import xml.etree.ElementTree as ET
import zipfile

import fast_simplification
import manifold3d as m3d
import numpy as np
from shapely.geometry import MultiPoint, Point
import trimesh

from .config import OptimizationConfig
from .engineering import (
    _ensure_flat_ground_contact,
    audit_dfm,
    condition_for_manufacturing,
    punch_paired_drain_and_vent_holes,
)
from .preprocess import from_manifold, to_manifold
from .primitives import PrimitiveModel
from .print_profiles import (
    MaterialProfile,
    PrinterProfile,
    check_hardware_material_compatibility,
    get_material_profile,
    get_printer_profile,
    resolve_bambu_profile_json,
    resolve_filament_json_for_printer,
)


def _rotation_between_vectors(v_from: np.ndarray, v_to: np.ndarray) -> np.ndarray:
    """Deterministic 3x3 rotation matrix aligning unit vector v_from -> v_to."""
    a = np.asarray(v_from, dtype=np.float64)
    a /= max(float(np.linalg.norm(a)), 1e-15)
    b = np.asarray(v_to, dtype=np.float64)
    b /= max(float(np.linalg.norm(b)), 1e-15)
    dot = float(np.clip(np.dot(a, b), -1.0, 1.0))
    if dot > 0.999999:
        return np.eye(3, dtype=np.float64)
    if dot < -0.999999:
        ref = np.array([1.0, 0.0, 0.0]) if abs(a[0]) < 0.85 else np.array([0.0, 1.0, 0.0])
        ortho = np.cross(a, ref)
        ortho /= max(float(np.linalg.norm(ortho)), 1e-15)
        return trimesh.transformations.rotation_matrix(np.pi, ortho)[:3, :3]
    axis = np.cross(a, b)
    s = float(np.linalg.norm(axis))
    K = np.array(
        [
            [0.0, -axis[2], axis[1]],
            [axis[2], 0.0, -axis[0]],
            [-axis[1], axis[0], 0.0],
        ],
        dtype=np.float64,
    )
    return np.eye(3, dtype=np.float64) + K + (K @ K) * ((1.0 - dot) / max(s * s, 1e-15))


def _longest_xy_yaw_matrix(pts_xy: np.ndarray) -> np.ndarray:
    """3x3 Z-rotation aligning horizontal major extent with +X for clean bed packing."""
    if len(pts_xy) < 4:
        return np.eye(3, dtype=np.float64)
    centered = pts_xy - np.mean(pts_xy, axis=0)
    cov = centered.T @ centered
    eigvals, eigvecs = np.linalg.eigh(cov)
    major = eigvecs[:, int(np.argmax(eigvals))]
    ang = -float(np.arctan2(major[1], major[0]))
    c, s = np.cos(ang), np.sin(ang)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)


def optimize_print_orientation(
    mesh: trimesh.Trimesh,
    printer: PrinterProfile,
    prim_model: Optional[PrimitiveModel] = None,
    preferred_down_normal: Optional[np.ndarray] = None,
    seat_flat_tol_mm: float = 0.30,
    require_stable: bool = False,
) -> Tuple[trimesh.Trimesh, np.ndarray, Dict[str, Any]]:
    """Select optimal build-plate orientation minimizing overhangs/supports while maximizing bed contact & fit."""
    if len(mesh.faces) == 0:
        return mesh.copy(), np.eye(4, dtype=np.float64), {"candidates_evaluated": 0}

    v = np.asarray(mesh.vertices, dtype=np.float64)
    fc = np.asarray(mesh.triangles_center, dtype=np.float64)
    fn = np.asarray(mesh.face_normals, dtype=np.float64)
    fa = np.asarray(mesh.area_faces, dtype=np.float64)
    total_area = max(float(np.sum(fa)), 1e-9)
    diag = max(float(np.linalg.norm(mesh.extents)), 1e-6)
    cos_oh = float(np.cos(np.radians(min(printer.overhang_deg, 89.5))))
    com_raw = np.asarray(mesh.center_mass if mesh.is_watertight else np.mean(v, axis=0), dtype=np.float64)

    # 1. Gather deduplicated candidate downward normals (which map -> [0, 0, -1])
    raw_cands: List[np.ndarray] = [
        np.array([0.0, 0.0, -1.0]),
        np.array([0.0, 0.0, 1.0]),
        np.array([1.0, 0.0, 0.0]),
        np.array([-1.0, 0.0, 0.0]),
        np.array([0.0, 1.0, 0.0]),
        np.array([0.0, -1.0, 0.0]),
    ]
    pref_norm = None
    if preferred_down_normal is not None and np.linalg.norm(preferred_down_normal) > 1e-8:
        pref_norm = np.asarray(preferred_down_normal, dtype=np.float64)
        pref_norm /= np.linalg.norm(pref_norm)
        raw_cands.insert(0, pref_norm)

    if prim_model is not None:
        planes = sorted(
            (p for p in prim_model.patches.values() if p.ptype == "plane"),
            key=lambda p: -p.area,
        )
        for p in planes[:6]:
            raw_cands.append(np.asarray(p.params["normal"], dtype=np.float64))

    try:
        hull = mesh.convex_hull
        h_order = np.argsort(-hull.area_faces)[:8]
        for idx in h_order:
            raw_cands.append(np.asarray(hull.face_normals[idx], dtype=np.float64))
    except Exception:
        pass

    # Add 45 deg and 58 deg oblique candidates when part is elongated (fights Z-layer delamination on tall necks)
    try:
        vc = v - np.mean(v, axis=0)
        evals_p, evecs_p = np.linalg.eigh((vc.T @ vc) / max(len(vc), 1))
        if evals_p[2] > 1e-9 and math.sqrt(evals_p[2] / max(evals_p[1], 1e-9)) >= 1.75:
            p_long = evecs_p[:, 2]
            u_lat = evecs_p[:, 1]
            v_lat = evecs_p[:, 0]
            for deg in (45.0, 58.0):
                rad = math.radians(deg)
                cr, sr = math.cos(rad), math.sin(rad)
                for lat in (u_lat, -u_lat, v_lat, -v_lat):
                    for s_l in (1.0, -1.0):
                        raw_cands.append(cr * lat - sr * s_l * p_long)
    except Exception:
        pass

    cands: List[np.ndarray] = []
    for c in raw_cands:
        nl = float(np.linalg.norm(c))
        if nl < 1e-9:
            continue
        cn = c / nl
        if any(float(np.dot(cn, ex)) >= 0.996 for ex in cands):
            continue
        cands.append(cn)

    bed_x_lim = printer.bed_x_mm - 8.0
    bed_y_lim = printer.bed_y_mm - 8.0
    bed_z_lim = printer.usable_z_mm - 1.0

    def eval_candidate(down_vec: np.ndarray, keep_raw: bool = False) -> Dict[str, Any]:
        if keep_raw:
            R3 = np.eye(3, dtype=np.float64)
        else:
            R_tilt = _rotation_between_vectors(down_vec, np.array([0.0, 0.0, -1.0]))
            v_t = v @ R_tilt.T
            R_yaw = _longest_xy_yaw_matrix(v_t[:: max(1, len(v_t) // 2000), :2])
            R3 = R_yaw @ R_tilt

        v_r = v @ R3.T
        fc_r = fc @ R3.T
        fn_r = fn @ R3.T
        bmin = np.min(v_r, axis=0)
        bmax = np.max(v_r, axis=0)
        ext = bmax - bmin
        z_min = float(bmin[2])

        bed_mask = (fc_r[:, 2] <= z_min + 0.45) & (fn_r[:, 2] < -0.92)
        bed_area = float(np.sum(fa[bed_mask]))
        oh_mask = (fc_r[:, 2] > z_min + 0.50) & (fn_r[:, 2] < -cos_oh)
        oh_pct = float(100.0 * np.sum(fa[oh_mask]) / total_area)
        sup_proxy = float(np.sum(fa[oh_mask] * np.maximum(fc_r[oh_mask, 2] - z_min, 0.0)))

        fits_xy = ((ext[0] <= bed_x_lim and ext[1] <= bed_y_lim) or (ext[1] <= bed_x_lim and ext[0] <= bed_y_lim))
        fits_bed = bool(fits_xy and ext[2] <= bed_z_lim)

        # Standing stability against projected COM
        is_stable = False
        bpts = v_r[v_r[:, 2] <= z_min + 0.45][:, :2]
        if len(bpts) >= 3:
            try:
                hull_xy = MultiPoint(bpts).convex_hull
                com_r = R3 @ com_raw
                if hull_xy.geom_type == "Polygon":
                    pt = Point(float(com_r[0]), float(com_r[1]))
                    is_stable = bool(hull_xy.contains(pt) or hull_xy.touches(pt))
            except Exception:
                pass

        # Composite DFM + printer cost + Z-layer tensile/bending fracture guard
        pref_bonus = 0.0
        if (fits_bed and pref_norm is not None and float(np.dot(down_vec, pref_norm)) > 0.985
                and (bed_area >= 35.0 or (require_stable and is_stable and bed_area > 0))):
            pref_bonus = -50000.0
        norm_sup = (sup_proxy / max(total_area * diag, 1e-6)) * 3200.0
        contact_bonus = min(bed_area / total_area, 0.28) * 3800.0
        height_pen = (float(ext[2]) / diag) * 1600.0
        stab_pen = 0.0 if is_stable else 450.0
        if fits_bed:
            fit_pen = 0.0
        else:
            ov_xy_a = max(0.0, float(ext[0]) - bed_x_lim) + max(0.0, float(ext[1]) - bed_y_lim)
            ov_xy_b = max(0.0, float(ext[1]) - bed_x_lim) + max(0.0, float(ext[0]) - bed_y_lim)
            ov_xy = min(ov_xy_a, ov_xy_b)
            ov_z = max(0.0, float(ext[2]) - bed_z_lim)
            # Strongly penalize Z-height overflow over XY overflow when oversized parts must lay flat
            fit_pen = 1e7 + ov_z * 420.0 + ov_xy * 110.0

        # Measure Z slenderness and thinnest interior Z-band neck (to penalize vertical brittle Z-layer fracture)
        slenderness_z = float(ext[2]) / max(min(float(ext[0]), float(ext[1])), 1e-3)
        min_band_neck = min(float(ext[0]), float(ext[1]))
        if float(ext[2]) > 1e-3:
            z_lo_i = z_min + 0.12 * float(ext[2])
            z_hi_i = z_min + 0.88 * float(ext[2])
            z_edges = np.linspace(z_lo_i, z_hi_i, 11)
            band_minors: List[float] = []
            for bi in range(10):
                bpts_z = v_r[(v_r[:, 2] >= z_edges[bi]) & (v_r[:, 2] <= z_edges[bi + 1])]
                if len(bpts_z) >= 4:
                    band_minors.append(float(min(np.ptp(bpts_z[:, 0]), np.ptp(bpts_z[:, 1]))))
            if band_minors:
                min_band_neck = min(band_minors)

        z_fracture_pen = 0.0
        if pref_bonus == 0.0:
            if slenderness_z > 2.2:
                z_fracture_pen += (slenderness_z - 2.0) * 2400.0
            neck_thresh = max(6.5, 4.5 * printer.min_wall_mm)
            if float(ext[2]) >= 45.0 and min_band_neck < neck_thresh:
                z_fracture_pen += 2400.0 * (1.0 - min_band_neck / neck_thresh) + 900.0

        # Mild tie-breaker favoring upright current orientation if scores are close
        upright_bonus = -120.0 if float(np.dot(down_vec, [0.0, 0.0, -1.0])) > 0.99 else 0.0
        score = (
            fit_pen
            + pref_bonus
            + oh_pct * 85.0
            + norm_sup
            + height_pen
            + stab_pen
            + z_fracture_pen
            - contact_bonus
            + upright_bonus
        )
        return {
            "R3": R3,
            "score": float(score),
            "overhang_pct": oh_pct,
            "support_proxy": sup_proxy,
            "bed_contact_mm2": bed_area,
            "fits_bed": fits_bed,
            "standing_stable": is_stable,
            "slenderness_z": round(slenderness_z, 3),
            "min_z_neck_span_mm": round(float(min_band_neck), 2),
            "extents_mm": [float(x) for x in ext],
        }

    baseline = eval_candidate(np.array([0.0, 0.0, -1.0]), keep_raw=True)
    evals = [eval_candidate(c, keep_raw=False) for c in cands]
    if require_stable:
        evals = [e for e in evals if e["standing_stable"] and e["bed_contact_mm2"] > 0]
        if not evals:
            raise ValueError("No tested print orientation has stable bed contact")
    best = min(evals, key=lambda d: d["score"])

    # Compute full 4x4 transform placing oriented mesh centered at XY=(0,0), z_min=0
    out_mesh = mesh.copy()
    T_rot = np.eye(4, dtype=np.float64)
    T_rot[:3, :3] = best["R3"]
    out_mesh.apply_transform(T_rot)
    z_max_rot = float(out_mesh.bounds[1, 2])
    dz_seat = 0.0
    if seat_flat_tol_mm > 0:
        cfg_tmp = OptimizationConfig(seat_ground=True, ground_flat_tol_mm=seat_flat_tol_mm)
        out_mesh = _ensure_flat_ground_contact(out_mesh, cfg_tmp)
        dz_seat = float(out_mesh.bounds[1, 2]) - z_max_rot

    b0, b1 = out_mesh.bounds
    shift = np.array([-0.5 * (b0[0] + b1[0]), -0.5 * (b0[1] + b1[1]), -b0[2]], dtype=np.float64)
    out_mesh.apply_translation(shift)
    T_full = np.eye(4, dtype=np.float64)
    T_full[:3, :3] = best["R3"]
    T_full[:3, 3] = np.array([shift[0], shift[1], dz_seat + shift[2]], dtype=np.float64)

    sup_red = float(
        100.0 * (baseline["support_proxy"] - best["support_proxy"]) / max(baseline["support_proxy"], 1e-6)
    ) if baseline["support_proxy"] > 1e-3 else 0.0

    audit = {
        "candidates_evaluated": len(cands),
        "before_overhang_pct": float(baseline["overhang_pct"]),
        "after_overhang_pct": float(best["overhang_pct"]),
        "before_support_proxy": float(baseline["support_proxy"]),
        "after_support_proxy": float(best["support_proxy"]),
        "support_volume_reduction_pct": sup_red,
        "bed_contact_area_mm2": float(best["bed_contact_mm2"]),
        "fits_bed": bool(best["fits_bed"]),
        "standing_stable": bool(best["standing_stable"]),
        "slenderness_z": float(best["slenderness_z"]),
        "min_z_neck_span_mm": float(best["min_z_neck_span_mm"]),
        "extents_mm": [float(x) for x in out_mesh.extents],
    }
    return out_mesh, T_full, audit


def add_drain_and_vent_holes(
    mesh: trimesh.Trimesh,
    wall_mm: float = 3.0,
    hole_diam_mm: float = 4.5,
) -> Tuple[trimesh.Trimesh, Dict[str, Any]]:
    """Punch paired bottom drain hole and top/rear vent hole through a closed hollow shell for SLA/SLS escape."""
    return punch_paired_drain_and_vent_holes(mesh, wall_mm=wall_mm, hole_diam_mm=hole_diam_mm)


def audit_structural_printability(
    mesh: trimesh.Trimesh,
    printer: PrinterProfile,
    wall_loops: int = 3,
) -> Dict[str, Any]:
    """Inspect thinnest interior Z neck vs closed perimeter capacity and Z-interlayer delamination risk."""
    if len(mesh.faces) == 0 or len(mesh.vertices) == 0:
        return {
            "min_neck_diameter_mm": 0.0,
            "min_neck_z_mm": 0.0,
            "slenderness_z": 0.0,
            "wall_loops_evaluated": int(wall_loops),
            "recommended_wall_loops": int(wall_loops),
            "min_closed_wall_span_mm": 0.0,
            "neck_accommodates_closed_walls": True,
            "z_delamination_risk": "low",
        }

    work = mesh
    if len(mesh.faces) > 30000:
        try:
            vs, fs = fast_simplification.simplify(
                np.asarray(mesh.vertices, dtype=np.float64),
                np.asarray(mesh.faces, dtype=np.int64),
                target_count=15000,
                agg=5,
            )
            if len(fs) >= 12:
                work = trimesh.Trimesh(vertices=vs, faces=fs, process=False)
        except Exception:
            work = mesh

    bmin, bmax = work.bounds
    ext = np.maximum(work.extents, 1e-6)
    z0, z1 = float(bmin[2]), float(bmax[2])
    h = max(float(ext[2]), 1e-6)
    z_samples = np.linspace(z0 + 0.08 * h, z1 - 0.08 * h, 14)

    min_d = float(min(ext[0], ext[1]))
    min_z = float(z0 + 0.5 * h)
    for z in z_samples:
        try:
            sec = work.section(plane_origin=[0.0, 0.0, float(z)], plane_normal=[0.0, 0.0, 1.0])
            if sec is None:
                continue
            sp, _ = sec.to_2D()
            polys = [p for p in sp.polygons_full if getattr(p, "area", 0.0) > 0.05]
            if not polys:
                continue
            max_a = max(float(p.area) for p in polys)
            d_eq = 2.0 * math.sqrt(max_a / math.pi)
            if d_eq < min_d:
                min_d = d_eq
                min_z = float(z)
        except Exception:
            continue

    slenderness_z = float(h / max(float(min(ext[0], ext[1])), 1e-3))
    eff_loops = int(wall_loops)
    if printer.nozzle_mm >= 0.2:
        rec_loops = 4 if (slenderness_z >= 2.4 or min_d < 8.0) else max(3, eff_loops)
    else:
        rec_loops = eff_loops
    min_span = round(2.0 * eff_loops * float(printer.nozzle_mm), 3)
    accommodates = bool(min_d >= min_span)
    if slenderness_z >= 2.8 or (h >= 45.0 and min_d < 6.5):
        risk = "high"
    elif slenderness_z >= 2.1:
        risk = "moderate"
    else:
        risk = "low"

    return {
        "min_neck_diameter_mm": round(float(min_d), 2),
        "min_neck_z_mm": round(float(min_z), 2),
        "slenderness_z": round(float(slenderness_z), 3),
        "wall_loops_evaluated": eff_loops,
        "recommended_wall_loops": int(rec_loops),
        "min_closed_wall_span_mm": min_span,
        "neck_accommodates_closed_walls": accommodates,
        "z_delamination_risk": risk,
    }


def _make_d_keyed_pin_manifold(
    radius: float,
    length: float,
    chamfer: float = 0.7,
    anchor_extra: float = 0.0,
) -> m3d.Manifold:
    """Create a D-keyed cylindrical peg aligned along +Z (origin at z=0, extending to z=length)."""
    ch = min(chamfer, 0.45 * radius, 0.35 * length)
    shaft_len = max(length - ch, 0.5)
    body = m3d.Manifold.cylinder(shaft_len + anchor_extra, radius, radius, 40, False).translate([0.0, 0.0, -anchor_extra])
    tip = m3d.Manifold.cylinder(ch, radius, max(radius - ch, 0.4), 40, False).translate([0.0, 0.0, shaft_len])
    peg = body + tip
    # D-flat key at y = +0.85 * radius
    half_box = m3d.Manifold.cube([radius * 3.0, radius * 3.0, length + anchor_extra + 2.0], True).translate(
        [0.0, 0.85 * radius - radius * 1.5, (length - anchor_extra) * 0.5]
    )
    return peg ^ half_box


def generate_tolerance_coupon(
    out_stl: Path,
    joint_type: str = "dowel_keyed",
    base_clearance_mm: float = 0.20,
    pin_radius_mm: float = 4.0,
) -> Dict[str, Any]:
    """Generate a compact calibration coupon plate with 4 clearance sockets + matching test peg."""
    out_stl.parent.mkdir(parents=True, exist_ok=True)
    clearances = [
        round(max(0.10, base_clearance_mm - 0.05), 3),
        round(max(0.10, base_clearance_mm), 3),
        round(base_clearance_mm + 0.05, 3),
        round(base_clearance_mm + 0.10, 3),
    ]

    plate_w, plate_d, plate_h = 68.0, 24.0, 10.0
    plate = m3d.Manifold.cube([plate_w, plate_d, plate_h], False)

    x_centers = [11.0, 26.5, 42.0, 57.5]
    sock_depth = 7.8
    for idx, (xc, clr) in enumerate(zip(x_centers, clearances)):
        sr = pin_radius_mm + clr
        sock = _make_d_keyed_pin_manifold(sr, sock_depth, chamfer=0.1, anchor_extra=0.0)
        # Flip socket so mouth sits on top face z=plate_h, extending downward into plate
        mouth_ch = m3d.Manifold.cylinder(0.6, sr, sr + 0.6, 36, False).translate([0.0, 0.0, sock_depth - 0.6])
        sock_full = (sock + mouth_ch).translate([xc, plate_d * 0.55, plate_h - sock_depth + 0.15])
        plate = plate - sock_full
        # Cut idx+1 tactile identification notches along front rim (y=0)
        for nk in range(idx + 1):
            nx = xc - (idx * 1.3) + nk * 2.6
            notch = m3d.Manifold.cube([1.3, 3.2, 2.2], True).translate([nx, 0.8, plate_h - 0.5])
            plate = plate - notch

    # Matching male test peg with ergonomic base flange beside plate at x=plate_w+9
    peg_x = plate_w + 10.0
    peg_y = plate_d * 0.5
    knob = m3d.Manifold.cylinder(5.0, pin_radius_mm + 2.8, pin_radius_mm + 2.8, 36, False)
    peg_top = _make_d_keyed_pin_manifold(pin_radius_mm, sock_depth - 0.6, chamfer=0.7, anchor_extra=1.2).translate([0.0, 0.0, 5.0])
    test_peg = (knob + peg_top).translate([peg_x, peg_y, 0.0])

    combined = plate + test_peg
    mesh = from_manifold(combined)
    mesh.export(str(out_stl))

    return {
        "coupon_stl": str(out_stl),
        "joint_type": joint_type,
        "pin_radius_mm": float(pin_radius_mm),
        "clearances_mm": clearances,
        "watertight": bool(mesh.is_watertight),
        "components": int(len(combined.decompose())),
        "extents_mm": [float(x) for x in mesh.extents],
    }


def slice_with_bambu_studio(
    stl_paths: List[Path],
    out_gcode_3mf: Path,
    printer: PrinterProfile,
    material: MaterialProfile,
    overhang_pct: float = 0.0,
    bed_contact_ratio: float = 0.1,
    layer_height_mm: Optional[float] = None,
    wall_loops: Optional[int] = None,
    infill_pct: Optional[int] = None,
    bambu_exe: Optional[str] = None,
) -> Dict[str, Any]:
    """Slice one or more oriented part STLs via headless Bambu Studio CLI and audit plate G-code metrics."""
    import subprocess
    from .config import resolve_default_bambu_exe

    bambu_exe = bambu_exe or resolve_default_bambu_exe()

    compat_ok, compat_issues = check_hardware_material_compatibility(printer, material)
    if not compat_ok:
        return {
            "slice_ok": False,
            "reason": "incompatible_hardware_material: " + "; ".join(compat_issues),
            "compatibility_issues": compat_issues,
        }

    exe = Path(bambu_exe)
    if not exe.exists():
        return {"slice_ok": False, "reason": f"bambu-studio.exe not found at {bambu_exe}"}
    f_json = resolve_filament_json_for_printer(printer, material)
    if not (printer.bambu_machine_json and printer.bambu_process_json and f_json):
        return {"slice_ok": False, "reason": f"Non-Bambu hardware/material profile ({printer.name}/{material.name})"}

    m_json = Path(printer.bambu_machine_json)
    p_json = Path(printer.bambu_process_json)
    if not (m_json.exists() and p_json.exists() and f_json.exists()):
        return {"slice_ok": False, "reason": "Missing Bambu Studio BBL system profile JSON"}

    lh = float(layer_height_mm or material.default_layer_mm)
    loops = int(wall_loops or material.default_wall_loops)
    inf = int(infill_pct or material.default_infill_pct)
    need_support = overhang_pct >= 8.0
    need_brim = bed_contact_ratio < 0.04

    proc_overrides: Dict[str, Any] = {
        "layer_height": f"{lh:.2f}",
        "wall_loops": str(loops),
        "sparse_infill_density": f"{inf}%",
        "elefant_foot_compensation": "0.15",
    }
    if need_support:
        proc_overrides.update(
            {
                "enable_support": "1",
                "support_type": material.default_support_type if material.default_support_type != "none" else "tree(auto)",
                "support_on_build_plate_only": "1",
            }
        )
    if need_brim:
        proc_overrides["brim_width"] = "5"

    with tempfile.TemporaryDirectory() as td_str:
        td = Path(td_str)
        mach_cfg = resolve_bambu_profile_json(m_json)
        mach_tmp = td / "mach_custom.json"
        mach_tmp.write_text(json.dumps(mach_cfg, indent=2), encoding="utf-8")

        proc_cfg = resolve_bambu_profile_json(p_json, proc_overrides)
        proc_tmp = td / "proc_custom.json"
        proc_tmp.write_text(json.dumps(proc_cfg, indent=2), encoding="utf-8")

        fil_cfg = resolve_bambu_profile_json(
            f_json,
            {
                "filament_density": [str(material.density_g_cm3)],
                "filament_diameter": ["1.75"],
            },
        )
        fil_tmp = td / "fil_custom.json"
        fil_tmp.write_text(json.dumps(fil_cfg, indent=2), encoding="utf-8")

        # Bambu CLI requires --export-3mf to be relative to --outputdir
        rel_name = "sliced.gcode.3mf"
        cmd = [
            str(exe),
            "--arrange", "1",
            "--avoid-extrusion-cali-region",
            "--ensure-on-bed",
            "--load-settings", f"{mach_tmp};{proc_tmp}",
            "--load-filaments", str(fil_tmp),
            "--slice", "0",
            "--outputdir", str(td),
            "--export-3mf", rel_name,
        ] + [str(Path(p).resolve()) for p in stl_paths]

        # Two observed intermittent Windows failures. Never accept a partial
        # archive from the previous process or retry profile/geometry errors.
        retries = []
        for attempt in range(4):
            produced = td / cmd[cmd.index("--export-3mf") + 1]
            proc = subprocess.run(cmd, capture_output=True, text=True, timeout=360, cwd=str(td))
            if proc.returncode not in (3221225477, 3221225480) or attempt == 3:
                break
            retries.append(proc.returncode)
            cmd[cmd.index("--export-3mf") + 1] = f"retry_{attempt+1}.gcode.3mf"
        if proc.returncode != 0 or not produced.exists():
            return {
                "slice_ok": False,
                "retry_exit_codes": retries,
                "returncode": int(proc.returncode),
                "reason": (proc.stdout + "\n" + proc.stderr)[-800:],
            }

        out_gcode_3mf.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(produced, out_gcode_3mf)

    # Parse G-code & slice_info.config inside produced .gcode.3mf
    total_time_s = 0.0
    total_length_mm = 0.0
    total_weight_g = 0.0
    total_layers = 0
    gcode_bytes = 0
    n_plates = 0
    support_used = False
    outside_bed = False

    with zipfile.ZipFile(out_gcode_3mf, "r") as zf:
        gcode_files = sorted(n for n in zf.namelist() if re.match(r"Metadata/plate_\d+\.gcode$", n))
        n_plates = len(gcode_files)
        for gf in gcode_files:
            raw_bytes = zf.read(gf)
            gcode_bytes += len(raw_bytes)
            head = raw_bytes[:4000].decode("utf-8", errors="ignore")
            m_len = re.search(r"total filament length \[mm\]\s*:\s*([0-9.]+)", head)
            if m_len:
                total_length_mm += float(m_len.group(1))
            m_wt = re.search(r"total filament weight \[g\]\s*:\s*([0-9.]+)", head)
            if m_wt:
                total_weight_g += float(m_wt.group(1))
            m_lay = re.search(r"total layer number\s*:\s*(\d+)", head)
            if m_lay:
                total_layers = max(total_layers, int(m_lay.group(1)))

        if "Metadata/slice_info.config" in zf.namelist():
            xml_txt = zf.read("Metadata/slice_info.config").decode("utf-8", errors="ignore")
            try:
                root = ET.fromstring(xml_txt)
                for plate in root.findall("plate"):
                    for meta in plate.findall("metadata"):
                        k, val = meta.attrib.get("key"), meta.attrib.get("value", "")
                        if k == "prediction" and val:
                            total_time_s += float(val)
                        elif k == "weight" and val:
                            pass
                        elif k == "support_used" and val == "true":
                            support_used = True
                        elif k == "outside" and val == "true":
                            outside_bed = True
            except Exception:
                pass

    if total_weight_g <= 0.0 and total_length_mm > 0.0:
        area_mm2 = math.pi * (1.75 * 0.5) ** 2
        total_weight_g = (total_length_mm * area_mm2 / 1000.0) * float(material.density_g_cm3)

    return {
        "slice_ok": bool(gcode_bytes > 0),
        "retry_exit_codes": retries,
        "gcode_3mf": str(out_gcode_3mf),
        "printer": printer.name,
        "material": material.name,
        "n_plates": n_plates,
        "gcode_bytes_total": int(gcode_bytes),
        "estimated_print_time_s": float(total_time_s),
        "estimated_filament_mm": float(total_length_mm),
        "estimated_filament_g": float(round(total_weight_g, 2)),
        "layer_count": int(total_layers),
        "support_used": bool(support_used),
        "outside_bed": bool(outside_bed),
        "settings_used": proc_overrides,
    }


def optimize_for_3d_printing(
    mesh: trimesh.Trimesh,
    out_dir: Path,
    stem: str = "model",
    printer_name: str = "bambu_x1c",
    material_name: str = "PLA",
    shell_wall_mm: Optional[float] = None,
    open_bottom: bool = False,
    drain_hole_mm: Optional[float] = None,
    layer_height_mm: Optional[float] = None,
    infill_pct: Optional[int] = None,
    wall_loops: Optional[int] = None,
    generate_coupon: bool = True,
    run_slicer: bool = True,
    prim_model: Optional[PrimitiveModel] = None,
    config: Optional[OptimizationConfig] = None,
    adaptive_wall: bool = False,
    infill_lattice: str = "none",
    gyroid_period_mm: float = 16.0,
    gyroid_wall_mm: float = 1.4,
) -> Dict[str, Any]:
    """End-to-end 3D-printing pipeline: orientation -> hollowing/drains -> DFM -> Bambu X1C slice & audit."""
    out_dir.mkdir(parents=True, exist_ok=True)
    printer = get_printer_profile(printer_name)
    material = get_material_profile(material_name)
    want_drains = bool(
        shell_wall_mm is not None
        and not open_bottom
        and (printer.needs_drain_holes or (drain_hole_mm is not None and drain_hole_mm > 0))
    )
    eff_drain_mm = float(drain_hole_mm or 5.0) if want_drains else None

    cfg = config or OptimizationConfig(
        min_wall_mm=printer.min_wall_mm,
        overhang_deg=printer.overhang_deg,
        shell_wall_mm=shell_wall_mm,
        open_bottom=open_bottom,
        drain_hole_mm=eff_drain_mm,
    )
    cfg.min_wall_mm = max(cfg.min_wall_mm, printer.min_wall_mm)
    cfg.overhang_deg = printer.overhang_deg
    cfg.shell_wall_mm = shell_wall_mm
    cfg.open_bottom = open_bottom
    cfg.drain_hole_mm = eff_drain_mm
    cfg.adaptive_wall = bool(adaptive_wall or cfg.adaptive_wall)
    if infill_lattice and infill_lattice != "none":
        cfg.infill_lattice = str(infill_lattice)
    cfg.gyroid_period_mm = float(gyroid_period_mm)
    cfg.gyroid_wall_mm = float(gyroid_wall_mm)

    # 1. Optimal print orientation BEFORE optional hollowing so drains/openings align with build plate
    oriented, T_orient, orient_audit = optimize_print_orientation(mesh, printer, prim_model=prim_model)

    # 2. Optional constant-wall shelling (including single deduplicated paired drain+vent punch) & DFM audit
    work_mesh, eng_meta = condition_for_manufacturing(oriented, cfg, work_dir=out_dir)
    drain_meta: Dict[str, Any] = eng_meta.get("shell", {}).get("drain_holes", {"holes_added": 0})
    dfm_final = eng_meta.get("dfm") or audit_dfm(work_mesh, cfg)

    pre_struct = audit_structural_printability(
        work_mesh,
        printer,
        wall_loops=int(wall_loops or material.default_wall_loops),
    )
    if wall_loops is not None:
        eff_wall_loops = int(wall_loops)
    elif printer.nozzle_mm >= 0.2:
        eff_wall_loops = int(max(material.default_wall_loops, pre_struct["recommended_wall_loops"]))
    else:
        eff_wall_loops = int(material.default_wall_loops)
    struct_audit = audit_structural_printability(work_mesh, printer, wall_loops=eff_wall_loops)
    compat_ok, compat_issues = check_hardware_material_compatibility(printer, material)

    stl_path = out_dir / f"{stem}_{printer.name}_print.stl"
    work_mesh.export(str(stl_path))

    coupon_meta: Optional[Dict[str, Any]] = None
    if generate_coupon:
        coupon_meta = generate_tolerance_coupon(
            out_dir / f"{stem}_tolerance_coupon.stl",
            base_clearance_mm=printer.xy_clearance_mm,
        )

    total_area = max(float(work_mesh.area), 1e-9)
    bed_contact_ratio = float(dfm_final.get("base_contact_area_mm2", 0.0) / total_area)

    slice_meta: Dict[str, Any] = {"slice_ok": False, "reason": "skipped"}
    if run_slicer and orient_audit.get("fits_bed", False):
        slice_meta = slice_with_bambu_studio(
            [stl_path],
            out_dir / f"{stem}_{printer.name}.gcode.3mf",
            printer=printer,
            material=material,
            overhang_pct=float(dfm_final.get("overhang_area_pct", 0.0)),
            bed_contact_ratio=bed_contact_ratio,
            layer_height_mm=layer_height_mm,
            wall_loops=eff_wall_loops,
            infill_pct=infill_pct,
        )
    elif run_slicer and not orient_audit.get("fits_bed", False):
        slice_meta = {"slice_ok": False, "reason": "exceeds_build_volume_requires_assembly_split"}

    report = {
        "printer": printer.name,
        "material": material.name,
        "stl_path": str(stl_path),
        "orientation": orient_audit,
        "shell": eng_meta.get("shell", {"shelled": False}),
        "drain_holes": drain_meta,
        "dfm": dfm_final,
        "structural_mechanics": struct_audit,
        "hardware_compatibility": {
            "compatible": compat_ok,
            "issues": compat_issues,
            "notes": material.mechanical_notes,
        },
        "coupon": coupon_meta,
        "slicer": slice_meta,
    }
    (out_dir / "print_report.json").write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")

    md_lines = [
        f"# 3D Printing Optimization Report (`{stem}`)",
        "",
        f"- **Printer / Material**: `{printer.display_name}` / `{material.name}` (hardware_compatible=`{compat_ok}`)",
        f"- **Oriented Extents**: `{[round(x, 2) for x in work_mesh.extents]} mm` (`fits_bed={orient_audit['fits_bed']}`, `slenderness_z={struct_audit['slenderness_z']}`, `min_neck={struct_audit['min_neck_diameter_mm']} mm`)",
        f"- **Overhang Reduction**: `{orient_audit['before_overhang_pct']:.1f}% → {orient_audit['after_overhang_pct']:.1f}%` (support volume proxy `- {orient_audit['support_volume_reduction_pct']:.1f}%`)",
        f"- **DFM Wall / Contact**: min/med `{dfm_final.get('wall_min_mm', 0):.2f} / {dfm_final.get('wall_median_mm', 0):.2f} mm`, base contact `{dfm_final.get('base_contact_area_mm2', 0):.1f} mm²`, standing stable `{dfm_final.get('standing_stable')}`",
        f"- **Structural Mechanics**: `wall_loops={eff_wall_loops}`, `z_delamination_risk={struct_audit['z_delamination_risk']}`, `neck_accommodates_closed_walls={struct_audit['neck_accommodates_closed_walls']}`",
    ]
    if compat_issues:
        md_lines.append(f"- **Hardware Compatibility Warnings**: `{'; '.join(compat_issues)}`")
    if slice_meta.get("slice_ok"):
        mins = slice_meta["estimated_print_time_s"] / 60.0
        md_lines.append(
            f"- **Bambu Studio Slice**: `PASS` (`{slice_meta['n_plates']}` plate, `{slice_meta['layer_count']}` layers, `{mins:.1f} min`, `{slice_meta['estimated_filament_g']:.2f} g`, outside_bed=`{slice_meta['outside_bed']}`)"
        )
    else:
        md_lines.append(f"- **Bambu Studio Slice**: `{slice_meta.get('reason')}`")
    (out_dir / "print_report.md").write_text("\n".join(md_lines) + "\n", encoding="utf-8")
    return report
