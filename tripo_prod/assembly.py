"""Design-for-Assembly (DFA) multi-part splitting, mechanical joinery, interference verification, & exports."""

from __future__ import annotations

from dataclasses import dataclass, field
from io import BytesIO
import json
import math
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import cadquery as cq
import fast_simplification
import manifold3d as m3d
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import numpy as np
from OCP.BRep import BRep_Builder, BRep_Tool
from OCP.BRepBuilderAPI import (
    BRepBuilderAPI_MakeEdge,
    BRepBuilderAPI_MakeFace,
    BRepBuilderAPI_MakePolygon,
    BRepBuilderAPI_MakeSolid,
    BRepBuilderAPI_MakeVertex,
    BRepBuilderAPI_MakeWire,
    BRepBuilderAPI_Sewing,
)
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepLib import BRepLib
from OCP.ShapeFix import ShapeFix_Shell, ShapeFix_Solid
from OCP.ShapeUpgrade import ShapeUpgrade_UnifySameDomain
from OCP.STEPControl import STEPControl_Reader
from OCP.TopAbs import TopAbs_FACE, TopAbs_SHELL, TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS, TopoDS_Compound, TopoDS_Shell
from OCP.gp import gp_Pnt
from PIL import Image, ImageDraw
from scipy.ndimage import binary_dilation
from scipy.spatial import cKDTree
from shapely.geometry import MultiPolygon, Polygon
from shapely.ops import polylabel, unary_union
import trimesh

from .preprocess import from_manifold, to_manifold, vtk_isosurface, vtk_voxelize_solid
from .primitives import PrimitiveModel
from .print_optimizer import (
    _make_d_keyed_pin_manifold,
    generate_tolerance_coupon,
    optimize_print_orientation,
    slice_with_bambu_studio,
)
from .print_profiles import (
    MaterialProfile,
    PrinterProfile,
    get_material_profile,
    get_printer_profile,
)


PART_PALETTE_RGBA = [
    (0.20, 0.48, 0.82, 1.0),  # Industrial Blue
    (0.84, 0.50, 0.18, 1.0),  # Anodized Amber
    (0.20, 0.66, 0.46, 1.0),  # Sage Teal
    (0.56, 0.38, 0.78, 1.0),  # Slate Purple
    (0.76, 0.28, 0.34, 1.0),  # Muted Coral
    (0.32, 0.62, 0.72, 1.0),  # Cerulean
    (0.55, 0.58, 0.30, 1.0),  # Olive Brass
    (0.45, 0.47, 0.52, 1.0),  # Graphite
]


@dataclass
class SplitPlane:
    """Plane separating parent (-normal side) and child (+normal side), optionally localized or globally curved."""

    normal: np.ndarray  # unit (3,) pointing from parent -> child
    offset: float       # x . normal = offset
    reason: str
    joint_type: str = "auto"
    local_center_world: Optional[np.ndarray] = None
    local_radius_mm: Optional[float] = None
    curved_valley: bool = False
    valley_harmonics: Optional[List[float]] = None
    valley_amplitude_mm: float = 0.0
    global_curved: bool = False
    valley_center_uv: Tuple[float, float] = (0.0, 0.0)
    valley_r_scale: float = 0.0
    valley_w_lim: float = 0.0


@dataclass
class JointRecord:
    """Mechanical connector synthesized across an assembly interface."""

    joint_id: int
    parent_part_id: int
    child_part_id: int
    joint_type: str
    plane_normal: np.ndarray
    plane_offset: float
    insertion_axis: np.ndarray
    insertion_depth_mm: float
    xy_clearance_mm: float
    z_clearance_mm: float
    anchor_centers_world: List[List[float]]
    section_center_world: List[float]
    hardware_notes: str = ""
    sweep_max_overlap_mm3: float = 0.0
    sweep_pass: bool = True


@dataclass
class AssemblyPart:
    """Single manufacturable component in assembled and print-bed frames."""

    part_id: int
    name: str
    role: str
    mesh_assembled: trimesh.Trimesh
    mesh_print: trimesh.Trimesh
    manifold_assembled: m3d.Manifold
    print_transform: np.ndarray
    parent_id: Optional[int]
    insertion_axis: Optional[np.ndarray]
    extents_print_mm: List[float]
    volume_mm3: float
    orientation_audit: Dict[str, Any] = field(default_factory=dict)


@dataclass
class AssemblyVerification:
    """Quantitative checks across all parts and joints."""

    all_watertight: bool
    all_single_component: bool
    max_collision_mm3: float
    collision_free: bool
    all_sweeps_pass: bool
    all_fit_bed: bool
    step_valid: Optional[bool] = None
    step_solids: Optional[int] = None
    deadlock_free_sequence: bool = True
    assembly_order: List[int] = field(default_factory=list)
    assembly_stages: Dict[int, int] = field(default_factory=dict)
    notes: List[str] = field(default_factory=list)


@dataclass
class AssemblyResult:
    """Complete DFA deliverables, BOM, verification, and file paths."""

    parts: List[AssemblyPart]
    joints: List[JointRecord]
    verification: AssemblyVerification
    slicer_audit: Dict[str, Any]
    files: Dict[str, str]
    bom: Dict[str, Any]


def _orthonormal_frame(normal: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    n = np.asarray(normal, dtype=np.float64)
    n /= max(float(np.linalg.norm(n)), 1e-15)
    ref = np.array([1.0, 0.0, 0.0]) if abs(n[0]) < 0.85 else np.array([0.0, 1.0, 0.0])
    u = np.cross(n, ref)
    u /= max(float(np.linalg.norm(u)), 1e-15)
    v = np.cross(n, u)
    v /= max(float(np.linalg.norm(v)), 1e-15)
    return u, v, n


def _local_to_world_4x4(origin: np.ndarray, u: np.ndarray, v: np.ndarray, n: np.ndarray) -> np.ndarray:
    M = np.eye(4, dtype=np.float64)
    M[:3, 0] = u
    M[:3, 1] = v
    M[:3, 2] = n
    M[:3, 3] = origin
    return M


def _orient_ring_coords(coords: np.ndarray, want_ccw: bool) -> np.ndarray:
    x, y = coords[:, 0], coords[:, 1]
    area2 = float(np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y))
    if (area2 > 0) != want_ccw:
        return coords[::-1].copy()
    return coords


def _extrude_polygon_manifold(poly: Polygon, z0: float, z1: float) -> Optional[m3d.Manifold]:
    """Extrude a Shapely 2D Polygon (including holes) along local +Z from z0 to z1 as watertight Manifold."""
    if poly.is_empty or poly.area < 0.25 or z1 <= z0 + 1e-4:
        return None
    try:
        ext = _orient_ring_coords(np.asarray(poly.exterior.coords[:-1], dtype=np.float64), want_ccw=True)
        rings = [ext]
        for hole in poly.interiors:
            hr = np.asarray(hole.coords[:-1], dtype=np.float64)
            if len(hr) >= 3:
                rings.append(_orient_ring_coords(hr, want_ccw=False))
        cs = m3d.CrossSection(rings)
        man = m3d.Manifold.extrude(cs, float(z1 - z0))
        if abs(z0) > 1e-9:
            man = man.translate([0.0, 0.0, float(z0)])
        if man.status() == m3d.Error.NoError and man.volume() > 1e-3:
            return man
    except Exception:
        return None
    return None


def _slice_polys_2d(
    mesh: trimesh.Trimesh,
    origin: np.ndarray,
    u: np.ndarray,
    v: np.ndarray,
    n: np.ndarray,
) -> List[Polygon]:
    """Slice a closed mesh cleanly on plane (origin, n) and return Shapely polygons in local (u, v)."""
    try:
        sec = mesh.section(plane_origin=origin, plane_normal=n)
        if sec is None:
            return []
        T_loc_to_w = _local_to_world_4x4(origin, u, v, n)
        T_w_to_loc = np.linalg.inv(T_loc_to_w)
        sp, _ = sec.to_2D(T_w_to_loc)
        polys = [g for g in sp.polygons_full if isinstance(g, Polygon) and g.is_valid and g.area > 0.2]
        if not polys:
            # Try buffering invalid tiny artifacts
            fixed = []
            for g in sp.polygons_full:
                gg = g.buffer(0)
                if isinstance(gg, Polygon) and gg.area > 0.2:
                    fixed.append(gg)
                elif isinstance(gg, MultiPolygon):
                    fixed.extend([sub for sub in gg.geoms if sub.area > 0.2])
            polys = fixed
        polys.sort(key=lambda g: -g.area)
        return polys
    except Exception:
        return []


def split_solid_cleanly(
    part_man: m3d.Manifold,
    normal: np.ndarray,
    offset: float,
    min_frag_ratio: float = 0.015,
    min_frag_thickness_mm: float = 5.0,
) -> Tuple[List[m3d.Manifold], List[m3d.Manifold]]:
    """Trim manifold cleanly along x.n = offset, decompose, and re-merge tiny floating shards."""
    n = np.asarray(normal, dtype=np.float64)
    n /= max(float(np.linalg.norm(n)), 1e-15)
    pos_raw = part_man.trim_by_plane(n, float(offset))
    neg_raw = part_man.trim_by_plane(-n, float(-offset))

    pos_comps = [c for c in pos_raw.decompose() if c.volume() > 1e-2]
    neg_comps = [c for c in neg_raw.decompose() if c.volume() > 1e-2]
    if not pos_comps or not neg_comps:
        return pos_comps, neg_comps

    tot_vol = max(float(part_man.volume()), 1e-6)
    min_vol = float(min_frag_ratio) * tot_vol

    def thickness_along_n(c: m3d.Manifold) -> float:
        vp = np.asarray(c.to_mesh().vert_properties[:, :3], dtype=np.float64)
        proj = vp @ n
        return float(np.max(proj) - np.min(proj))

    pos_comps.sort(key=lambda c: -c.volume())
    neg_comps.sort(key=lambda c: -c.volume())

    kept_pos: List[m3d.Manifold] = []
    kept_neg: List[m3d.Manifold] = []

    for c in pos_comps:
        if (c.volume() < min_vol or thickness_along_n(c) < min_frag_thickness_mm) and neg_comps:
            c_br = c + c.translate((-0.03 * n).tolist())
            neg_comps[0] = neg_comps[0] + c_br
        else:
            kept_pos.append(c)

    for c in neg_comps:
        if (c.volume() < min_vol or thickness_along_n(c) < min_frag_thickness_mm) and (kept_pos or pos_comps):
            target = kept_pos if kept_pos else pos_comps
            c_br = c + c.translate((0.03 * n).tolist())
            target[0] = target[0] + c_br
        else:
            kept_neg.append(c)

    if not kept_pos:
        kept_pos = pos_comps[:1]
    if not kept_neg:
        kept_neg = neg_comps[:1]

    # Re-decompose in case merging joined or cleaned topology
    final_pos = [d for c in kept_pos for d in c.decompose() if d.volume() > 1e-2]
    final_neg = [d for c in kept_neg for d in c.decompose() if d.volume() > 1e-2]
    final_pos.sort(key=lambda c: -c.volume())
    final_neg.sort(key=lambda c: -c.volume())
    return final_pos, final_neg


def _union_manifolds(mans: List[m3d.Manifold]) -> Optional[m3d.Manifold]:
    valid = [m for m in mans if m is not None and m.volume() > 1e-3]
    if not valid:
        return None
    if len(valid) == 1:
        return valid[0]
    if hasattr(m3d.Manifold, "batch_boolean"):
        try:
            res = m3d.Manifold.batch_boolean(valid, m3d.OpType.Add)
            if res.volume() > 1e-3:
                return res
        except Exception:
            pass
    cur = valid[0]
    for m in valid[1:]:
        cur = cur + m
    return cur if cur.volume() > 1e-3 else None


def _eval_harmonic_saddle_uv(
    du: np.ndarray,
    dv: np.ndarray,
    r_scale: float,
    coeffs: List[float],
    w_lim: float,
) -> np.ndarray:
    """Evaluate smooth C-inf degree-2 harmonic/ruled saddle heightfield bounded inside (-w_lim, +w_lim)."""
    c = list(coeffs) + [0.0] * max(0, 7 - len(coeffs))
    a0, a1, b1, a2, b2, c_uu, c_vv = (
        float(c[0]),
        float(c[1]),
        float(c[2]),
        float(c[3]),
        float(c[4]),
        float(c[5]),
        float(c[6]),
    )
    r0 = max(float(r_scale), 3.0)
    un = np.asarray(du, dtype=np.float64) / r0
    vn = np.asarray(dv, dtype=np.float64) / r0
    raw = (
        a0
        + a1 * un
        + b1 * vn
        + a2 * (un * un - vn * vn)
        + 2.0 * b2 * un * vn
        + c_uu * (un * un - 0.35)
        + c_vv * (vn * vn - 0.35)
    )
    wl = max(float(w_lim), 1e-6)
    return wl * np.tanh(raw / wl)


def _fit_curved_valley_harmonics(
    mesh: trimesh.Trimesh,
    origin: np.ndarray,
    u: np.ndarray,
    v: np.ndarray,
    n: np.ndarray,
    center_uv: Tuple[float, float],
    r_loc: float,
) -> Tuple[Optional[List[float]], float]:
    """Fit a low-order harmonic saddle tracing the local concave groove / waist pinch around a limb neck."""
    verts = np.asarray(mesh.vertices, dtype=np.float64)
    if len(verts) < 16 or float(r_loc) < 2.5:
        return None, 0.0

    w_lim = float(min(5.0, 0.28 * float(r_loc)))
    rel = verts - np.asarray(origin, dtype=np.float64)[None, :]
    vu = rel @ u
    vv = rel @ v
    vw = rel @ n
    du = vu - float(center_uv[0])
    dv = vv - float(center_uv[1])
    rad = np.hypot(du, dv)

    band = (np.abs(vw) <= w_lim) & (rad <= 1.35 * float(r_loc)) & (rad >= 0.15 * float(r_loc))
    if int(np.sum(band)) < 18:
        return None, 0.0

    is_concave_v = np.zeros(len(verts), dtype=bool)
    try:
        adj = np.asarray(mesh.face_adjacency, dtype=np.int64)
        if len(adj) > 0:
            fc = np.asarray(mesh.triangles_center, dtype=np.float64)
            fn = np.asarray(mesh.face_normals, dtype=np.float64)
            ep = np.asarray(mesh.face_adjacency_edges, dtype=np.int64)
            dc = fc[adj[:, 1]] - fc[adj[:, 0]]
            dlen = np.maximum(np.linalg.norm(dc, axis=1), 1e-9)
            sproj = np.einsum("ij,ij->i", dc, fn[adj[:, 0]]) / dlen
            ce = ep[sproj > 0.03]
            if len(ce) > 0:
                is_concave_v[ce.ravel()] = True
    except Exception:
        pass

    b_idx = np.where(band)[0]
    b_ang = np.arctan2(dv[b_idx], du[b_idx])
    b_du = du[b_idx]
    b_dv = dv[b_idx]
    b_vw = vw[b_idx]
    b_rad = rad[b_idx]
    b_con = is_concave_v[b_idx]

    n_sec = 24
    thetas = np.linspace(-np.pi, np.pi, n_sec, endpoint=False)
    dtheta = (2.0 * np.pi / n_sec) * 0.9
    pts_du: List[float] = []
    pts_dv: List[float] = []
    pts_w: List[float] = []
    for th in thetas:
        diff = np.abs(np.angle(np.exp(1j * (b_ang - th))))
        m_s = diff <= dtheta
        if not np.any(m_s):
            continue
        sub_r = b_rad[m_s]
        sub_w = b_vw[m_s]
        sub_u = b_du[m_s]
        sub_v = b_dv[m_s]
        sub_c = b_con[m_s]
        if np.any(sub_c):
            pick = int(np.argmin(np.where(sub_c, sub_r, 1e9)))
        else:
            pick = int(np.argmin(sub_r))
        pts_du.append(float(sub_u[pick]))
        pts_dv.append(float(sub_v[pick]))
        pts_w.append(float(sub_w[pick]))

    if len(pts_du) < 10:
        return None, 0.0

    r0 = max(float(r_loc), 3.0)
    un = np.asarray(pts_du, dtype=np.float64) / r0
    vn = np.asarray(pts_dv, dtype=np.float64) / r0
    ws = np.asarray(pts_w, dtype=np.float64)
    A = np.column_stack([np.ones_like(un), un, vn, un * un - vn * vn, 2.0 * un * vn])
    ATA = A.T @ A + 1e-2 * np.eye(5, dtype=np.float64)
    ATw = A.T @ ws
    coeffs = np.linalg.solve(ATA, ATw)

    w_eval = _eval_harmonic_saddle_uv(
        np.asarray(pts_du, dtype=np.float64),
        np.asarray(pts_dv, dtype=np.float64),
        r0,
        coeffs.tolist(),
        w_lim,
    )
    amp = 0.5 * float(np.max(w_eval) - np.min(w_eval))
    if amp < 0.25:
        return None, 0.0
    return coeffs.tolist(), amp


def _build_curved_collar_slab_manifold(
    bounds_uv: Tuple[float, float, float, float],
    center_uv: Tuple[float, float],
    r_scale: float,
    coeffs: List[float],
    w_lim: float,
    collar_h: float,
    grid_n: int = 20,
) -> Optional[m3d.Manifold]:
    """Build a watertight 2-surface height-grid slab in local (u,v,w) spanning z_bot(u,v) .. z_bot + collar_h."""
    u0, v0, u1, v1 = bounds_uv
    us = np.linspace(float(u0), float(u1), grid_n)
    vs = np.linspace(float(v0), float(v1), grid_n)
    UU, VV = np.meshgrid(us, vs, indexing="ij")
    ZZ_bot = _eval_harmonic_saddle_uv(UU - float(center_uv[0]), VV - float(center_uv[1]), r_scale, coeffs, w_lim)
    ZZ_top = ZZ_bot + float(collar_h)

    n_pts = grid_n * grid_n
    bot_v = np.column_stack([UU.ravel(), VV.ravel(), ZZ_bot.ravel()])
    top_v = np.column_stack([UU.ravel(), VV.ravel(), ZZ_top.ravel()])
    verts = np.vstack([bot_v, top_v])

    tris: List[Tuple[int, int, int]] = []
    for i in range(grid_n - 1):
        for j in range(grid_n - 1):
            a = i * grid_n + j
            b = (i + 1) * grid_n + j
            c = (i + 1) * grid_n + (j + 1)
            d = i * grid_n + (j + 1)
            # Top face (+w normal)
            ta, tb, tc, td = n_pts + a, n_pts + b, n_pts + c, n_pts + d
            tris.append((ta, tb, tc))
            tris.append((ta, tc, td))
            # Bottom face (-w normal)
            tris.append((a, c, b))
            tris.append((a, d, c))

    def _add_wall(ring_bot: List[int]) -> None:
        for k in range(len(ring_bot) - 1):
            b0, b1 = ring_bot[k], ring_bot[k + 1]
            t0, t1 = n_pts + b0, n_pts + b1
            tris.append((b0, b1, t1))
            tris.append((b0, t1, t0))

    # Perimeter oriented CCW around XY rectangle so side normals face outward
    _add_wall([i * grid_n + 0 for i in range(grid_n)])
    _add_wall([(grid_n - 1) * grid_n + j for j in range(grid_n)])
    _add_wall([i * grid_n + (grid_n - 1) for i in range(grid_n - 1, -1, -1)])
    _add_wall([0 * grid_n + j for j in range(grid_n - 1, -1, -1)])

    sm = trimesh.Trimesh(vertices=verts, faces=np.asarray(tris, dtype=np.int64), process=False)
    sm.fix_normals()
    man = to_manifold(sm)
    if man is not None and man.status() == m3d.Error.NoError and man.volume() > 1e-3:
        return man
    return None


def _should_use_global_curved_seam(
    mesh: trimesh.Trimesh,
    prim_model: Optional[PrimitiveModel],
    seam_mode: str,
) -> bool:
    """Decide whether full-cross-section cuts should follow 3D curved organic contours vs flat planes."""
    mode = (seam_mode or "auto").strip().lower()
    if mode == "planar":
        return False
    if mode == "curved_valley":
        return True
    if len(mesh.faces) < 24:
        return False

    m_chk = mesh
    if len(mesh.faces) > 25000:
        try:
            vs, fs = fast_simplification.simplify(
                np.asarray(mesh.vertices, dtype=np.float64),
                np.asarray(mesh.faces, dtype=np.int64),
                target_count=12000,
                agg=4,
            )
            m_chk = trimesh.Trimesh(vertices=vs, faces=fs, process=False)
            m_chk.fix_normals()
        except Exception:
            m_chk = mesh

    axis_aligned_pct = 0.0
    sharp_ratio = 0.0
    try:
        fn = np.asarray(m_chk.face_normals, dtype=np.float64)
        fa = np.asarray(m_chk.area_faces, dtype=np.float64)
        if len(fn) > 0 and len(fa) == len(fn):
            max_axis = np.max(np.abs(fn), axis=1)
            axis_aligned_pct = 100.0 * float(np.sum(fa[max_axis > np.cos(np.radians(10.0))])) / max(float(np.sum(fa)), 1e-9)
        ang = np.asarray(m_chk.face_adjacency_angles, dtype=np.float64)
        if len(ang) > 0:
            sharp_ratio = float(np.mean(ang > np.radians(32.0)))
    except Exception:
        pass

    # Keep flat Cartesian cuts on hybrid/hard-surface tools with orthogonal faces and sharp mechanical creases
    if axis_aligned_pct > 55.0 or (axis_aligned_pct > 25.0 and sharp_ratio > 0.10):
        return False

    if prim_model is not None and len(mesh.faces) > 0:
        analyt_area = sum(
            p.area for p in prim_model.patches.values() if p.ptype in ("plane", "cylinder", "cone", "sphere")
        )
        return bool((100.0 * analyt_area / max(float(mesh.area), 1e-9)) < 45.0)

    return bool(sharp_ratio < 0.095 or axis_aligned_pct < 18.0)


def _fit_global_curved_seam_harmonics(
    mesh: trimesh.Trimesh,
    origin: np.ndarray,
    u: np.ndarray,
    v: np.ndarray,
    n: np.ndarray,
) -> Optional[Tuple[List[float], Tuple[float, float], float, float, float]]:
    """Fit a smooth global 3D saddle/wave seam heightfield bounded safely inside mesh spans along `n`."""
    verts = np.asarray(mesh.vertices, dtype=np.float64)
    if len(verts) < 24:
        return None
    rel = verts - np.asarray(origin, dtype=np.float64)[None, :]
    vu = rel @ u
    vv = rel @ v
    vw = rel @ n
    vw_min, vw_max = float(np.min(vw)), float(np.max(vw))
    span_n = vw_max - vw_min
    avail_lo = -vw_min - 7.0
    avail_hi = vw_max - 7.0
    max_safe_w = max(0.0, min(avail_lo, avail_hi, 10.5))
    if max_safe_w < 1.6:
        return None

    band_w = max(12.0, 0.14 * span_n)
    m_fp = np.abs(vw) <= band_w
    if int(np.sum(m_fp)) < 24:
        m_fp = np.ones(len(verts), dtype=bool)
    cu = 0.5 * float(np.min(vu[m_fp]) + np.max(vu[m_fp]))
    cv = 0.5 * float(np.min(vv[m_fp]) + np.max(vv[m_fp]))
    span_u = float(np.max(vu[m_fp]) - np.min(vu[m_fp]))
    span_v = float(np.max(vv[m_fp]) - np.min(vv[m_fp]))
    r_scale = max(0.5 * math.hypot(span_u, span_v), 14.0)
    w_lim = float(min(max(3.2, 0.11 * r_scale), max_safe_w))

    du = vu - cu
    dv = vv - cv
    rad = np.hypot(du, dv)
    band = (np.abs(vw) <= w_lim) & (rad >= 0.15 * r_scale)
    if int(np.sum(band)) < 18:
        band = np.abs(vw) <= max(w_lim, band_w)
    if int(np.sum(band)) < 12:
        return None

    is_concave_v = np.zeros(len(verts), dtype=bool)
    try:
        adj = np.asarray(mesh.face_adjacency, dtype=np.int64)
        if len(adj) > 0:
            fc = np.asarray(mesh.triangles_center, dtype=np.float64)
            fn_a = np.asarray(mesh.face_normals, dtype=np.float64)
            ep = np.asarray(mesh.face_adjacency_edges, dtype=np.int64)
            dc = fc[adj[:, 1]] - fc[adj[:, 0]]
            dlen = np.maximum(np.linalg.norm(dc, axis=1), 1e-9)
            sproj = np.einsum("ij,ij->i", dc, fn_a[adj[:, 0]]) / dlen
            ce = ep[sproj > 0.03]
            if len(ce) > 0:
                is_concave_v[ce.ravel()] = True
    except Exception:
        pass

    b_idx = np.where(band)[0]
    b_ang = np.arctan2(dv[b_idx], du[b_idx])
    b_du, b_dv, b_vw, b_rad = du[b_idx], dv[b_idx], vw[b_idx], rad[b_idx]
    b_con = is_concave_v[b_idx]

    n_sec = 24
    thetas = np.linspace(-np.pi, np.pi, n_sec, endpoint=False)
    dtheta = (2.0 * np.pi / n_sec) * 0.9
    pts_du: List[float] = []
    pts_dv: List[float] = []
    pts_w: List[float] = []
    for th in thetas:
        diff = np.abs(np.angle(np.exp(1j * (b_ang - th))))
        m_s = diff <= dtheta
        if not np.any(m_s):
            continue
        sub_r, sub_w, sub_u, sub_v, sub_c = b_rad[m_s], b_vw[m_s], b_du[m_s], b_dv[m_s], b_con[m_s]
        pick = int(np.argmin(np.where(sub_c, sub_r, 1e9))) if np.any(sub_c) else int(np.argmin(sub_r))
        pts_du.append(float(sub_u[pick]))
        pts_dv.append(float(sub_v[pick]))
        pts_w.append(float(sub_w[pick]))

    is_lateral = abs(float(n[2])) < 0.35
    u_vec = np.asarray(u, dtype=np.float64)
    v_vec = np.asarray(v, dtype=np.float64)
    horiz_is_v = abs(float(u_vec[2])) >= abs(float(v_vec[2]))
    coeffs = np.zeros(7, dtype=np.float64)
    actual_amp = 0.0

    if is_lateral:
        # Symmetric vertical-ruled visor arch (dw/dZ_world == 0, dw/d|h| < 0):
        # arches +n at center (h=0) and sweeps -n toward outer edges (|h|->R),
        # guaranteeing +n sub-quadrants slide outward along +-h with zero T-junction collision.
        amp_target = float(min(0.76 * w_lim, max(3.4, 0.085 * r_scale)))
        if horiz_is_v:
            coeffs[6] = -amp_target
        else:
            coeffs[5] = -amp_target
        hs = np.linspace(-0.9, 0.9, 33) * r_scale
        du_s = np.zeros_like(hs) if horiz_is_v else hs
        dv_s = hs if horiz_is_v else np.zeros_like(hs)
        w_ring = _eval_harmonic_saddle_uv(du_s, dv_s, r_scale, coeffs.tolist(), w_lim)
        actual_amp = 0.5 * float(np.max(w_ring) - np.min(w_ring))
    else:
        if len(pts_du) >= 10:
            un = np.asarray(pts_du, dtype=np.float64) / r_scale
            vn = np.asarray(pts_dv, dtype=np.float64) / r_scale
            ws = np.asarray(pts_w, dtype=np.float64)
            A = np.column_stack([np.ones_like(un), un, vn, un * un - vn * vn, 2.0 * un * vn])
            c5 = np.linalg.solve(A.T @ A + 2e-2 * np.eye(5, dtype=np.float64), A.T @ ws)
            c5[0] = 0.0
            coeffs[:5] = c5
            w_eval = _eval_harmonic_saddle_uv(
                np.asarray(pts_du, dtype=np.float64),
                np.asarray(pts_dv, dtype=np.float64),
                r_scale,
                coeffs.tolist(),
                w_lim,
            )
            actual_amp = 0.5 * float(np.max(w_eval) - np.min(w_eval))

        if actual_amp < min(0.62 * w_lim, 3.5):
            pts_band = np.column_stack([du[m_fp], dv[m_fp]])
            theta_p = 0.0
            if len(pts_band) >= 6:
                cov = np.cov(pts_band.T)
                evals, evecs = np.linalg.eigh(cov)
                maj = evecs[:, int(np.argmax(evals))]
                theta_p = float(np.arctan2(maj[1], maj[0]))
            amp_target = float(min(0.82 * w_lim, max(3.8, 0.095 * r_scale)))
            arch = np.array(
                [
                    0.0,
                    0.25 * amp_target * math.cos(theta_p),
                    0.25 * amp_target * math.sin(theta_p),
                    amp_target * math.cos(2.0 * theta_p),
                    amp_target * math.sin(2.0 * theta_p),
                    0.0,
                    0.0,
                ],
                dtype=np.float64,
            )
            coeffs = 0.35 * coeffs + 0.65 * arch
            coeffs[0] = 0.0
            ring_th = np.linspace(-np.pi, np.pi, 32, endpoint=False)
            ru = 0.85 * r_scale * np.cos(ring_th)
            rv = 0.85 * r_scale * np.sin(ring_th)
            w_ring = _eval_harmonic_saddle_uv(ru, rv, r_scale, coeffs.tolist(), w_lim)
            actual_amp = 0.5 * float(np.max(w_ring) - np.min(w_ring))

    if actual_amp < 0.8:
        return None
    return coeffs.tolist(), (cu, cv), float(r_scale), float(w_lim), float(actual_amp)


def split_solid_curved_global(
    part_man: m3d.Manifold,
    normal: np.ndarray,
    offset: float,
    coeffs: List[float],
    center_uv: Tuple[float, float],
    r_scale: float,
    w_lim: float,
    min_frag_ratio: float = 0.012,
    min_frag_vol_mm3: float = 25.0,
) -> Tuple[List[m3d.Manifold], List[m3d.Manifold]]:
    """Split manifold cleanly across a full-span C-inf 3D curved saddle surface & re-merge tiny shards."""
    u, v, n = _orthonormal_frame(normal)
    origin = float(offset) * n
    M_loc_to_w = _local_to_world_4x4(origin, u, v, n)
    m_part = from_manifold(part_man)
    if len(m_part.vertices) < 8:
        return [], []
    rel = np.asarray(m_part.vertices, dtype=np.float64) - origin[None, :]
    vu, vv, vw = rel @ u, rel @ v, rel @ n
    u0, u1 = float(np.min(vu)) - 10.0, float(np.max(vu)) + 10.0
    v0, v1 = float(np.min(vv)) - 10.0, float(np.max(vv)) + 10.0
    z_top_base = float(np.max(vw)) + 25.0

    grid_n = 40
    us = np.linspace(u0, u1, grid_n)
    vs = np.linspace(v0, v1, grid_n)
    UU, VV = np.meshgrid(us, vs, indexing="ij")
    ZZ_bot = _eval_harmonic_saddle_uv(UU - float(center_uv[0]), VV - float(center_uv[1]), r_scale, coeffs, w_lim)
    z_top = max(z_top_base, float(np.max(ZZ_bot)) + 14.0)

    n_pts = grid_n * grid_n
    bot_v = np.column_stack([UU.ravel(), VV.ravel(), ZZ_bot.ravel()])
    top_v = np.column_stack([UU.ravel(), VV.ravel(), np.full(n_pts, z_top, dtype=np.float64)])
    verts = np.vstack([bot_v, top_v])

    tris: List[Tuple[int, int, int]] = []
    for i in range(grid_n - 1):
        for j in range(grid_n - 1):
            a = i * grid_n + j
            b = (i + 1) * grid_n + j
            c = (i + 1) * grid_n + (j + 1)
            d = i * grid_n + (j + 1)
            ta, tb, tc, td = n_pts + a, n_pts + b, n_pts + c, n_pts + d
            tris.append((ta, tb, tc))
            tris.append((ta, tc, td))
            tris.append((a, c, b))
            tris.append((a, d, c))

    def _add_wall(ring_bot: List[int]) -> None:
        for k in range(len(ring_bot) - 1):
            b0, b1 = ring_bot[k], ring_bot[k + 1]
            t0, t1 = n_pts + b0, n_pts + b1
            tris.append((b0, b1, t1))
            tris.append((b0, t1, t0))

    _add_wall([i * grid_n + 0 for i in range(grid_n)])
    _add_wall([(grid_n - 1) * grid_n + j for j in range(grid_n)])
    _add_wall([i * grid_n + (grid_n - 1) for i in range(grid_n - 1, -1, -1)])
    _add_wall([0 * grid_n + j for j in range(grid_n - 1, -1, -1)])

    sm = trimesh.Trimesh(vertices=verts, faces=np.asarray(tris, dtype=np.int64), process=False)
    sm.fix_normals()
    s_upper_loc = to_manifold(sm)
    if s_upper_loc is None or s_upper_loc.status() != m3d.Error.NoError or s_upper_loc.volume() <= 1e-3:
        return [], []
    s_upper = s_upper_loc.transform(M_loc_to_w[:3, :])

    pos_raw = part_man ^ s_upper
    neg_raw = part_man - s_upper
    pos_comps = [c for c in pos_raw.decompose() if c.volume() > 1e-2]
    neg_comps = [c for c in neg_raw.decompose() if c.volume() > 1e-2]
    if not pos_comps or not neg_comps:
        return [], []

    tot_vol = max(float(part_man.volume()), 1e-6)
    min_vol = min(float(min_frag_ratio) * tot_vol, float(min_frag_vol_mm3))
    pos_comps.sort(key=lambda c: -c.volume())
    neg_comps.sort(key=lambda c: -c.volume())

    kept_pos: List[m3d.Manifold] = []
    kept_neg: List[m3d.Manifold] = []
    for c in pos_comps:
        if c.volume() < min_vol and neg_comps:
            neg_comps[0] = neg_comps[0] + (c + c.translate((-0.03 * n).tolist()))
        else:
            kept_pos.append(c)
    for c in neg_comps:
        if c.volume() < min_vol and (kept_pos or pos_comps):
            tgt = kept_pos if kept_pos else pos_comps
            tgt[0] = tgt[0] + (c + c.translate((0.03 * n).tolist()))
        else:
            kept_neg.append(c)

    if not kept_pos:
        kept_pos = pos_comps[:1]
    if not kept_neg:
        kept_neg = neg_comps[:1]

    try:
        pos_u = m3d.Manifold.compose(kept_pos) if len(kept_pos) > 1 else kept_pos[0]
        disjoint_neg: List[m3d.Manifold] = []
        for cn in kept_neg:
            d_cn = cn - pos_u
            if d_cn.status() == m3d.Error.NoError and d_cn.volume() > 1e-2:
                disjoint_neg.extend([c for c in d_cn.decompose() if c.volume() > 1e-2])
        if disjoint_neg:
            kept_neg = disjoint_neg
    except Exception:
        pass

    final_pos = sorted([d for c in kept_pos for d in c.decompose() if d.volume() > 1e-2], key=lambda c: -c.volume())
    final_neg = sorted([d for c in kept_neg for d in c.decompose() if d.volume() > 1e-2], key=lambda c: -c.volume())
    return final_pos, final_neg


def split_solid_localized(
    part_man: m3d.Manifold,
    split_spec: SplitPlane,
) -> Tuple[List[m3d.Manifold], List[m3d.Manifold]]:
    """Detach ONLY the targeted branch at `split_spec` via zero-loss Collar-Disconnect, leaving torso untouched."""
    n = np.asarray(split_spec.normal, dtype=np.float64)
    n /= max(float(np.linalg.norm(n)), 1e-15)
    offset = float(split_spec.offset)

    if split_spec.local_center_world is None or split_spec.local_radius_mm is None:
        return split_solid_cleanly(part_man, n, offset)

    u, v, n = _orthonormal_frame(n)
    origin = offset * n
    M_loc_to_w = _local_to_world_4x4(origin, u, v, n)
    m_part = from_manifold(part_man)
    polys = _slice_polys_2d(m_part, origin, u, v, n)
    if not polys:
        return split_solid_cleanly(part_man, n, offset)

    lc_w = np.asarray(split_spec.local_center_world, dtype=np.float64)
    cu = float(np.dot(lc_w - origin, u))
    cv = float(np.dot(lc_w - origin, v))
    from shapely.geometry import Point as _Pt

    target_pt = _Pt(cu, cv)
    best_poly: Optional[Polygon] = None
    best_d = 1e12
    for pg in polys:
        if pg.contains(target_pt):
            best_poly = pg
            best_d = 0.0
            break
        d_pg = float(pg.distance(target_pt))
        if d_pg < best_d:
            best_d = d_pg
            best_poly = pg

    if best_poly is None or best_d > max(float(split_spec.local_radius_mm) * 0.85, 6.0):
        return split_solid_cleanly(part_man, n, offset)

    # Keep collar clear of any adjacent limb polygons crossing the same plane
    min_other_d = 1e9
    for pg in polys:
        if pg is best_poly:
            continue
        min_other_d = min(min_other_d, float(best_poly.distance(pg)))
    collar_pad = min(2.2, max(0.35, 0.42 * min_other_d))

    use_curved = bool(split_spec.curved_valley and split_spec.valley_harmonics)
    w_lim = float(min(5.0, 0.28 * float(split_spec.local_radius_mm)))
    work_poly = best_poly
    if use_curved:
        band_polys = [best_poly]
        for dz in (-0.55 * w_lim, 0.55 * w_lim):
            s_pls = _slice_polys_2d(m_part, (offset + dz) * n, u, v, n)
            for sp_p in s_pls:
                if sp_p.contains(target_pt) or sp_p.distance(best_poly) <= 1.2:
                    if float(sp_p.area) <= 2.2 * float(best_poly.area):
                        band_polys.append(sp_p)
        u_bp = unary_union(band_polys)
        if isinstance(u_bp, MultiPolygon) and u_bp.geoms:
            u_bp = max(u_bp.geoms, key=lambda g: g.area)
        if isinstance(u_bp, Polygon) and u_bp.area > 0.5:
            work_poly = u_bp

    poly_pad = work_poly.buffer(collar_pad)
    if isinstance(poly_pad, MultiPolygon):
        poly_pad = max(poly_pad.geoms, key=lambda g: g.area)
    if not isinstance(poly_pad, Polygon) or poly_pad.area < 0.5:
        return split_solid_cleanly(part_man, n, offset)

    ext_diag = max(float(np.linalg.norm(m_part.extents)), 10.0)
    collar_h = float(min(3.5, max(1.8, 0.025 * ext_diag)))

    s_col_loc: Optional[m3d.Manifold] = None
    if use_curved and split_spec.valley_harmonics:
        pb = poly_pad.bounds
        slab = _build_curved_collar_slab_manifold(
            (pb[0] - 1.5, pb[1] - 1.5, pb[2] + 1.5, pb[3] + 1.5),
            (cu, cv),
            float(split_spec.local_radius_mm),
            split_spec.valley_harmonics,
            w_lim,
            collar_h,
            grid_n=20,
        )
        prism = _extrude_polygon_manifold(poly_pad, -(w_lim + 3.0), w_lim + collar_h + 3.0)
        if slab is not None and prism is not None:
            inter_c = prism ^ slab
            if inter_c.status() == m3d.Error.NoError and inter_c.volume() > 1e-2:
                s_col_loc = inter_c

    if s_col_loc is None:
        s_col_loc = _extrude_polygon_manifold(poly_pad, 0.0, collar_h)
    if s_col_loc is None:
        return split_solid_cleanly(part_man, n, offset)
    s_collar = s_col_loc.transform(M_loc_to_w[:3, :])

    m_cap_all = part_man ^ s_collar
    m_rem = part_man - s_collar
    cap_comps = [c for c in m_cap_all.decompose() if c.volume() > 1e-2]
    rem_comps = [c for c in m_rem.decompose() if c.volume() > 1e-2]
    if not cap_comps or len(rem_comps) < 2:
        # Collar did not topologically isolate a free branch (e.g., closed loop); avoid slicing trunk unexpectedly
        return [], []

    cap_target_w = (M_loc_to_w @ np.array([cu, cv, 0.5 * collar_h, 1.0]))[:3]

    def _centroid_w(cm: m3d.Manifold) -> np.ndarray:
        bb = cm.bounding_box()
        return 0.5 * (np.asarray(bb[:3], dtype=np.float64) + np.asarray(bb[3:], dtype=np.float64))

    cap_man = min(cap_comps, key=lambda c: float(np.linalg.norm(_centroid_w(c) - cap_target_w)))
    cap_neg = cap_man.translate((-0.22 * n).tolist())
    cap_pos = cap_man.translate((0.22 * n).tolist())

    distal_idx: List[int] = []
    trunk_idx: List[int] = []
    for idx_r, rc in enumerate(rem_comps):
        ov_pos = float((cap_pos ^ rc).volume())
        ov_neg = float((cap_neg ^ rc).volume())
        if ov_pos > 1e-3 and ov_neg <= 1e-4:
            distal_idx.append(idx_r)
        else:
            trunk_idx.append(idx_r)

    if not distal_idx or not trunk_idx:
        return [], []

    # Check if any unconnected distal pieces attach strictly to selected distal_idx
    trunk_man = _union_manifolds([rem_comps[i] for i in trunk_idx])
    if trunk_man is None:
        return [], []

    branch_raw = part_man - trunk_man
    br_comps = sorted([c for c in branch_raw.decompose() if c.volume() > 1e-2], key=lambda c: -c.volume())
    tr_comps = sorted([c for c in trunk_man.decompose() if c.volume() > 1e-2], key=lambda c: -c.volume())
    if not br_comps or not tr_comps:
        return [], []

    branch_main = br_comps[0]
    # Re-attach any tiny residual cap shards belonging to branch onto trunk if needed
    ov_check = float((branch_main ^ tr_comps[0]).volume())
    if ov_check > 0.05:
        branch_main = branch_main - tr_comps[0]
        br2 = sorted([c for c in branch_main.decompose() if c.volume() > 1e-2], key=lambda c: -c.volume())
        if not br2:
            return [], []
        branch_main = br2[0]
    return [branch_main], tr_comps


def _ray_clearance_along(mesh: trimesh.Trimesh, origin_pt: np.ndarray, direction: np.ndarray) -> float:
    """Measure solid thickness inside `mesh` starting near cut plane along `direction`."""
    d = np.asarray(direction, dtype=np.float64)
    d /= max(float(np.linalg.norm(d)), 1e-15)
    start = origin_pt + 0.35 * d
    try:
        locs, _, _ = mesh.ray.intersects_location(
            ray_origins=np.array([start]),
            ray_directions=np.array([d]),
            multiple_hits=True,
        )
        if len(locs) > 0:
            dists = np.linalg.norm(locs - start, axis=1) + 0.35
            valid = dists[dists > 0.5]
            if len(valid) > 0:
                return float(np.min(valid))
    except Exception:
        pass
    ext = np.asarray(mesh.extents, dtype=np.float64)
    return float(max(np.min(ext) * 0.5, 4.0))


def _place_dowel_anchors(poly: Polygon, avail_r: float) -> List[Tuple[float, float]]:
    """Select 1 or 2 well-spaced interior anchor points inside a solid section polygon."""
    minx, miny, maxx, maxy = poly.bounds
    span_x, span_y = maxx - minx, maxy - miny
    cx, cy = float(poly.centroid.x), float(poly.centroid.y)
    pt_best = polylabel(poly, tolerance=0.2)
    bx, by = float(pt_best.x), float(pt_best.y)

    # Try 2 pins along major axis when cross-section is elongated and spacious
    if max(span_x, span_y) > max(4.8 * avail_r, 38.0):
        pts = []
        axis_x = span_x >= span_y
        for sign in (-0.28, 0.28):
            tx = bx + (sign * span_x if axis_x else 0.0)
            ty = by + (0.0 if axis_x else sign * span_y)
            cand = poly.exterior.distance(Polygon([(tx, ty), (tx+0.01, ty), (tx, ty+0.01)]))
            # Check point distance to boundary cleanly
            from shapely.geometry import Point as _Pt

            p_obj = _Pt(tx, ty)
            if poly.contains(p_obj) and poly.boundary.distance(p_obj) >= avail_r + 1.8:
                pts.append((tx, ty))
        if len(pts) == 2:
            return pts
    return [(bx, by)]


def synthesize_joint(
    parent_man: m3d.Manifold,
    child_man: m3d.Manifold,
    plane_normal: np.ndarray,
    plane_offset: float,
    joint_type: str,
    printer: PrinterProfile,
    joint_id: int = 0,
    parent_part_id: int = 0,
    child_part_id: int = 1,
    seam_gap_mm: float = 0.0,
    local_center_world: Optional[np.ndarray] = None,
    local_radius_mm: Optional[float] = None,
    curved_global_meta: Optional[Dict[str, Any]] = None,
) -> Tuple[m3d.Manifold, m3d.Manifold, JointRecord]:
    """Synthesize zero-interference 3D mechanical connector between parent (-n) and child (+n)."""
    u, v, n = _orthonormal_frame(plane_normal)
    origin = float(plane_offset) * n
    M_loc_to_w = _local_to_world_4x4(origin, u, v, n)

    parent_mesh = from_manifold(parent_man)
    child_mesh = from_manifold(child_man)

    def _curved_seam_point_world(px_l: float, py_l: float) -> Tuple[np.ndarray, float]:
        pw0 = (M_loc_to_w @ np.array([px_l, py_l, 0.0, 1.0]))[:3]
        if curved_global_meta is None:
            return pw0, 0.0
        o_u, o_v, o_n = _orthonormal_frame(np.asarray(curved_global_meta["orig_n"], dtype=np.float64))
        o_off = float(curved_global_meta["orig_offset"])
        o_orig = o_off * o_n
        rel_o = pw0 - o_orig
        cu_o, cv_o = curved_global_meta["center_uv"]
        w_o = float(
            _eval_harmonic_saddle_uv(
                np.dot(rel_o, o_u) - float(cu_o),
                np.dot(rel_o, o_v) - float(cv_o),
                float(curved_global_meta["r_scale"]),
                curved_global_meta["coeffs"],
                float(curved_global_meta["w_lim"]),
            )
        )
        pw_s = pw0 + ((o_off + w_o) - float(np.dot(pw0, o_n))) * o_n
        return pw_s, float(np.dot(pw_s - origin, n))

    # Slice inside child (+d) and parent (-d), or intersect a thin shifted 3D band for globally curved seams
    effective_gap = 0.0 if curved_global_meta is not None else max(float(seam_gap_mm), 0.0)
    d_init = max(0.25, 0.5 * effective_gap + 0.35)
    probe_ds = [d_init] + [d for d in (0.55, 1.1, 1.8, 2.6) if d > d_init + 0.05]

    p_polys: List[Polygon] = []
    c_polys: List[Polygon] = []
    inter_polys: List[Polygon] = []
    if curved_global_meta is not None:
        try:
            slab = parent_man ^ child_man.translate((-1.1 * n).tolist())
            if slab.volume() <= 1e-2:
                slab = parent_man ^ child_man.translate((-1.8 * n).tolist())
            if slab.volume() > 1e-2:
                m_slab = from_manifold(slab)
                vw_slab = np.asarray(m_slab.vertices, dtype=np.float64) @ n
                z_lo_s, z_hi_s = float(np.min(vw_slab)), float(np.max(vw_slab))
                zs_probe = np.linspace(z_lo_s + 0.08 * (z_hi_s - z_lo_s), z_hi_s - 0.08 * (z_hi_s - z_lo_s), 9)
                all_slab_p: List[Polygon] = []
                for z_p in zs_probe:
                    all_slab_p.extend(_slice_polys_2d(m_slab, float(z_p) * n, u, v, n))
                if all_slab_p:
                    u_slab = unary_union(all_slab_p).buffer(0.08).buffer(-0.08)
                    if isinstance(u_slab, Polygon) and u_slab.area > 1.0:
                        inter_polys = [u_slab]
                    elif isinstance(u_slab, MultiPolygon):
                        cand_c = sorted([g for g in u_slab.geoms if g.area > 1.0], key=lambda g: -g.area)
                        if cand_c:
                            inter_polys = cand_c
        except Exception:
            inter_polys = []

    if not inter_polys:
        for d_try in probe_ds:
            pp = _slice_polys_2d(parent_mesh, origin - d_try * n, u, v, n)
            cp = _slice_polys_2d(child_mesh, origin + d_try * n, u, v, n)
            if not pp or not cp:
                continue
            ov = unary_union(pp).intersection(unary_union(cp))
            cand_ov: List[Polygon] = []
            if isinstance(ov, Polygon) and ov.area > 0.5:
                cand_ov = [ov]
            elif isinstance(ov, MultiPolygon):
                cand_ov = sorted([g for g in ov.geoms if g.area > 0.5], key=lambda g: -g.area)
            if local_center_world is not None and local_radius_mm is not None and cand_ov:
                from shapely.geometry import Point as _Pt

                lc_w = np.asarray(local_center_world, dtype=np.float64)
                l_pt = _Pt(float(np.dot(lc_w - origin, u)), float(np.dot(lc_w - origin, v)))
                loc_ov = [g for g in cand_ov if g.distance(l_pt) <= float(local_radius_mm) + 6.0]
                if loc_ov:
                    cand_ov = loc_ov
            if cand_ov:
                p_polys, c_polys, inter_polys = pp, cp, cand_ov
                effective_gap = max(effective_gap, 2.0 * max(d_try - 0.35, 0.0))
                break

    if not inter_polys:
        p_polys = _slice_polys_2d(parent_mesh, origin - 0.1 * n, u, v, n)
        c_polys = p_polys
        if p_polys:
            inter_polys = p_polys

    if not inter_polys:
        # Degenerate seam fallback with simple 0.04mm flush relief
        relief_loc = m3d.Manifold.cube([2000.0, 2000.0, 0.25], True).translate([0.0, 0.0, 0.085])
        parent_out = parent_man if curved_global_meta is not None else (parent_man - relief_loc.transform(M_loc_to_w[:3, :]))
        rec = JointRecord(
            joint_id=joint_id,
            parent_part_id=parent_part_id,
            child_part_id=child_part_id,
            joint_type="flush_seam",
            plane_normal=n.copy(),
            plane_offset=float(plane_offset),
            insertion_axis=n.copy(),
            insertion_depth_mm=0.0,
            xy_clearance_mm=printer.xy_clearance_mm,
            z_clearance_mm=printer.z_clearance_mm,
            anchor_centers_world=[origin.tolist()],
            section_center_world=origin.tolist(),
        )
        return parent_out, child_man, rec

    sec_poly = inter_polys[0]
    inscribed_pt = polylabel(sec_poly, tolerance=0.15)
    inscribed_r = float(sec_poly.boundary.distance(inscribed_pt))
    is_annular = len(sec_poly.interiors) > 0
    wall_est = float(2.0 * sec_poly.area / max(sec_poly.length, 1e-6)) if is_annular else float(inscribed_r * 2.0)

    resolved_type = joint_type.lower().strip()
    if resolved_type == "auto":
        if curved_global_meta is not None:
            resolved_type = "dowel_keyed"
        elif is_annular and wall_est <= 16.0:
            resolved_type = "rabbet_lip"
        else:
            resolved_type = "dowel_keyed"

    xy_tol = float(printer.xy_clearance_mm)
    z_tol = float(printer.z_clearance_mm)
    MIN_BLIND_WALL_MM = 0.85

    sec_center_w, _ = _curved_seam_point_world(float(inscribed_pt.x), float(inscribed_pt.y))
    half_gap = 0.5 * effective_gap
    p_depth = _ray_clearance_along(parent_mesh, sec_center_w - half_gap * n, -n)
    c_depth = _ray_clearance_along(child_mesh, sec_center_w + half_gap * n, +n)
    max_anc_top = max(c_depth - MIN_BLIND_WALL_MM, 0.0)
    anchor_reach = half_gap + float(min(max(c_depth * 0.65, 0.9), 1.6, max(max_anc_top, 0.9)))

    male_solids: List[m3d.Manifold] = []
    female_cuts: List[m3d.Manifold] = []
    anchors_w: List[List[float]] = []
    insertion_axis = n.copy()
    insertion_depth = 0.0
    hw_notes = ""

    # Local flush 0.04 mm relief cut ONLY on planar seams (preserves 3D curved saddle contours cleanly)
    if curved_global_meta is None and effective_gap <= 0.15 and min(p_depth, c_depth) > 0.6:
        for ip in inter_polys:
            try:
                rel_poly = ip.buffer(0.25)
                rel_polys = [rel_poly] if isinstance(rel_poly, Polygon) else list(getattr(rel_poly, "geoms", []))
                for rp in rel_polys:
                    if isinstance(rp, Polygon):
                        rel_m = _extrude_polygon_manifold(rp, -0.04, 0.35)
                        if rel_m is not None:
                            female_cuts.append(rel_m)
            except Exception:
                pass

    max_lip_p = p_depth - z_tol - MIN_BLIND_WALL_MM
    max_lip_c = c_depth - MIN_BLIND_WALL_MM
    if resolved_type == "rabbet_lip" and is_annular and min(max_lip_p, max_lip_c) >= 1.4:
        lip_len = float(min(4.2, max(1.4, min(p_depth * 0.65, c_depth * 0.75)), max_lip_p, max_lip_c))
        outer_raw = Polygon(sec_poly.exterior)
        holes_union = unary_union([Polygon(ir) for ir in sec_poly.interiors])
        lip_outer = outer_raw.buffer(-0.46 * wall_est, join_style=2)
        if not lip_outer.is_empty:
            lip_raw = lip_outer.difference(holes_union.buffer(-0.02))
        else:
            lip_raw = Polygon()
        lip_geoms = [lip_raw] if isinstance(lip_raw, Polygon) else [g for g in getattr(lip_raw, "geoms", []) if isinstance(g, Polygon)]
        valid_lip_geoms = [g for g in lip_geoms if g.area > max(0.8, 0.12 * sec_poly.area)]
        if valid_lip_geoms:
            lip_mans = [
                m for g in valid_lip_geoms
                for m in [_extrude_polygon_manifold(g, -(lip_len + half_gap), anchor_reach)]
                if m is not None
            ]
            sock_raw = lip_outer.buffer(xy_tol, join_style=2).difference(holes_union.buffer(-1.2))
            sock_geoms = [sock_raw] if isinstance(sock_raw, Polygon) else [g for g in getattr(sock_raw, "geoms", []) if isinstance(g, Polygon)]
            sock_mans = [
                m for g in sock_geoms if g.area > 0.5
                for m in [_extrude_polygon_manifold(g, -(lip_len + half_gap + z_tol), half_gap + 0.25)]
                if m is not None
            ]
            if lip_mans and sock_mans:
                lip_man = lip_mans[0]
                for lm in lip_mans[1:]:
                    lip_man = lip_man + lm
                sock_man = sock_mans[0]
                for sm in sock_mans[1:]:
                    sock_man = sock_man + sm
                male_solids.append(lip_man)
                female_cuts.append(sock_man)
                insertion_depth = lip_len
                ring_c_w = (M_loc_to_w @ np.array([float(sec_poly.centroid.x), float(sec_poly.centroid.y), 0.0, 1.0]))[:3]
                anchors_w.append(ring_c_w.tolist())
                hw_notes = f"Stepped rabbet wall lip {lip_len:.1f} mm deep, {xy_tol:.2f}/{z_tol:.2f} mm clearance"
        if not male_solids:
            resolved_type = "dowel_keyed"
    elif resolved_type == "rabbet_lip":
        resolved_type = "dowel_keyed"

    max_dt_p = p_depth - z_tol - MIN_BLIND_WALL_MM
    if resolved_type == "dovetail" and not is_annular and inscribed_r >= 5.5 and max_dt_p >= 2.2 and max_anc_top >= 0.9:
        minx, miny, maxx, maxy = sec_poly.bounds
        span_x, span_y = maxx - minx, maxy - miny
        along_u = span_x >= span_y
        axis_len = span_x if along_u else span_y
        cross_len = min(2.0 * inscribed_r, span_y if along_u else span_x)
        dt_w = float(np.clip(cross_len * 0.36, 4.5, 14.0))
        dt_top = dt_w * 1.28
        dt_h = float(min(6.5, max(2.2, min(p_depth * 0.55, cross_len * 0.32)), max_dt_p))
        dt_len = float(np.clip(axis_len * 0.48, 8.0, 36.0))
        # Build trapezoidal profile in XZ, extrude along Y (or rotate 90deg for U/V)
        trap = [
            np.array([
                [-dt_w * 0.5, 1.5],
                [dt_w * 0.5, 1.5],
                [dt_top * 0.5, -dt_h],
                [-dt_top * 0.5, -dt_h],
            ])
        ]
        tongue_raw = m3d.Manifold.extrude(m3d.CrossSection(trap), dt_len).translate([0.0, -0.5 * dt_len, 0.0])
        # Extrude puts Z along original Y, so rotate +90deg around X: (x, y_old, z_old) -> (x, -z_old, y_old)
        # Simpler: build trap in XY where Y = Z_joint? Use rotation 90 deg around X -> wait: let's transform cleanly!
        # Let's map (X -> cross, Z -> along, -Y -> joint_n): wait exact matrix:
        R_dt = np.array([[1, 0, 0], [0, 0, 1], [0, 1, 0]], dtype=np.float64)
        # Rotate extruded polygon (X=width, Y=height [-h..1.5], Z=[0..dt_len]): map Y->joint_n, Z->slide axis
        slope = (dt_top - dt_w) * 0.5 / max(dt_h, 1e-6)
        hw_0 = dt_w * 0.5 + xy_tol * float(np.hypot(1.0, slope))
        hw_bot = hw_0 + slope * (dt_h + z_tol)
        trap_m = [np.array([
            [-dt_w * 0.5, anchor_reach],
            [-dt_w * 0.5, -half_gap],
            [-dt_top * 0.5, -(dt_h + half_gap)],
            [dt_top * 0.5, -(dt_h + half_gap)],
            [dt_w * 0.5, -half_gap],
            [dt_w * 0.5, anchor_reach],
        ])]
        sock_m = [np.array([
            [-hw_0, half_gap + 0.25],
            [-hw_bot, -(dt_h + half_gap + z_tol)],
            [hw_bot, -(dt_h + half_gap + z_tol)],
            [hw_0, half_gap + 0.25],
        ])]
        entry_ext = max(0.65 * axis_len + 25.0, dt_len + 20.0)
        sock_len = 0.5 * dt_len + xy_tol + entry_ext
        t_raw = m3d.Manifold.extrude(m3d.CrossSection(trap_m), dt_len).translate([0.0, 0.0, -0.5 * dt_len])
        s_raw = m3d.Manifold.extrude(m3d.CrossSection(sock_m), sock_len).translate([0.0, 0.0, -0.5 * dt_len - xy_tol])
        Rx90 = np.array([[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]])
        Rz90 = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
        R_comb = (Rz90 @ Rx90) if along_u else Rx90
        # Open slide channel side matches +insertion_axis: Rx90 maps +Z_old -> -Y_new, Rz90@Rx90 maps +Z_old -> +X_new
        T_dt = np.eye(4, dtype=np.float64)
        T_dt[:3, :3] = R_comb
        T_dt[:3, 3] = [inscribed_pt.x, inscribed_pt.y, 0.0]
        male_solids.append(t_raw.transform(T_dt[:3, :]))
        female_cuts.append(s_raw.transform(T_dt[:3, :]))
        insertion_axis = (u if along_u else -v).copy()
        insertion_depth = float(dt_len + 0.25 * axis_len)
        anchors_w.append(sec_center_w.tolist())
        hw_notes = f"Self-locking sliding dovetail {dt_w:.1f}->{dt_top:.1f} mm, depth {dt_h:.1f} mm"
    elif resolved_type == "dovetail":
        resolved_type = "dowel_keyed"

    max_boss_p = p_depth - 0.3 - MIN_BLIND_WALL_MM
    if resolved_type == "screw_boss" and not is_annular and inscribed_r >= 5.5 and max_boss_p >= 3.5:
        pin_r = float(np.clip(min(inscribed_r * 0.35, 3.2), 1.8, 3.2))
        pin_l = float(np.clip(min(p_depth * 0.55, 7.0), 3.0, 7.0))
        anchors_2d = _place_dowel_anchors(sec_poly, pin_r + 3.0)
        # Screw boss center(s): pick inscribed center if 2 alignment pins exist, or add 1 M3 screw + 1 D-pin
        m3_pt = (float(inscribed_pt.x), float(inscribed_pt.y))
        if len(anchors_2d) == 2:
            # Use two ends for M3 screw + heat-set boss, and add 2 small pins inboard
            m3_pts = anchors_2d
            pin_pts = [(m3_pt[0], m3_pt[1])]
        else:
            m3_pts = [m3_pt]
            pin_pts = []

        # M3 fastener: child cover has thru hole Ø3.4mm + counterbore Ø6.2mm from top; parent has Ø4.6x7.0mm heat-set insert pocket
        boss_depth = float(min(7.5, max(3.5, p_depth * 0.65), max_boss_p))
        for mx, my in m3_pts:
            insert_hole = m3d.Manifold.cylinder(boss_depth + 0.3, 2.3, 2.3, 32, False).translate([mx, my, -boss_depth])
            female_cuts.append(insert_hole)
            # Through clearance hole inside child (+n side) + top counterbore
            c_depth_here = _ray_clearance_along(
                child_mesh, (M_loc_to_w @ np.array([mx, my, 0.0, 1.0]))[:3], +n
            )
            thru_h = min(c_depth_here + 2.0, 18.0)
            thru_cyl = m3d.Manifold.cylinder(thru_h, 1.7, 1.7, 28, False).translate([mx, my, -0.1])
            if c_depth_here > 6.0 and c_depth_here < 22.0:
                cb_cyl = m3d.Manifold.cylinder(4.0, 3.1, 3.1, 28, False).translate([mx, my, max(c_depth_here - 3.2, 2.8)])
                thru_cyl = thru_cyl + cb_cyl
            # Subtract fastener bore from child
            child_man = child_man - thru_cyl.transform(M_loc_to_w[:3, :])
            anchors_w.append((M_loc_to_w @ np.array([mx, my, 0.0, 1.0]))[:3].tolist())

        # Alignment pins (anti-shear) alongside M3 screw(s) with blind-floor guard
        kept_pins = 0
        for px, py in pin_pts:
            pw_pin = (M_loc_to_w @ np.array([px, py, 0.0, 1.0]))[:3]
            loc_p = _ray_clearance_along(parent_mesh, pw_pin - half_gap * n, -n)
            loc_c = _ray_clearance_along(child_mesh, pw_pin + half_gap * n, +n)
            max_pin_p = loc_p - z_tol - MIN_BLIND_WALL_MM
            max_pin_c = loc_c - MIN_BLIND_WALL_MM
            if max_pin_p < 1.8 or max_pin_c < 0.9:
                continue
            eff_pin_l = float(min(pin_l, max_pin_p))
            max_anc_cap = 2.4 if curved_global_meta is not None else 1.6
            min_anc_floor = 1.2 if curved_global_meta is not None else 0.9
            eff_anc = half_gap + float(min(max(loc_c * 0.65, min_anc_floor), max_anc_cap, max_pin_c))
            pin_m = _make_d_keyed_pin_manifold(pin_r, eff_pin_l + half_gap, chamfer=0.6, anchor_extra=eff_anc)
            R_flip = np.array([[1, 0, 0], [0, -1, 0], [0, 0, -1]], dtype=np.float64)
            T_p = np.eye(4); T_p[:3, :3] = R_flip; T_p[:3, 3] = [px, py, 0.0]
            male_solids.append(pin_m.transform(T_p[:3, :]))
            sr = pin_r + xy_tol
            sock_anc = (
                max(eff_anc + z_tol + 0.8, half_gap + float(curved_global_meta["w_lim"]) + 1.0)
                if curved_global_meta is not None
                else (half_gap + 0.2)
            )
            sock_m = _make_d_keyed_pin_manifold(sr, eff_pin_l + half_gap + z_tol, chamfer=0.1, anchor_extra=sock_anc)
            if curved_global_meta is not None:
                female_cuts.append(sock_m.transform(T_p[:3, :]))
            else:
                mouth = m3d.Manifold.cylinder(0.6, sr, sr + 0.5, 32, False).translate([0.0, 0.0, -0.45 - half_gap])
                female_cuts.append((sock_m.transform(T_p[:3, :])) + mouth.translate([px, py, 0.0]))
            kept_pins += 1

        insertion_depth = max(pin_l if kept_pins else 0.0, boss_depth)
        hw_notes = f"{len(m3_pts)}x M3x12 SHCS + heat-set brass insert (OD 4.6x{boss_depth:.1f} mm) + {kept_pins} D-pin"
    elif resolved_type == "screw_boss":
        resolved_type = "dowel_keyed"

    if not male_solids and resolved_type != "screw_boss":
        # Default / fallback: robust chamfered dowel_keyed pins across up to 4 contact islands (never pierces thin cosmetic exterior floors)
        resolved_type = "dowel_keyed"
        target_islands = [
            pg for pg in inter_polys if pg.area >= max(10.0, 0.16 * inter_polys[0].area)
        ][:4] or [sec_poly]
        R_flip = np.array([[1, 0, 0], [0, -1, 0], [0, 0, -1]], dtype=np.float64)
        pin_r_ref = float(np.clip(inscribed_r * 0.42, 1.6, 7.0))
        for isl_idx, isl_poly in enumerate(target_islands):
            isl_pt = polylabel(isl_poly, tolerance=0.15)
            isl_r = float(isl_poly.boundary.distance(isl_pt))
            pin_r = float(np.clip(isl_r * 0.42, 1.6, 7.0))
            if isl_idx == 0:
                pin_r_ref = pin_r
            pts_2d = _place_dowel_anchors(isl_poly, pin_r) if len(target_islands) == 1 else [(float(isl_pt.x), float(isl_pt.y))]
            for px, py in pts_2d:
                pw, z_here = _curved_seam_point_world(float(px), float(py))
                local_p_depth = _ray_clearance_along(parent_mesh, pw - max(half_gap, 0.15) * n, -n)
                local_c_depth = _ray_clearance_along(child_mesh, pw + max(half_gap, 0.15) * n, +n)
                max_pl_p = local_p_depth - z_tol - MIN_BLIND_WALL_MM
                max_anc_c = local_c_depth - MIN_BLIND_WALL_MM
                if max_pl_p < 1.8 or max_anc_c < 0.9:
                    continue

                pin_l = float(np.clip(min(12.0, local_p_depth * 0.65, pin_r * 3.0), 1.8, 12.0))
                pl_in_parent = float(min(pin_l, max(1.8, local_p_depth * 0.68), max_pl_p))
                pl_reach_parent = pl_in_parent + half_gap
                max_anc_cap = 2.4 if curved_global_meta is not None else 1.6
                min_anc_floor = 1.2 if curved_global_meta is not None else 0.9
                anchor_here = half_gap + float(min(max(local_c_depth * 0.65, min_anc_floor), max_anc_cap, max_anc_c))

                T_p = np.eye(4); T_p[:3, :3] = R_flip; T_p[:3, 3] = [px, py, z_here]
                pin_m = _make_d_keyed_pin_manifold(pin_r, pl_reach_parent, chamfer=0.75, anchor_extra=anchor_here)
                male_solids.append(pin_m.transform(T_p[:3, :]))

                sr = pin_r + xy_tol
                sock_anc = (
                    max(anchor_here + z_tol + 0.8, half_gap + float(curved_global_meta["w_lim"]) + 1.0)
                    if curved_global_meta is not None
                    else (half_gap + 0.3)
                )
                sock_m = _make_d_keyed_pin_manifold(sr, pl_reach_parent + z_tol, chamfer=0.1, anchor_extra=sock_anc)
                if curved_global_meta is not None:
                    female_cuts.append(sock_m.transform(T_p[:3, :]))
                else:
                    mouth = m3d.Manifold.cylinder(0.7, sr, sr + 0.55, 36, False).translate([0.0, 0.0, -0.55 - half_gap])
                    female_cuts.append(sock_m.transform(T_p[:3, :]) + mouth.translate([px, py, z_here]))
                anchors_w.append(pw.tolist())
                insertion_depth = max(insertion_depth, pl_reach_parent)

        if male_solids:
            hw_notes = (
                f"{len(male_solids)}x D-keyed pin r={pin_r_ref:.1f} mm ({len(target_islands)} island(s)), "
                f"L={insertion_depth:.1f} mm (gap={effective_gap:.2f} mm), tol={xy_tol:.2f}/{z_tol:.2f} mm"
            )
        else:
            resolved_type = "flush_seam"
            insertion_depth = 0.0
            anchors_w = [sec_center_w.tolist()]
            hw_notes = f"Thin-wall blind-floor guard flush mate (parent depth {p_depth:.2f} mm, child depth {c_depth:.2f} mm)"

    # Apply booleans cleanly in world coordinates & check component integrity
    parent_out = parent_man
    for fc_m in female_cuts:
        parent_out = parent_out - fc_m.transform(M_loc_to_w[:3, :])

    child_out = child_man
    for ms_m in male_solids:
        cand_c = child_out + ms_m.transform(M_loc_to_w[:3, :])
        if len(cand_c.decompose()) == len(child_out.decompose()):
            child_out = cand_c

    # Guard against boolean splitting parent or leftover tiny pin fragment
    if len(parent_out.decompose()) > 1:
        p_subs = sorted(parent_out.decompose(), key=lambda c: -c.volume())
        parent_out = p_subs[0]
    if len(child_out.decompose()) > 1:
        c_subs = sorted(child_out.decompose(), key=lambda c: -c.volume())
        child_out = c_subs[0]

    # Measure sweep insertion check immediately
    sweep_steps = np.linspace(0.0, max(insertion_depth * 1.4, 2.0), 8)
    max_ov = 0.0
    for dist in sweep_steps:
        shift_w = dist * insertion_axis
        moved = child_out.translate(shift_w.tolist())
        ov_vol = float((moved ^ parent_out).volume())
        max_ov = max(max_ov, ov_vol)

    rec = JointRecord(
        joint_id=joint_id,
        parent_part_id=parent_part_id,
        child_part_id=child_part_id,
        joint_type=resolved_type,
        plane_normal=n.copy(),
        plane_offset=float(plane_offset),
        insertion_axis=insertion_axis,
        insertion_depth_mm=float(insertion_depth),
        xy_clearance_mm=xy_tol,
        z_clearance_mm=z_tol,
        anchor_centers_world=anchors_w or [sec_center_w.tolist()],
        section_center_world=sec_center_w.tolist(),
        hardware_notes=hw_notes,
        sweep_max_overlap_mm3=max_ov,
        sweep_pass=bool(max_ov < 0.05),
    )
    return parent_out, child_out, rec


def detect_localized_branch_splits(
    mesh: trimesh.Trimesh,
    max_branches: int = 6,
    joint_type: str = "auto",
    curved_valley: bool = False,
) -> List[SplitPlane]:
    """Scan 3D cardinal & diagonal axes for localized protruding branch necks separable via Collar-Disconnect."""
    man = to_manifold(mesh)
    if man is None or len(mesh.faces) < 24:
        return []
    tot_vol = max(float(man.volume()), 1e-6)
    ext = np.asarray(mesh.extents, dtype=np.float64)
    if float(np.max(ext)) < 40.0:
        return []

    s45 = float(np.sqrt(0.5))
    cand_dirs: List[np.ndarray] = [
        np.array([1.0, 0.0, 0.0]),
        np.array([-1.0, 0.0, 0.0]),
        np.array([0.0, 1.0, 0.0]),
        np.array([0.0, -1.0, 0.0]),
        np.array([s45, s45, 0.0]),
        np.array([-s45, s45, 0.0]),
        np.array([s45, -s45, 0.0]),
        np.array([-s45, -s45, 0.0]),
        np.array([0.0, 0.0, 1.0]),
        np.array([0.0, 0.0, -1.0]),
    ]
    verts = np.asarray(mesh.vertices, dtype=np.float64)
    chosen_centers: List[np.ndarray] = []
    chosen_splits: List[SplitPlane] = []
    best_candidates: List[Tuple[float, SplitPlane, np.ndarray]] = []

    for d_vec in cand_dirs:
        u, v, n = _orthonormal_frame(d_vec)
        proj = verts @ n
        p_min, p_max = float(np.min(proj)), float(np.max(proj))
        span = p_max - p_min
        if span < 45.0:
            continue
        ts = np.linspace(p_min + 0.16 * span, p_max - 0.16 * span, 15)
        slice_records: List[Tuple[float, List[Polygon]]] = []
        peak_area = 0.0
        for off in ts:
            pls = _slice_polys_2d(mesh, float(off) * n, u, v, n)
            tot_a = sum(pg.area for pg in pls)
            peak_area = max(peak_area, tot_a)
            slice_records.append((float(off), pls))
        if peak_area <= 1e-6:
            continue

        for off, pls in slice_records:
            if not pls:
                continue
            for pg in pls:
                if pg.area < 20.0:
                    continue
                if len(pls) == 1 and pg.area > 0.48 * peak_area:
                    continue
                in_pt = polylabel(pg, tolerance=0.2)
                in_r = float(pg.boundary.distance(in_pt))
                if in_r < 3.2:
                    continue
                bounds_pg = pg.bounds
                r_loc = float(max(0.55 * math.hypot(bounds_pg[2] - bounds_pg[0], bounds_pg[3] - bounds_pg[1]), in_r + 3.0))
                cw = off * n + float(in_pt.x) * u + float(in_pt.y) * v
                v_coeffs: Optional[List[float]] = None
                v_amp = 0.0
                is_curved = False
                if curved_valley:
                    v_coeffs, v_amp = _fit_curved_valley_harmonics(
                        mesh,
                        off * n,
                        u,
                        v,
                        n,
                        (float(in_pt.x), float(in_pt.y)),
                        r_loc,
                    )
                    if v_coeffs is not None and v_amp >= 0.30:
                        is_curved = True
                sp = SplitPlane(
                    normal=n.copy(),
                    offset=off,
                    reason="curved_concave_valley_neck" if is_curved else "localized_branch_neck",
                    joint_type=joint_type,
                    local_center_world=cw,
                    local_radius_mm=r_loc,
                    curved_valley=is_curved,
                    valley_harmonics=v_coeffs if is_curved else None,
                    valley_amplitude_mm=v_amp if is_curved else 0.0,
                )
                br_list, tr_list = split_solid_localized(man, sp)
                if (len(br_list) != 1 or not tr_list) and is_curved:
                    sp = SplitPlane(
                        normal=n.copy(),
                        offset=off,
                        reason="localized_branch_neck",
                        joint_type=joint_type,
                        local_center_world=cw,
                        local_radius_mm=r_loc,
                    )
                    br_list, tr_list = split_solid_localized(man, sp)
                if len(br_list) != 1 or not tr_list:
                    continue
                br_vol = float(br_list[0].volume())
                br_m = from_manifold(br_list[0])
                br_proj = np.asarray(br_m.vertices, dtype=np.float64) @ n
                br_len = float(np.max(br_proj) - off)
                if br_len < 20.0:
                    continue
                tr_m = from_manifold(tr_list[0])
                ext_red = float(np.sum(np.maximum(mesh.extents - tr_m.extents, 0.0)))
                min_vol_frac = 0.006 if (br_len >= 28.0 and ext_red >= 20.0) else 0.025
                if not (min_vol_frac * tot_vol <= br_vol <= 0.36 * tot_vol):
                    continue
                score = ext_red * 2.0 + br_len * 0.5 + in_r
                best_candidates.append((score, sp, cw))

    best_candidates.sort(key=lambda t: -t[0])
    for _, sp, cw in best_candidates:
        if len(chosen_splits) >= max_branches:
            break
        if any(float(np.linalg.norm(cw - prev)) < 18.0 for prev in chosen_centers):
            continue
        chosen_centers.append(cw)
        chosen_splits.append(sp)
    return chosen_splits


def _detect_horizontal_feature_groove_z(mesh: trimesh.Trimesh) -> Optional[float]:
    """Detect an existing sharp circumferential horizontal design/parting groove (e.g. tumbler equator seam)."""
    if len(mesh.faces) < 24:
        return None
    bmin, bmax = mesh.bounds
    ext = bmax - bmin
    h = float(ext[2])
    if h < 35.0:
        return None

    m_eval = mesh
    if len(mesh.faces) > 80000:
        try:
            vs, fs = fast_simplification.simplify(
                np.asarray(mesh.vertices, dtype=np.float64),
                np.asarray(mesh.faces, dtype=np.int64),
                target_count=60000,
                agg=4,
            )
            m_eval = trimesh.Trimesh(vertices=vs, faces=fs, process=False)
            m_eval.merge_vertices()
            m_eval.fix_normals()
        except Exception:
            m_eval = mesh

    zs = np.linspace(float(bmin[2]) + 0.22 * h, float(bmax[2]) - 0.22 * h, 72)
    ux = np.array([1.0, 0.0, 0.0])
    uy = np.array([0.0, 1.0, 0.0])
    uz = np.array([0.0, 0.0, 1.0])
    r_eff = np.zeros(len(zs), dtype=np.float64)
    n_loops = np.zeros(len(zs), dtype=np.int32)
    for k, z in enumerate(zs):
        pls = _slice_polys_2d(m_eval, np.array([0.0, 0.0, float(z)]), ux, uy, uz)
        n_loops[k] = len(pls)
        area_k = sum(p.area for p in pls)
        r_eff[k] = float(np.sqrt(max(area_k, 0.0) / np.pi))

    # Measure sharp horizontal edge density per azimuthal sector at each Z bin
    verts = np.asarray(m_eval.vertices, dtype=np.float64)
    edges = np.asarray(m_eval.face_adjacency_edges, dtype=np.int64)
    angles = np.asarray(m_eval.face_adjacency_angles, dtype=np.float64)
    cx = 0.5 * float(bmin[0] + bmax[0])
    cy = 0.5 * float(bmin[1] + bmax[1])
    h_edge_mids = np.empty((0, 3), dtype=np.float64)
    if len(edges) > 0 and len(angles) == len(edges):
        p0 = verts[edges[:, 0]]
        p1 = verts[edges[:, 1]]
        dv = p1 - p0
        el = np.maximum(np.linalg.norm(dv, axis=1), 1e-12)
        is_horiz = (np.abs(dv[:, 2]) / el <= 0.28) & (angles >= np.radians(12.0))
        if np.any(is_horiz):
            h_edge_mids = 0.5 * (p0[is_horiz] + p1[is_horiz])

    dz = float(zs[1] - zs[0])
    band = max(2.2, 1.6 * dz)
    band_counts = np.zeros(len(zs), dtype=np.float64)
    band_covs = np.zeros(len(zs), dtype=np.int32)
    band_q25 = np.zeros(len(zs), dtype=np.float64)
    if len(h_edge_mids) > 0:
        for k in range(len(zs)):
            near = h_edge_mids[np.abs(h_edge_mids[:, 2] - float(zs[k])) <= band]
            band_counts[k] = float(len(near))
            if len(near) >= 12:
                az = np.arctan2(near[:, 1] - cy, near[:, 0] - cx)
                bins = np.floor(((az + np.pi) / (2.0 * np.pi)) * 12.0).astype(int) % 12
                cnts = np.bincount(bins, minlength=12)
                band_covs[k] = int(np.sum(cnts > 0))
                band_q25[k] = float(np.percentile(cnts, 25))
    bg_med = float(np.median(band_counts[5:-5])) if len(band_counts) > 12 else 0.0

    xy_aspect = max(float(ext[0]), float(ext[1])) / max(min(float(ext[0]), float(ext[1])), 1e-6)
    req_cov = 9 if xy_aspect >= 1.6 else 11
    req_q25 = 2.0 if xy_aspect >= 1.6 else 6.0

    best_score = 0.0
    best_z: Optional[float] = None
    for k in range(5, len(zs) - 5):
        if int(n_loops[k]) != 1 or int(n_loops[k - 1]) != 1 or int(n_loops[k + 1]) != 1:
            continue
        r_lo = float(np.max(r_eff[k - 5 : k - 1]))
        r_hi = float(np.max(r_eff[k + 2 : k + 6]))
        notch = min(r_lo - float(r_eff[k]), r_hi - float(r_eff[k]))
        lin_notch = 0.5 * (float(r_eff[k - 2]) + float(r_eff[k + 2])) - float(r_eff[k])
        bg_sym = abs(r_lo - r_hi) / max(0.5 * (r_lo + r_hi), 1.0)
        sec_cov = int(band_covs[k])
        edge_cnt = float(band_counts[k])

        if notch >= max(0.65, 0.0045 * h) and bg_sym <= 0.14:
            score = notch * (1.0 + 0.12 * sec_cov)
        elif (
            sec_cov >= req_cov
            and band_q25[k] >= req_q25
            and edge_cnt >= max(240.0, 5.0 * max(bg_med, 10.0))
            and max(notch, lin_notch) >= -0.02
            and bg_sym <= 0.18
        ):
            # Sharp circumferential horizontal parting seam line even when upper zone splits into wells
            score = edge_cnt * 0.01 * (1.0 + max(lin_notch, 0.0))
        else:
            continue

        if score > best_score:
            best_score = score
            best_z = float(zs[k])

    return best_z


def plan_part_splits(
    mesh: trimesh.Trimesh,
    prim_model: Optional[PrimitiveModel],
    printer: PrinterProfile,
    strategy: str = "auto",
    joint_type: str = "auto",
    max_parts: int = 8,
    enforce_build_volume: bool = True,
    manual_splits: Optional[List[SplitPlane]] = None,
    seam_mode: str = "auto",
    will_enforce_build_volume: bool = False,
) -> List[SplitPlane]:
    """Plan functional + branch-aware + printer build-volume splits cleanly."""
    if manual_splits:
        return manual_splits

    use_global_curved = _should_use_global_curved_seam(mesh, prim_model, seam_mode)
    use_curved_v = (seam_mode.strip().lower() == "curved_valley") or use_global_curved

    splits: List[SplitPlane] = []
    if len(mesh.faces) == 0:
        return splits

    if strategy == "auto":
        _, _, o_fit = optimize_print_orientation(mesh, printer)
        if o_fit.get("fits_bed", False):
            return splits

    bmin, bmax = mesh.bounds
    ext = bmax - bmin
    h = float(ext[2])

    # 0. Bilateral clamshell split for closed-loop (genus >= 1) symmetric tools (e.g. D-handle cordless drill)
    # Splitting along X=0 opens closed loops into deadlock-free left/right half-shells.
    if strategy in ("auto", "functional") and abs(float(bmin[0] + bmax[0])) <= 0.12 * max(ext) and float(ext[0]) <= 0.65 * float(ext[1]) and h >= 1.10 * float(ext[0]):
        try:
            from .cad_exporter import _estimate_mesh_genus_and_sharp_ratio

            genus_est, _ = _estimate_mesh_genus_and_sharp_ratio(mesh, sharp_deg=32.0)
            if genus_est >= 1:
                man_cl = to_manifold(mesh)
                if man_cl is not None:
                    pos_c, neg_c = split_solid_cleanly(man_cl, np.array([1.0, 0.0, 0.0]), 0.0)
                    if len(pos_c) == 1 and len(neg_c) == 1:
                        vp, vn = float(pos_c[0].volume()), float(neg_c[0].volume())
                        if vn > 1e-6 and 0.25 <= (vp / vn) <= 4.0:
                            splits.append(
                                SplitPlane(
                                    normal=np.array([1.0, 0.0, 0.0]),
                                    offset=0.0,
                                    reason="bilateral_clamshell_symmetry_split",
                                    joint_type=joint_type,
                                    curved_valley=False,
                                    global_curved=False,
                                )
                            )
                            return splits
        except Exception:
            pass

    # 0b. Inverted U-arch / wearable headband crown-first X=0 split (two lower hanging pillars joining in upper arch)
    if (
        strategy in ("auto", "functional")
        and abs(float(bmin[0] + bmax[0])) <= 0.15 * max(ext)
        and float(ext[0]) >= 1.4 * max(float(ext[1]), 1e-6)
        and h >= 1.4 * max(float(ext[1]), 1e-6)
    ):
        try:
            ux_a = np.array([1.0, 0.0, 0.0])
            uy_a = np.array([0.0, 1.0, 0.0])
            uz_a = np.array([0.0, 0.0, 1.0])
            low_2loop = 0
            for frac_l in (0.14, 0.25, 0.36, 0.48):
                pls_l = _slice_polys_2d(mesh, np.array([0.0, 0.0, float(bmin[2]) + frac_l * h]), ux_a, uy_a, uz_a)
                if len(pls_l) >= 2 and any(g.centroid.x < -0.1 * ext[0] for g in pls_l) and any(g.centroid.x > 0.1 * ext[0] for g in pls_l):
                    low_2loop += 1
            up_bridge = 0
            for frac_u in (0.75, 0.85, 0.93, 0.95):
                pls_u = _slice_polys_2d(mesh, np.array([0.0, 0.0, float(bmin[2]) + frac_u * h]), ux_a, uy_a, uz_a)
                if len(pls_u) == 1 and (pls_u[0].bounds[2] - pls_u[0].bounds[0]) >= 0.38 * ext[0]:
                    up_bridge += 1
            if low_2loop >= 2 and up_bridge >= 1:
                man_ua = to_manifold(mesh)
                if man_ua is not None:
                    pos_u, neg_u = split_solid_cleanly(man_ua, np.array([1.0, 0.0, 0.0]), 0.0)
                    if len(pos_u) == 1 and len(neg_u) == 1:
                        vp_u, vn_u = float(pos_u[0].volume()), float(neg_u[0].volume())
                        if vn_u > 1e-6 and 0.35 <= (vp_u / vn_u) <= 2.85:
                            splits.append(
                                SplitPlane(
                                    normal=np.array([1.0, 0.0, 0.0]),
                                    offset=0.0,
                                    reason="u_arch_crown_symmetry_split",
                                    joint_type=joint_type,
                                    curved_valley=False,
                                    global_curved=False,
                                )
                            )
                            return splits
        except Exception:
            pass

    # 1. Functional Z profile scan: detect topological leg/seat loop jumps and major cover steps
    if strategy in ("auto", "functional"):
        zs = np.linspace(float(bmin[2]) + 0.04 * h, float(bmax[2]) - 0.04 * h, 44)
        areas: List[float] = []
        loops: List[int] = []
        for z in zs:
            polys = _slice_polys_2d(
                mesh,
                np.array([0.0, 0.0, float(z)]),
                np.array([1.0, 0.0, 0.0]),
                np.array([0.0, 1.0, 0.0]),
                np.array([0.0, 0.0, 1.0]),
            )
            areas.append(sum(p.area for p in polys))
            loops.append(len(polys))

        best_z: Optional[float] = None
        best_reason = ""
        # Check leg-to-seat / multiple-limbs convergence (requires >=2 ground-contacting legs at loops[0])
        if loops and loops[0] >= 2:
            for k in range(1, len(zs)):
                if loops[k - 1] >= 2 and loops[k] == 1 and areas[k] > 1.8 * max(areas[k - 1], 1.0):
                    # Step ~3 mm below junction so limbs cut squarely near shoulder & seat stays thin/flat
                    best_z = float(zs[k - 1]) - min(3.0, 0.008 * h)
                    best_reason = f"topological_limb_junction ({loops[k-1]}->{loops[k]} loops)"
                    break

        # If no loop merge found, look for neck / pedestal-base / top-cap area step (ignoring <5% tiny lugs/knobs and top rim openings)
        max_sec_area = max(areas) if areas else 1.0
        if best_z is None:
            for k in range(max(1, int(0.06 * len(zs))), int(0.86 * len(zs))):
                a_prev, a_cur = max(areas[k - 1], 1.0), max(areas[k], 1.0)
                ratio = a_cur / a_prev
                if 0.05 <= ratio < 0.52:
                    if float(zs[k]) - float(bmin[2]) <= max(26.0, 0.20 * h):
                        # Low pedestal base transitions into rising stem: cut slightly above base deck so stem seats cleanly
                        z_cand = float(zs[k]) + min(2.0, 0.015 * h)
                    elif areas[k] < 0.20 * max_sec_area and float(zs[k]) > float(bmin[2]) + 0.68 * h:
                        # Small top knob/finial neck: cut just beneath neck instead of deep into sloped deck
                        z_cand = float(zs[k]) - 0.8
                    else:
                        # High shoulder transitions into top cap: step slightly below shoulder so lower body houses joint
                        z_cand = max(float(bmin[2]) + 14.0, float(zs[k]) - min(9.0, 0.06 * h))
                    if float(bmin[2]) + 9.0 < z_cand < min(float(bmax[2]) - 10.0, float(bmin[2]) + 0.88 * h):
                        best_z = z_cand
                        best_reason = f"cover_shoulder_transition (area ratio {ratio:.2f})"
                        break
                elif 1.9 < ratio <= 20.0:
                    z_cand = min(float(bmax[2]) - 14.0, float(zs[k]) + min(9.0, 0.06 * h))
                    if z_cand > float(bmin[2]) + 12.0:
                        best_z = z_cand
                        best_reason = f"base_flare_transition (area ratio {ratio:.2f})"
                        break

        # Detect built-in horizontal circumferential parting groove (e.g. tumbler equator)
        if best_z is None:
            groove_z = _detect_horizontal_feature_groove_z(mesh)
            if groove_z is not None:
                best_z = groove_z
                best_reason = "existing_horizontal_parting_groove"

        # Avoid horizontal Z-pancaking on low-profile domes/decks whose Z already fits bed while XY overflows bed
        bv_active = bool(enforce_build_volume or will_enforce_build_volume)
        bed_xy_max = max(printer.bed_x_mm, printer.bed_y_mm) - 8.0
        bed_z_max = printer.usable_z_mm - 4.0
        xy_overflows_z_fits = bool(bv_active and h <= bed_z_max and max(float(ext[0]), float(ext[1])) > bed_xy_max)
        if best_z is not None and xy_overflows_z_fits:
            v_arr_z = np.asarray(mesh.vertices, dtype=np.float64)
            v_lo = v_arr_z[v_arr_z[:, 2] <= float(best_z)]
            v_hi = v_arr_z[v_arr_z[:, 2] >= float(best_z)]
            if len(v_lo) > 8 and len(v_hi) > 8:
                lo_max_xy = max(float(np.ptp(v_lo[:, 0])), float(np.ptp(v_lo[:, 1])))
                hi_max_xy = max(float(np.ptp(v_hi[:, 0])), float(np.ptp(v_hi[:, 1])))
                if lo_max_xy > bed_xy_max and hi_max_xy > bed_xy_max:
                    best_z = None

        if best_z is not None:
            loc_c_z: Optional[np.ndarray] = None
            loc_r_z: Optional[float] = None
            if "topological_limb_junction" not in best_reason:
                ux = np.array([1.0, 0.0, 0.0])
                uy = np.array([0.0, 1.0, 0.0])
                uz = np.array([0.0, 0.0, 1.0])
                polys_z = _slice_polys_2d(mesh, np.array([0.0, 0.0, float(best_z)]), ux, uy, uz)
                if len(polys_z) >= 2:
                    man_z_chk = to_manifold(mesh)
                    if man_z_chk is not None:
                        low_h = man_z_chk.trim_by_plane([0.0, 0.0, -1.0], -float(best_z))
                        low_comps = [c for c in low_h.decompose() if c.volume() > 1e-1]
                        grounded_c = [c for c in low_comps if float(c.bounding_box()[2]) <= float(bmin[2]) + 2.5]
                        floating_c = [c for c in low_comps if float(c.bounding_box()[2]) > float(bmin[2]) + 2.5]
                        if grounded_c and floating_c:
                            g_mesh = from_manifold(grounded_c[0] if len(grounded_c) == 1 else m3d.Manifold.compose(grounded_c))
                            f_mesh = from_manifold(floating_c[0] if len(floating_c) == 1 else m3d.Manifold.compose(floating_c))
                            g_polys = _slice_polys_2d(g_mesh, np.array([0.0, 0.0, float(best_z) - 0.5]), ux, uy, uz)
                            f_polys = _slice_polys_2d(f_mesh, np.array([0.0, 0.0, float(best_z) - 0.5]), ux, uy, uz)
                            if g_polys and f_polys:
                                u_tr = unary_union(g_polys)
                                u_ex = unary_union(f_polys)
                                gap_te = float(u_tr.distance(u_ex))
                                if gap_te > 3.5:
                                    minx, miny, maxx, maxy = u_tr.bounds
                                    cx_t = 0.5 * (minx + maxx)
                                    cy_t = 0.5 * (miny + maxy)
                                    r_t = 0.5 * float(np.hypot(maxx - minx, maxy - miny))
                                    cand_r = r_t + min(4.5, 0.40 * gap_te)
                                    center_poly = Polygon([(cx_t, cy_t), (cx_t + 1e-4, cy_t), (cx_t, cy_t + 1e-4)])
                                    if float(u_ex.distance(center_poly)) > cand_r + 1.0:
                                        loc_c_z = np.array([cx_t, cy_t, float(best_z)], dtype=np.float64)
                                        loc_r_z = float(cand_r)
            g_is_curved = False
            g_coeffs: Optional[List[float]] = None
            g_cuv: Tuple[float, float] = (0.0, 0.0)
            g_rscale = 0.0
            g_wlim = 0.0
            g_amp = 0.0
            polys_bz = _slice_polys_2d(
                mesh,
                np.array([0.0, 0.0, float(best_z)]),
                np.array([1.0, 0.0, 0.0]),
                np.array([0.0, 1.0, 0.0]),
                np.array([0.0, 0.0, 1.0]),
            )
            bz_is_annular = any(len(p.interiors) > 0 for p in polys_bz)
            if loc_c_z is None and use_global_curved and (not bz_is_annular) and ("existing_horizontal_parting_groove" not in best_reason):
                fit_g = _fit_global_curved_seam_harmonics(
                    mesh,
                    np.array([0.0, 0.0, float(best_z)], dtype=np.float64),
                    np.array([1.0, 0.0, 0.0]),
                    np.array([0.0, 1.0, 0.0]),
                    np.array([0.0, 0.0, 1.0]),
                )
                if fit_g is not None:
                    g_coeffs, g_cuv, g_rscale, g_wlim, g_amp = fit_g
                    g_is_curved = True
            splits.append(
                SplitPlane(
                    normal=np.array([0.0, 0.0, 1.0]),
                    offset=float(best_z),
                    reason=best_reason,
                    joint_type=joint_type,
                    local_center_world=loc_c_z,
                    local_radius_mm=loc_r_z,
                    curved_valley=g_is_curved,
                    valley_harmonics=g_coeffs,
                    valley_amplitude_mm=g_amp,
                    global_curved=g_is_curved,
                    valley_center_uv=g_cuv,
                    valley_r_scale=g_rscale,
                    valley_w_lim=g_wlim,
                )
            )
        else:
            mid_polys = _slice_polys_2d(
                mesh,
                np.array([0.0, 0.0, 0.5 * float(bmin[2] + bmax[2])]),
                np.array([1.0, 0.0, 0.0]),
                np.array([0.0, 1.0, 0.0]),
                np.array([0.0, 0.0, 1.0]),
            )
            mid_is_annular = any(
                len(p.interiors) > 0 and sum(Polygon(ir).area for ir in p.interiors) >= 0.06 * max(p.area, 1e-6)
                for p in mid_polys
            )
            branch_sp = [] if (xy_overflows_z_fits or mid_is_annular) else detect_localized_branch_splits(
                mesh,
                max_branches=1,
                joint_type=joint_type,
                curved_valley=use_curved_v,
            )
            if branch_sp:
                splits.extend(branch_sp)
            elif strategy == "functional" and not xy_overflows_z_fits:
                # Prefer clean horizontal Lower Base + Upper Cover split for bed-fitting compact enclosures
                fits_single_bed = bool(max(float(ext[0]), float(ext[1])) <= bed_xy_max and h <= bed_z_max)
                ax_i = 2 if (fits_single_bed and h >= 0.42 * max(float(ext[0]), float(ext[1]))) else int(np.argmax(ext))
                norm = np.zeros(3); norm[ax_i] = 1.0
                off = 0.5 * float(bmin[ax_i] + bmax[ax_i])
                mc_u, mc_v, mc_n = _orthonormal_frame(norm)
                pls_mc = _slice_polys_2d(mesh, float(off) * mc_n, mc_u, mc_v, mc_n)
                mc_is_annular = any(len(p.interiors) > 0 for p in pls_mc)
                fit_mc = (
                    _fit_global_curved_seam_harmonics(mesh, float(off) * mc_n, mc_u, mc_v, mc_n)
                    if (use_global_curved and not mc_is_annular)
                    else None
                )
                if fit_mc is not None:
                    mc_c, mc_cuv, mc_rs, mc_wl, mc_amp = fit_mc
                    splits.append(
                        SplitPlane(
                            normal=norm,
                            offset=off,
                            reason="mid_clamshell_split",
                            joint_type=joint_type,
                            curved_valley=True,
                            valley_harmonics=mc_c,
                            valley_amplitude_mm=mc_amp,
                            global_curved=True,
                            valley_center_uv=mc_cuv,
                            valley_r_scale=mc_rs,
                            valley_w_lim=mc_wl,
                        )
                    )
                else:
                    splits.append(SplitPlane(normal=norm, offset=off, reason="mid_clamshell_split", joint_type=joint_type))

    # 2. Check printer build-volume overflow if requested and add recursive branch/axis cuts when needed
    if enforce_build_volume:
        cur_man = to_manifold(mesh)
        if cur_man is not None:
            cur_parts = [cur_man]
            for sp in splits:
                nxt: List[m3d.Manifold] = []
                for pm in cur_parts:
                    p_l, n_l = split_solid_localized(pm, sp)
                    nxt.extend(p_l + n_l if (p_l and n_l) else [pm])
                cur_parts = nxt

            bed_lim_xy = max(printer.bed_x_mm, printer.bed_y_mm) - 8.0
            bed_lim_z = printer.usable_z_mm - 4.0

            def part_overflow_axis(pm: m3d.Manifold) -> Optional[int]:
                m_p = from_manifold(pm)
                _, _, o_aud = optimize_print_orientation(m_p, printer)
                if o_aud.get("fits_bed", True):
                    return None
                ext_m = m_p.extents
                if ext_m[2] > bed_lim_z and ext_m[2] >= max(ext_m[0], ext_m[1]) * 0.85:
                    return 2
                return int(np.argmax(ext_m))

            while len(cur_parts) < max_parts:
                overflows = [(i, pm, part_overflow_axis(pm)) for i, pm in enumerate(cur_parts)]
                bad = [(i, pm, ax) for i, pm, ax in overflows if ax is not None]
                if not bad:
                    break
                # Split largest overflowing sub-part
                idx_b, target_pm, ax_i = max(bad, key=lambda t: t[1].volume())
                t_mesh = from_manifold(target_pm)
                tb0, tb1 = t_mesh.bounds
                span = float(tb1[ax_i] - tb0[ax_i])
                t_vol = max(float(target_pm.volume()), 1e-6)
                loc_sp = detect_localized_branch_splits(
                    t_mesh,
                    max_branches=2,
                    joint_type=joint_type,
                    curved_valley=use_curved_v,
                )
                used_loc = False
                for cand_sp in loc_sp:
                    p_l, n_l = split_solid_localized(target_pm, cand_sp)
                    if p_l and n_l:
                        vp = sum(float(x.volume()) for x in p_l)
                        vn = sum(float(x.volume()) for x in n_l)
                        new_span = max(
                            float(x.bounding_box()[3 + ax_i] - x.bounding_box()[ax_i]) for x in (p_l + n_l)
                        )
                        min_frac_pass2 = 0.006 if new_span <= 0.85 * span else 0.04
                        if min(vp, vn) >= min_frac_pass2 * t_vol and new_span <= 0.88 * span:
                            splits.append(cand_sp)
                            cur_parts.pop(idx_b)
                            cur_parts.extend(p_l + n_l)
                            used_loc = True
                            break
                if used_loc:
                    continue
                if span < 30.0:
                    break
                # Choose offset in [38%, 62%] maximizing cut section area so joint sits in thick zone
                norm = np.zeros(3); norm[ax_i] = 1.0
                u_t, v_t, n_t = _orthonormal_frame(norm)
                best_off = 0.5 * float(tb0[ax_i] + tb1[ax_i])
                best_area = -1.0
                for frac in (0.42, 0.48, 0.52, 0.58):
                    off_c = float(tb0[ax_i] + frac * span)
                    pls = _slice_polys_2d(t_mesh, off_c * n_t, u_t, v_t, n_t)
                    ar = sum(g.area for g in pls)
                    if ar > best_area:
                        best_area = ar
                        best_off = off_c
                bv_sp = SplitPlane(
                    normal=norm,
                    offset=best_off,
                    reason=f"build_volume_overflow_axis_{ax_i}",
                    joint_type=joint_type,
                )
                p_l: List[m3d.Manifold] = []
                n_l: List[m3d.Manifold] = []
                if use_global_curved:
                    fit_bv = _fit_global_curved_seam_harmonics(t_mesh, best_off * norm, u_t, v_t, norm)
                    if fit_bv is not None:
                        bv_c, bv_cuv, bv_rs, bv_wl, bv_amp = fit_bv
                        p_l, n_l = split_solid_curved_global(target_pm, norm, best_off, bv_c, bv_cuv, bv_rs, bv_wl)
                        if p_l and n_l:
                            bv_sp = SplitPlane(
                                normal=norm,
                                offset=best_off,
                                reason=f"build_volume_overflow_axis_{ax_i}",
                                joint_type=joint_type,
                                curved_valley=True,
                                valley_harmonics=bv_c,
                                valley_amplitude_mm=bv_amp,
                                global_curved=True,
                                valley_center_uv=bv_cuv,
                                valley_r_scale=bv_rs,
                                valley_w_lim=bv_wl,
                            )
                if not (p_l and n_l):
                    p_l, n_l = split_solid_cleanly(target_pm, norm, best_off)
                splits.append(bv_sp)
                if p_l and n_l:
                    cur_parts.pop(idx_b)
                    cur_parts.extend(p_l + n_l)
                else:
                    break

    return splits


def _build_shared_topology_solid(w_mesh: trimesh.Trimesh) -> Optional[Any]:
    """Fast Path A: Build closed shared-vertex/edge OCCT TopoDS_Solid and validate with BRepCheck_Analyzer."""
    verts = np.asarray(w_mesh.vertices, dtype=np.float64)
    faces = np.asarray(w_mesh.faces, dtype=np.int64)
    if len(faces) < 4 or len(verts) < 4:
        return None
    try:
        v_shapes = [BRepBuilderAPI_MakeVertex(gp_Pnt(float(p[0]), float(p[1]), float(p[2]))).Vertex() for p in verts]
        edge_map: Dict[Tuple[int, int], Any] = {}

        def _get_oriented_edge(ua: int, vb: int) -> Optional[Any]:
            key = (ua, vb) if ua < vb else (vb, ua)
            base_e = edge_map.get(key)
            if base_e is None:
                dv = verts[ua] - verts[vb]
                if float(dv[0] * dv[0] + dv[1] * dv[1] + dv[2] * dv[2]) < 1e-14:
                    return None
                eb = BRepBuilderAPI_MakeEdge(v_shapes[key[0]], v_shapes[key[1]])
                if not eb.IsDone():
                    return None
                base_e = eb.Edge()
                edge_map[key] = base_e
            return base_e if ua < vb else TopoDS.Edge_s(base_e.Reversed())

        tri_i0 = faces[:, 0]
        tri_i1 = faces[:, 1]
        tri_i2 = faces[:, 2]
        tri_nondeg = (tri_i0 != tri_i1) & (tri_i1 != tri_i2) & (tri_i2 != tri_i0)
        v0 = verts[tri_i0]
        v1 = verts[tri_i1]
        v2 = verts[tri_i2]
        cross_v = np.cross(v1 - v0, v2 - v0)
        area2 = np.linalg.norm(cross_v, axis=1)
        valid_mask = tri_nondeg & (area2 >= 1e-8)

        builder = BRep_Builder()
        shell = TopoDS_Shell()
        builder.MakeShell(shell)
        n_added = 0
        n_valid_tris = int(np.sum(valid_mask))
        for tri in faces[valid_mask]:
            i0, i1, i2 = int(tri[0]), int(tri[1]), int(tri[2])
            e0 = _get_oriented_edge(i0, i1)
            e1 = _get_oriented_edge(i1, i2)
            e2 = _get_oriented_edge(i2, i0)
            if e0 is None or e1 is None or e2 is None:
                continue
            wb = BRepBuilderAPI_MakeWire(e0, e1, e2)
            if not wb.IsDone():
                continue
            fb = BRepBuilderAPI_MakeFace(wb.Wire(), True)
            if fb.IsDone():
                builder.Add(shell, fb.Face())
                n_added += 1

        if n_added >= int(0.95 * max(n_valid_tris, 1)) and BRep_Tool.IsClosed_s(shell):
            shell.Closed(True)
            sm = BRepBuilderAPI_MakeSolid(shell)
            if not sm.IsDone():
                return None
            sol = sm.Solid()
            BRepLib.BuildCurves3d_s(sol)
            BRepLib.SameParameter_s(sol, 1e-5, True)
            if len(faces) <= 3200:
                try:
                    uni = ShapeUpgrade_UnifySameDomain(sol, True, True, False)
                    uni.Build()
                    u_sh = uni.Shape()
                    ue = TopExp_Explorer(u_sh, TopAbs_SOLID)
                    if ue.More():
                        u_sol = TopoDS.Solid_s(ue.Current())
                        if BRepCheck_Analyzer(u_sol).IsValid():
                            return u_sol
                except Exception:
                    pass
            if BRepCheck_Analyzer(sol).IsValid():
                return sol
            try:
                BRepLib.OrientClosedSolid_s(sol)
                if BRepCheck_Analyzer(sol).IsValid():
                    return sol
            except Exception:
                pass
            sf_sol = ShapeFix_Solid(sol)
            sf_sol.Perform()
            fixed_sol = sf_sol.Solid()
            if BRepCheck_Analyzer(fixed_sol).IsValid():
                return fixed_sol
    except Exception:
        pass
    return None


def _single_component_to_ocp_solid(mesh: trimesh.Trimesh, max_tris: int = 4600) -> Optional[Any]:
    """Convert a single connected triangle mesh component into a closed valid OCCT TopoDS_Solid."""
    work = mesh.copy()
    work.update_faces(work.nondegenerate_faces())
    work.remove_unreferenced_vertices()
    work.merge_vertices()
    if len(work.faces) < 4:
        return None
    low_budget = int(max_tris) < 1600
    hard_cap = max(1400, int(2.6 * max_tris)) if low_budget else max(12000, int(4.5 * max_tris))
    if len(work.faces) > max_tris:
        simplified_ok = False
        best_cand: Optional[trimesh.Trimesh] = None
        simp_cands = ((max_tris, 6),) if low_budget else ((max_tris, 5), (max_tris, 7), (int(max_tris * 1.4), 8), (int(max_tris * 2.0), 9))
        for tgt_n, agg_val in simp_cands:
            try:
                vs_c, fs_c = fast_simplification.simplify(
                    np.asarray(work.vertices, dtype=np.float64),
                    np.asarray(work.faces, dtype=np.int64),
                    target_count=int(tgt_n),
                    agg=agg_val,
                )
                cand = trimesh.Trimesh(vertices=vs_c, faces=fs_c, process=False)
                cand.update_faces(cand.nondegenerate_faces())
                cand.remove_unreferenced_vertices()
                cand.merge_vertices()
                trimesh.repair.fix_winding(cand)
                if 12 <= len(cand.faces) <= hard_cap and (best_cand is None or len(cand.faces) < len(best_cand.faces)):
                    best_cand = cand
                man = to_manifold(cand)
                if man is not None and man.volume() > 0:
                    comps = sorted(man.decompose(), key=lambda c: -c.volume())
                    cand_m = from_manifold(comps[0])
                    cand_m.merge_vertices()
                    if len(cand_m.faces) <= hard_cap:
                        work = cand_m
                        simplified_ok = True
                        break
            except Exception:
                continue
        if (not simplified_ok) and best_cand is not None:
            trimesh.repair.fill_holes(best_cand)
            work = best_cand

    # Iterative multi-pass decimation cascade so thin multi-ribbed shells always drop below hard_cap
    over_hard_cap = len(work.faces) > hard_cap
    if over_hard_cap and not low_budget:
        cur = work.copy()
        for pass_i in range(6):
            if len(cur.faces) <= hard_cap:
                break
            cur_tgt = max(int(max_tris * 0.8), min(int(hard_cap * 0.75), int(len(cur.faces) * 0.45)))
            agg_p = min(10, 8 + (pass_i // 2))
            try:
                vs_h, fs_h = fast_simplification.simplify(
                    np.asarray(cur.vertices, dtype=np.float64),
                    np.asarray(cur.faces, dtype=np.int64),
                    target_count=int(cur_tgt),
                    agg=int(agg_p),
                )
                cand_h = trimesh.Trimesh(vertices=vs_h, faces=fs_h, process=False)
                cand_h.update_faces(cand_h.nondegenerate_faces())
                cand_h.remove_unreferenced_vertices()
                cand_h.merge_vertices()
                if len(cand_h.faces) < 12 or len(cand_h.faces) >= len(cur.faces):
                    break
                cur = cand_h
            except Exception:
                break
        if 12 <= len(cur.faces) <= hard_cap:
            man_c = to_manifold(cur)
            if man_c is not None and man_c.volume() > 1e-2:
                comps_c = sorted([c for c in man_c.decompose() if c.volume() > 1e-2], key=lambda c: -c.volume())
                if comps_c:
                    work = from_manifold(comps_c[0])
                    work.merge_vertices()
                    over_hard_cap = len(work.faces) > hard_cap
            else:
                trimesh.repair.fix_winding(cur)
                trimesh.repair.fill_holes(cur)
                work = cur
                over_hard_cap = len(work.faces) > hard_cap
        else:
            work = cur
            over_hard_cap = True
    elif not over_hard_cap:
        # Ensure clean closed manifold before Fast Path A
        man_w = to_manifold(work)
        if man_w is not None and man_w.volume() > 1e-2:
            comps_w = sorted([c for c in man_w.decompose() if c.volume() > 1e-2], key=lambda c: -c.volume())
            if comps_w:
                work = from_manifold(comps_w[0])
                work.merge_vertices()
                over_hard_cap = len(work.faces) > hard_cap

    # Fast Path A: Shared-topology closed shell -> validated TopoDS_Solid
    if not over_hard_cap:
        sol_a = _build_shared_topology_solid(work)
        if sol_a is not None:
            return sol_a

    # Path B: Tolerance sewing when face count is modest (<= 3000 triangles)
    if (not over_hard_cap) and len(work.faces) <= 3000:
        verts_b = np.asarray(work.vertices, dtype=np.float64)
        faces_b = np.asarray(work.faces, dtype=np.int64)
        for sew_tol in (0.08, 0.20):
            sewer = BRepBuilderAPI_Sewing(sew_tol)
            for tri in faces_b:
                p0, p1, p2 = verts_b[tri[0]], verts_b[tri[1]], verts_b[tri[2]]
                if np.linalg.norm(np.cross(p1 - p0, p2 - p0)) < 1e-8:
                    continue
                pb = BRepBuilderAPI_MakePolygon()
                pb.Add(gp_Pnt(float(p0[0]), float(p0[1]), float(p0[2])))
                pb.Add(gp_Pnt(float(p1[0]), float(p1[1]), float(p1[2])))
                pb.Add(gp_Pnt(float(p2[0]), float(p2[1]), float(p2[2])))
                pb.Close()
                if pb.IsDone():
                    fb = BRepBuilderAPI_MakeFace(pb.Wire(), True)
                    if fb.IsDone():
                        sewer.Add(fb.Face())
            sewer.Perform()
            sewed = sewer.SewedShape()

            best_sol = None
            best_nfaces = 0
            sh_exp = TopExp_Explorer(sewed, TopAbs_SHELL)
            while sh_exp.More():
                sh_i = TopoDS.Shell_s(sh_exp.Current())
                sf_s = ShapeFix_Shell(sh_i)
                sf_s.Perform()
                fixed_shell = sf_s.Shell()
                if BRep_Tool.IsClosed_s(fixed_shell):
                    sm = BRepBuilderAPI_MakeSolid(fixed_shell)
                    if sm.IsDone():
                        sf_sol = ShapeFix_Solid(sm.Solid())
                        sf_sol.Perform()
                        sol = sf_sol.Solid()
                        if BRepCheck_Analyzer(sol).IsValid():
                            nf = 0
                            fe = TopExp_Explorer(sol, TopAbs_FACE)
                            while fe.More():
                                nf += 1
                                fe.Next()
                            if nf > best_nfaces:
                                best_nfaces = nf
                                best_sol = sol
                sh_exp.Next()
            if best_sol is not None:
                return best_sol

    # Unconditional VTK voxel proxy fallback whenever Fast Path A & Path B fail (including <= 3000 face meshes)
    bmin, bmax = work.bounds
    ext = np.maximum(bmax - bmin, 1e-6)
    min_vox_floor = 900 if low_budget else 1600
    tgt_vox = min(max(int(max_tris), min_vox_floor), 4800)
    vox_tiers = (
        ((76, 0, 7), (96, 1, 5), (64, 1, 7))
        if low_budget
        else ((112, 1, 5), (96, 1, 5), (76, 0, 7), (64, 1, 7))
    )
    for grid_n, dil_iters, agg_v in vox_tiers:
        try:
            pitch = float(np.max(ext) / float(grid_n))
            if pitch <= 1e-5:
                continue
            pad_mult = 3.0 if dil_iters > 0 else 2.0
            origin = np.asarray(bmin, dtype=np.float64) - pad_mult * pitch
            grid_max = np.asarray(bmax, dtype=np.float64) + pad_mult * pitch
            shape = tuple(int(x) for x in (np.ceil((grid_max - origin) / pitch).astype(int) + 1))
            occ = vtk_voxelize_solid(work, origin=origin, spacing=pitch, shape=shape)
            if not np.any(occ):
                continue
            if dil_iters > 0:
                occ = binary_dilation(occ, iterations=dil_iters)
            vox_mesh = vtk_isosurface(occ.astype(np.float32), origin=origin, spacing=pitch, level=0.5)
            mv_raw = to_manifold(vox_mesh)
            if mv_raw is not None and mv_raw.volume() > 1e-2:
                mv_comps = sorted([c for c in mv_raw.decompose() if c.volume() > 1e-2], key=lambda c: -c.volume())
                vm_main = from_manifold(mv_comps[0]) if mv_comps else vox_mesh
            else:
                vm_main = vox_mesh
            if len(vm_main.faces) > tgt_vox:
                vs_v, fs_v = fast_simplification.simplify(
                    np.asarray(vm_main.vertices, dtype=np.float64),
                    np.asarray(vm_main.faces, dtype=np.int64),
                    target_count=int(tgt_vox),
                    agg=int(agg_v),
                )
                vm_main = trimesh.Trimesh(vertices=vs_v, faces=fs_v, process=False)
                vm_main.update_faces(vm_main.nondegenerate_faces())
                vm_main.remove_unreferenced_vertices()
                vm_main.merge_vertices()
                trimesh.repair.fix_winding(vm_main)
                trimesh.repair.fix_normals(vm_main)
            man_v = to_manifold(vm_main)
            if man_v is not None and man_v.volume() > 1e-2:
                comps_v = sorted([c for c in man_v.decompose() if c.volume() > 1e-2], key=lambda c: -c.volume())
                if comps_v:
                    vox_proxy = from_manifold(comps_v[0])
                    vox_proxy.merge_vertices()
                    sol_v = _build_shared_topology_solid(vox_proxy)
                    if sol_v is not None:
                        return sol_v
        except Exception:
            continue
    return None


def _mesh_to_ocp_solid(mesh: trimesh.Trimesh, max_tris: int = 2400, *, preserve_voids: bool = False) -> Optional[Any]:
    """Convert a watertight Manifold triangle mesh (single or multi-body) into valid OCCT Solid/Compound."""
    if len(mesh.faces) < 4:
        return None
    sig_parts: List[trimesh.Trimesh] = []
    man_all = to_manifold(mesh)
    if man_all is not None and man_all.volume() > 1e-1:
        shells = man_all.decompose()
        if preserve_voids and any(c.volume() < 0 for c in shells):
            # Each semantic part has one exterior. Include closed cavities in that same STEP solid.
            builder = BRepBuilderAPI_MakeSolid()
            for shell in sorted(shells, key=lambda c: -c.volume()):
                inner = shell.volume() < 0
                surface = from_manifold(shell)
                if inner:
                    surface.invert()
                solid = _single_component_to_ocp_solid(surface, max_tris=max_tris)
                if solid is None:
                    return None
                faces = cq.Shape.cast(solid).Shells()
                if len(faces) != 1:
                    return None
                shape = faces[0].wrapped
                builder.Add(TopoDS.Shell_s(shape.Reversed()) if inner else shape)
            result = builder.Solid()
            return result if BRepCheck_Analyzer(result).IsValid() else None
        comps_m = sorted([c for c in shells if c.volume() > 1e-1], key=lambda c: -c.volume())
        if comps_m:
            sig_thresh = max(15.0, 0.025 * float(comps_m[0].volume()))
            sig_m = [c for c in comps_m if float(c.volume()) >= sig_thresh] or [comps_m[0]]
            sig_parts = [from_manifold(cm) for cm in sig_m]

    if not sig_parts:
        parts = [p for p in mesh.split(only_watertight=False) if len(p.faces) >= 12]
        if len(parts) <= 1:
            return _single_component_to_ocp_solid(mesh, max_tris=max_tris)
        parts.sort(key=lambda p: -len(p.faces))
        max_f = len(parts[0].faces)
        sig_parts = [p for p in parts if len(p.faces) >= max(24, int(0.025 * max_f))] or [parts[0]]

    if len(sig_parts) == 1:
        return _single_component_to_ocp_solid(sig_parts[0], max_tris=max_tris)

    tot_f = max(1, sum(len(p.faces) for p in sig_parts))
    solids: List[Any] = []
    for sp in sig_parts:
        budget_i = max(350, int(round(max_tris * len(sp.faces) / tot_f)))
        sol_i = _single_component_to_ocp_solid(sp, max_tris=budget_i)
        if sol_i is not None:
            solids.append(sol_i)
    if not solids:
        return None
    if len(solids) == 1:
        return solids[0]
    builder = BRep_Builder()
    comp = TopoDS_Compound()
    builder.MakeCompound(comp)
    for s in solids:
        builder.Add(comp, s)
    return comp


def _aabbs_overlap(b0_min: np.ndarray, b0_max: np.ndarray, b1_min: np.ndarray, b1_max: np.ndarray, pad: float = 0.0) -> bool:
    return bool(np.all((b0_max + pad) >= b1_min) and np.all((b1_max + pad) >= b0_min))


def plan_assembly_sequence(
    parts: List[AssemblyPart],
    joints: List[JointRecord],
) -> Tuple[bool, List[int], Dict[int, int]]:
    """Compute a deadlock-free global assembly order & exploded stages via Directional Blocking Graph (DBG)."""
    n_p = len(parts)
    if n_p == 0:
        return True, [], {}
    if n_p == 1:
        return True, [parts[0].part_id], {parts[0].part_id: 0}

    id_to_part = {p.part_id: p for p in parts}
    all_pts = np.vstack([p.mesh_assembled.bounds for p in parts])
    g_diag = max(float(np.linalg.norm(np.max(all_pts, axis=0) - np.min(all_pts, axis=0))), 20.0)

    # Directed edge u -> v means u MUST be installed BEFORE v
    edges: Dict[int, set] = {p.part_id: set() for p in parts}
    for p in parts:
        if p.parent_id is not None and p.parent_id in id_to_part and p.parent_id != p.part_id:
            edges[p.parent_id].add(p.part_id)
    for j in joints:
        if j.parent_part_id in id_to_part and j.child_part_id in id_to_part and j.parent_part_id != j.child_part_id:
            edges[j.parent_part_id].add(j.child_part_id)

    bounds_map = {p.part_id: (np.asarray(p.mesh_assembled.bounds[0], dtype=np.float64), np.asarray(p.mesh_assembled.bounds[1], dtype=np.float64)) for p in parts}
    for p in parts:
        if p.parent_id is None:
            continue
        rem_dir = p.insertion_axis
        if rem_dir is None or float(np.linalg.norm(rem_dir)) < 1e-8:
            cand_js = [j.insertion_axis for j in joints if j.child_part_id == p.part_id]
            rem_dir = cand_js[0] if cand_js else np.array([0.0, 0.0, 1.0], dtype=np.float64)
        d = np.asarray(rem_dir, dtype=np.float64)
        d /= max(float(np.linalg.norm(d)), 1e-12)

        b0, b1 = bounds_map[p.part_id]
        sw_pts = np.vstack([b0 + t * d for t in (2.0, 1.1 * g_diag)] + [b1 + t * d for t in (2.0, 1.1 * g_diag)])
        sw_min = np.min(sw_pts, axis=0)
        sw_max = np.max(sw_pts, axis=0)

        for other in parts:
            oid = other.part_id
            if oid == p.part_id or oid == p.parent_id:
                continue
            ob0, ob1 = bounds_map[oid]
            if not _aabbs_overlap(sw_min, sw_max, ob0, ob1, pad=1.0):
                continue
            blocked = False
            for frac in (3.0 / g_diag, 0.25, 0.50, 0.85, 1.15):
                t_step = float(frac * g_diag)
                if t_step < 2.5:
                    continue
                if not _aabbs_overlap(b0 + t_step * d, b1 + t_step * d, ob0, ob1, pad=0.2):
                    continue
                ov = float((p.manifold_assembled.translate((t_step * d).tolist()) ^ other.manifold_assembled).volume())
                if ov > 0.25:
                    blocked = True
                    break
            if blocked:
                # Removing p along +d hits other -> other blocks p -> in installation order p MUST go BEFORE other
                edges[p.part_id].add(oid)

    # Wave-based Kahn's topological sort
    indeg: Dict[int, int] = {pid: 0 for pid in id_to_part}
    for u, vs in edges.items():
        for v in vs:
            indeg[v] += 1

    queue = sorted([pid for pid, deg in indeg.items() if deg == 0])
    order: List[int] = []
    stages: Dict[int, int] = {}
    cur_stage = 0
    while queue:
        next_q: List[int] = []
        for u in queue:
            order.append(u)
            stages[u] = cur_stage
            for v in sorted(edges[u]):
                indeg[v] -= 1
                if indeg[v] == 0:
                    next_q.append(v)
        queue = sorted(next_q)
        cur_stage += 1

    deadlock_free = bool(len(order) == n_p)
    if not deadlock_free:
        # Fallback wave completion for any cycle nodes while surfacing deadlock_free=False cleanly
        rem_ids = [p.part_id for p in parts if p.part_id not in stages]
        for pid in rem_ids:
            stages[pid] = cur_stage
            order.append(pid)
    return deadlock_free, order, stages


def verify_assembly(
    parts: List[AssemblyPart],
    joints: List[JointRecord],
    printer: PrinterProfile,
) -> AssemblyVerification:
    """Run formal verification gates: watertight, single-island, AABB-pruned collision, bed fit & DBG sequence."""
    all_wt = all(bool(p.mesh_assembled.is_watertight and p.volume_mm3 > 1e-2) for p in parts)
    # A negatively wound shell describes a sealed void, not a separate part.
    all_single = all(sum(c.volume() > 0 for c in p.manifold_assembled.decompose()) == 1 for p in parts)

    bounds = [(np.asarray(p.mesh_assembled.bounds[0], dtype=np.float64), np.asarray(p.mesh_assembled.bounds[1], dtype=np.float64)) for p in parts]
    max_col = 0.0
    for i in range(len(parts)):
        bi0, bi1 = bounds[i]
        for j in range(i + 1, len(parts)):
            bj0, bj1 = bounds[j]
            if not _aabbs_overlap(bi0, bi1, bj0, bj1, pad=0.5):
                continue
            ov = float((parts[i].manifold_assembled ^ parts[j].manifold_assembled).volume())
            max_col = max(max_col, ov)

    all_sweeps = all(j.sweep_pass for j in joints)
    all_fit = all(bool(p.orientation_audit.get("fits_bed", False)) for p in parts)
    dl_free, seq_order, seq_stages = plan_assembly_sequence(parts, joints)

    notes: List[str] = []
    if not all_fit:
        notes.append(f"Some parts exceed {printer.display_name} single-piece envelope; check assembly_bom.json.")
    if not dl_free:
        notes.append("Directional Blocking Graph detected cyclic removal blocking; verify manual assembly clearance.")
    return AssemblyVerification(
        all_watertight=all_wt,
        all_single_component=all_single,
        max_collision_mm3=max_col,
        collision_free=bool(max_col < 0.05),
        all_sweeps_pass=all_sweeps,
        all_fit_bed=all_fit,
        deadlock_free_sequence=dl_free,
        assembly_order=seq_order,
        assembly_stages=seq_stages,
        notes=notes,
    )


def _render_assembly_qa(
    parts: List[AssemblyPart],
    joints: List[JointRecord],
    printer: PrinterProfile,
    out_png: Path,
    assembly_stages: Optional[Dict[int, int]] = None,
) -> Path:
    """Render 4-panel visual QA sheet: Assembled, Exploded, Joint Clearance Section, & Individual Bed Fit."""
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig = plt.figure(figsize=(14.0, 11.5), dpi=135, facecolor="#F4F6F9")

    # Compute overall bounds
    all_pts = np.vstack([p.mesh_assembled.bounds for p in parts])
    gmin, gmax = np.min(all_pts, axis=0), np.max(all_pts, axis=0)
    center = 0.5 * (gmin + gmax)
    half = 0.58 * max(float(np.max(gmax - gmin)), 1.0)

    def plot_mesh_collection(ax, m_list: List[Tuple[trimesh.Trimesh, Tuple[float, float, float, float]]], lim_center, lim_half):
        ldir1 = np.array([-0.38, -0.52, 0.76])
        ldir2 = np.array([0.55, 0.35, 0.25])
        for m, col in m_list:
            plot_m = m
            if len(m.faces) > 16000:
                vs, fs = fast_simplification.simplify(
                    np.asarray(m.vertices, dtype=np.float64),
                    np.asarray(m.faces, dtype=np.int64),
                    target_count=16000,
                    agg=4,
                )
                plot_m = trimesh.Trimesh(vertices=vs, faces=fs, process=False)
                plot_m.fix_normals()
            tris = plot_m.vertices[plot_m.faces]
            fn = plot_m.face_normals
            shade = 0.38 + 0.44 * np.maximum(0.0, fn @ ldir1) + 0.20 * np.maximum(0.0, fn @ ldir2)
            fc_rgba = np.tile(np.array(col), (len(tris), 1))
            fc_rgba[:, :3] = np.clip(fc_rgba[:, :3] * shade[:, None], 0.0, 1.0)
            ax.add_collection3d(Poly3DCollection(tris, facecolors=fc_rgba, edgecolors="none", antialiased=False))
        ax.set_xlim(lim_center[0] - lim_half, lim_center[0] + lim_half)
        ax.set_ylim(lim_center[1] - lim_half, lim_center[1] + lim_half)
        ax.set_zlim(lim_center[2] - lim_half, lim_center[2] + lim_half)
        ax.view_init(elev=22, azim=-126)
        ax.set_box_aspect([1, 1, 1])
        ax.set_axis_off()

    # Panel 1: Assembled Multi-Part View
    ax1 = fig.add_subplot(221, projection="3d", facecolor="#F4F6F9")
    plot_mesh_collection(
        ax1,
        [(p.mesh_assembled, PART_PALETTE_RGBA[i % len(PART_PALETTE_RGBA)]) for i, p in enumerate(parts)],
        center,
        half,
    )
    ax1.set_title(f"1. Assembled View ({len(parts)} Parts, {len(joints)} Joints)", fontsize=11.5, fontweight="bold")

    # Panel 2: Exploded View
    ax2 = fig.add_subplot(222, projection="3d", facecolor="#F4F6F9")
    exp_meshes = []
    shift_mag = max(0.24 * float(np.linalg.norm(gmax - gmin)), 28.0)
    # Accumulate offsets per part along insertion axis weighted by DBG assembly stage
    part_offsets: Dict[int, np.ndarray] = {p.part_id: np.zeros(3) for p in parts}
    st_map = assembly_stages or {}
    for idx, j in enumerate(joints):
        st_mult = float(max(st_map.get(j.child_part_id, 1), 1))
        part_offsets[j.child_part_id] = j.insertion_axis * (shift_mag * st_mult * (0.75 + 0.12 * (idx % 2)))
    for i, p in enumerate(parts):
        pm = p.mesh_assembled.copy()
        off_v = part_offsets.get(p.part_id, np.zeros(3))
        if np.linalg.norm(off_v) < 1e-6 and p.parent_id is not None and p.insertion_axis is not None:
            st_mult = float(max(st_map.get(p.part_id, 1), 1))
            off_v = p.insertion_axis * (shift_mag * st_mult)
        pm.apply_translation(off_v)
        exp_meshes.append((pm, PART_PALETTE_RGBA[i % len(PART_PALETTE_RGBA)]))
    e_pts = np.vstack([m.bounds for m, _ in exp_meshes])
    ec = 0.5 * (np.min(e_pts, axis=0) + np.max(e_pts, axis=0))
    eh = 0.56 * max(float(np.max(np.max(e_pts, axis=0) - np.min(e_pts, axis=0))), 1.0)
    plot_mesh_collection(ax2, exp_meshes, ec, eh)
    ax2.set_title("2. Exploded Assembly & Insertion Axes", fontsize=11.5, fontweight="bold")

    # Panel 3: Zoomed Joint Interface Cross-Section (showcase primary structural joint with deepest engagement)
    ax3 = fig.add_subplot(223, facecolor="#FFFFFF")
    if joints:
        j0 = max(joints, key=lambda j: j.insertion_depth_mm)
        p_parent = next((p for p in parts if p.part_id == j0.parent_part_id), parts[0])
        p_child = next((p for p in parts if p.part_id == j0.child_part_id), parts[-1])
        anc = np.asarray(j0.anchor_centers_world[0], dtype=np.float64)
        u_j, v_j, n_j = _orthonormal_frame(j0.plane_normal)
        sec_n = u_j  # slice perpendicular to v_j? Use u_j as plane normal -> horizontal coordinate is v_j, vertical is n_j
        for m_obj, col_hex, lbl in [
            (p_parent.mesh_assembled, "#1D4ED8", f"Parent ({p_parent.name})"),
            (p_child.mesh_assembled, "#EA580C", f"Child ({p_child.name})"),
        ]:
            sec = m_obj.section(plane_origin=anc, plane_normal=sec_n)
            if sec is not None:
                first_lbl = True
                for ent in sec.entities:
                    pts3 = sec.vertices[ent.points]
                    x_s = (pts3 - anc) @ v_j
                    y_s = (pts3 - anc) @ n_j
                    ax3.plot(x_s, y_s, color=col_hex, linewidth=1.8, label=lbl if first_lbl else None)
                    first_lbl = False
        ax3.axvline(0.0, color="#94A3B8", linestyle=":", linewidth=0.9)
        ax3.axhline(0.0, color="#64748B", linestyle="--", linewidth=0.9)
        zoom = (
            max(float(np.linalg.norm(p_child.mesh_assembled.extents[:2])) * 0.55, 28.0)
            if j0.joint_type == "rabbet_lip"
            else max(j0.insertion_depth_mm * 2.2, 22.0)
        )
        ax3.set_xlim(-zoom, zoom)
        ax3.set_ylim(-zoom * 0.85, zoom * 0.85)
        ax3.set_aspect("equal", adjustable="box")
        ax3.grid(True, linestyle="--", alpha=0.35)
        ax3.legend(loc="upper right", fontsize=8.5)
        ax3.set_title(
            f"3. Joint Cross-Section ({j0.joint_type}, tol={j0.xy_clearance_mm:.2f}/{j0.z_clearance_mm:.2f} mm)",
            fontsize=11.0,
            fontweight="bold",
        )
    else:
        ax3.text(0.5, 0.5, "Single-part print (no joints)", ha="center", va="center")

    # The orientation checks apply to individual parts. Only the slicer arranges plates.
    ax4 = fig.add_subplot(224)
    ax4.axis("off")
    ax4.set_title(f"4. {printer.display_name} · Individual part fit", fontsize=11, fontweight="bold")
    rows = [
        [f"P{p.part_id:02d}   {p.role}", *(f"{d:.1f}" for d in p.extents_print_mm),
         "Fits" if p.orientation_audit.get("fits_bed") else "Oversize"]
        for p in parts
    ]
    table = ax4.table(cellText=rows, colLabels=["Part", "X (mm)", "Y (mm)", "Z (mm)", "Bed"],
                      colWidths=[0.46, 0.13, 0.13, 0.13, 0.15], cellLoc="center", loc="center")
    table.scale(1, min(2.4, 24 / (len(parts) + 1)))
    for (row, col), cell in table.get_celld().items():
        cell.set_edgecolor("#E2E8F0")
        if row == 0:
            cell.set_facecolor("#334155")
            cell.set_text_props(color="white", weight="bold")
        elif col == 0:
            color = PART_PALETTE_RGBA[(row - 1) % len(PART_PALETTE_RGBA)]
            cell.set_facecolor((*color[:3], 0.16))
            cell.set_text_props(ha="left")
        elif col == 4:
            cell.set_text_props(color="#047857" if rows[row - 1][-1] == "Fits" else "#BE123C", weight="bold")
    ax4.text(0.5, 0.035, "Each part checked separately. Plate layout requires slicing.",
             ha="center", fontsize=9, color="#475569")

    plt.tight_layout(pad=1.1)
    fig.savefig(str(out_png), dpi=140)
    plt.close(fig)
    return out_png


def _prepare_native_part_manifold(mesh: trimesh.Trimesh) -> Optional[m3d.Manifold]:
    """Repair an arbitrary Tripo 3.5 native part mesh into a single-island positive-volume Manifold."""
    if len(mesh.faces) == 0 or len(mesh.vertices) == 0:
        return None
    man = to_manifold(mesh)
    if man is None:
        from .preprocess import _clean_single_part_manifold

        cleaned, _, _ = _clean_single_part_manifold(mesh.copy(), target_faces=0, voxel_res=96)
        man = to_manifold(cleaned)
    if man is None or man.num_tri() == 0:
        return None
    if man.volume() < 0:
        m_inv = from_manifold(man)
        m_inv.invert()
        man_inv = to_manifold(m_inv)
        if man_inv is not None and man_inv.volume() > 0:
            man = man_inv
    comps = [c for c in man.decompose() if c.volume() > 1e-2]
    if not comps:
        return None
    comps.sort(key=lambda c: -c.volume())
    return comps[0]


def _estimate_native_contact_plane(
    p_mesh: trimesh.Trimesh,
    c_mesh: trimesh.Trimesh,
    p_pts: np.ndarray,
    c_pts: np.ndarray,
    d_pair: float,
) -> Tuple[np.ndarray, float, float]:
    """Estimate mating plane (unit normal parent->child, offset, seam_gap_mm) across a native part interface."""
    tree_p = cKDTree(p_pts)
    tree_c = cKDTree(c_pts)
    tol_tight = max(0.45, d_pair + 0.40)
    tol = max(1.8, d_pair + 1.2)
    dp, _ = tree_p.query(c_pts, k=1)
    dc, _ = tree_c.query(p_pts, k=1)
    near_c_t = c_pts[dp <= tol_tight]
    near_p_t = p_pts[dc <= tol_tight]
    tight_pts = np.vstack([a for a in (near_p_t, near_c_t) if len(a) > 0]) if (len(near_p_t) or len(near_c_t)) else np.empty((0, 3))
    if len(tight_pts) >= 12:
        contact_pts = tight_pts
    else:
        near_c = c_pts[dp <= tol]
        near_p = p_pts[dc <= tol]
        contact_pts = np.vstack([a for a in (near_p, near_c) if len(a) > 0]) if (len(near_p) or len(near_c)) else np.vstack([p_pts, c_pts])

    c_mid = np.mean(contact_pts, axis=0)
    p_cent = np.asarray(p_mesh.center_mass if p_mesh.is_watertight else np.mean(p_pts, axis=0), dtype=np.float64)
    c_cent = np.asarray(c_mesh.center_mass if c_mesh.is_watertight else np.mean(c_pts, axis=0), dtype=np.float64)
    v_pc = c_cent - p_cent
    v_norm = float(np.linalg.norm(v_pc))
    v_pc = (v_pc / v_norm) if v_norm > 1e-8 else np.array([0.0, 0.0, 1.0])

    n = v_pc.copy()
    if len(contact_pts) >= 12:
        centered = contact_pts - c_mid
        cov = (centered.T @ centered) / max(len(contact_pts), 1)
        eigvals, eigvecs = np.linalg.eigh(cov)
        n_pca = eigvecs[:, 0]
        n_pca /= max(float(np.linalg.norm(n_pca)), 1e-12)
        if np.dot(n_pca, v_pc) < 0:
            n_pca = -n_pca
        if abs(float(np.dot(n_pca, v_pc))) >= 0.15:
            n = n_pca

    # Snap near-orthogonal interfaces cleanly to cardinal axes (within 14 deg)
    best_ax = None
    best_dot = np.cos(np.radians(14.0))
    for ax in (
        np.array([1.0, 0.0, 0.0]),
        np.array([-1.0, 0.0, 0.0]),
        np.array([0.0, 1.0, 0.0]),
        np.array([0.0, -1.0, 0.0]),
        np.array([0.0, 0.0, 1.0]),
        np.array([0.0, 0.0, -1.0]),
    ):
        d = float(np.dot(n, ax))
        if d >= best_dot:
            best_dot = d
            best_ax = ax
    if best_ax is not None:
        n = best_ax

    offset = float(np.dot(c_mid, n))
    seam_gap_mm = float(np.clip(d_pair, 0.0, 3.5))
    try:
        tol_f = max(2.5, d_pair + 1.8)
        p_fc = np.asarray(p_mesh.triangles_center, dtype=np.float64)
        p_fn = np.asarray(p_mesh.face_normals, dtype=np.float64)
        c_fc = np.asarray(c_mesh.triangles_center, dtype=np.float64)
        c_fn = np.asarray(c_mesh.face_normals, dtype=np.float64)
        if len(p_fc) > 0 and len(c_fc) > 0:
            dp_f, _ = tree_c.query(p_fc, k=1)
            dc_f, _ = tree_p.query(c_fc, k=1)
            p_opp = p_fc[(dp_f <= tol_f) & ((p_fn @ n) >= 0.55)]
            c_opp = c_fc[(dc_f <= tol_f) & ((c_fn @ n) <= -0.55)]
            if len(p_opp) > 0 and len(c_opp) > 0:
                z_p = float(np.median(p_opp @ n))
                z_c = float(np.median(c_opp @ n))
                offset = 0.5 * (z_p + z_c)
                seam_gap_mm = float(np.clip(z_c - z_p, 0.0, 3.5))
    except Exception:
        pass
    return n, offset, seam_gap_mm


def _export_production_stl(mesh: trimesh.Trimesh, path: Path) -> None:
    """Check the actual float32 triangle soup, including vertex welding on reload."""
    data = mesh.export(file_type="stl")
    restored = trimesh.load_mesh(BytesIO(data), file_type="stl")
    # A weld at a single vertex may leave every edge paired while changing topology.
    if not restored.is_volume or restored.euler_number != mesh.euler_number:
        man = to_manifold(mesh)
        if man is None:
            raise ValueError(f"Invalid solid for {path.name}")
        clean = from_manifold(man.simplify(0.0))
        # STL has no vertex indices. Separate coincident branches of a pinched
        # edge towards their own neighbours by at most 0.0001 mm.
        _, inverse, counts = np.unique(clean.vertices, axis=0, return_inverse=True, return_counts=True)
        vertices = clean.vertices.copy()
        for i in np.flatnonzero(counts[inverse.ravel()] > 1):
            delta = clean.vertices[clean.vertex_neighbors[i]].mean(axis=0) - clean.vertices[i]
            vertices[i] += delta * min(0.01, 1e-4 / max(np.linalg.norm(delta), 1e-12))
        clean.vertices = vertices
        data = clean.export(file_type="stl")
        restored = trimesh.load_mesh(BytesIO(data), file_type="stl")
    if (not restored.is_volume or restored.euler_number % 2
            or not np.isclose(restored.volume, mesh.volume, rtol=1e-6, atol=0.01)):
        raise ValueError(f"STL round-trip failed for {path.name}")
    path.write_bytes(data)


def _fits_print_bed(mesh: trimesh.Trimesh, printer: PrinterProfile, down: Optional[np.ndarray] = None) -> bool:
    """Use the same orientations, margins and seating tolerance as the STL export."""
    _, _, audit = optimize_print_orientation(mesh, printer, preferred_down_normal=down, seat_flat_tol_mm=0.20)
    return bool(audit["fits_bed"])


def _print_sections(
    mesh: trimesh.Trimesh,
    seams: List[Dict[str, Any]],
    printer: PrinterProfile,
    limit: int,
) -> List[trimesh.Trimesh]:
    """Try the product's preferred cuts first, then bisect remaining oversized sections."""
    from .product_split import _solid_components

    pending = [(mesh, seams)]
    done: List[trimesh.Trimesh] = []
    while pending:
        part, hints = pending.pop()
        if len(done) + len(pending) + 1 >= limit or _fits_print_bed(part, printer):
            done.append(part)
            continue
        man = to_manifold(part)
        if man is None:
            raise ValueError("Invalid production part while splitting for print")
        axis = int(np.argmax(part.extents))
        mid = float(np.mean(part.bounds[:, axis]))
        for i, seam in enumerate([*hints, {"axis": "XYZ"[axis], "offset": mid}]):
            normal = np.eye(3)["XYZ".index(seam["axis"])]
            halves = man.split_by_plane(normal, float(seam["offset"]))
            if any(h.volume() <= 1e-2 for h in halves):
                continue
            pieces = [c for half in halves for c in _solid_components(half)]
            if not 2 <= len(pieces) <= limit - len(done) - len(pending):
                continue
            if not math.isclose(sum(c.volume() for c in pieces), man.volume(), rel_tol=1e-6):
                continue
            pending.extend((from_manifold(c), hints[i + 1:]) for c in reversed(pieces))
            break
        else:
            done.append(part)
    return done


def design_and_verify_assembly(
    mesh: trimesh.Trimesh,
    out_dir: Path,
    stem: str = "product",
    printer_name: str = "bambu_x1c",
    material_name: str = "PLA",
    strategy: str = "auto",
    joint_type: str = "auto",
    max_parts: int = 8,
    enforce_build_volume: bool = True,
    manual_splits: Optional[List[SplitPlane]] = None,
    prim_model: Optional[PrimitiveModel] = None,
    run_slicer: bool = True,
    export_step: bool = True,
    generate_coupon: bool = True,
    native_parts: Optional[List[Tuple[str, trimesh.Trimesh]]] = None,
    seam_mode: str = "auto",
    product_type: Optional[str] = None,
    split_intent: str = "production",
    target_parts: Optional[int] = None,
) -> AssemblyResult:
    """Decompose mesh into interlocking printable components, verify zero collision/sweep, and export all deliverables."""
    out_dir.mkdir(parents=True, exist_ok=True)
    printer = get_printer_profile(printer_name)
    material = get_material_profile(material_name)

    @dataclass
    class _WorkNode:
        man: m3d.Manifold
        role: str
        pref_down: Optional[np.ndarray]
        parent_idx: Optional[int]
        ins_axis: Optional[np.ndarray]

    nodes: List[_WorkNode] = []
    joints: List[JointRecord] = []
    assembly_mode = "geometric_split"

    # Pass 0: Product-Semantic BOM Splitting (v1.2+)
    norm_ptype = (product_type or "").strip().lower() or None
    norm_intent = (split_intent or "production").strip().lower()
    split_for_print = norm_intent == "print" and enforce_build_volume
    sem_meta_by_name: Dict[str, Any] = {}
    sem_notes: List[str] = []
    sem_fallback: bool = False
    sem_active: bool = False
    sem_single_part: Optional[Tuple[str, m3d.Manifold]] = None

    use_native = strategy == "native_parts" and bool(native_parts)
    auto_split = norm_ptype == "auto" and (strategy == "auto" or use_native)
    if target_parts is not None and (not auto_split or manual_splits):
        raise ValueError("target_parts requires auto split without manual planes")
    if (auto_split or norm_ptype not in (None, "auto", "generic")) and not manual_splits:
        from .product_split import segment_production_parts

        sem_res = segment_production_parts(
            mesh, norm_ptype, max_parts=max_parts, native_parts=native_parts if auto_split else None,
            target_parts=target_parts,
        )
        sem_notes.extend(sem_res.notes)
        sem_fallback = bool(sem_res.fallback)
        if auto_split and sem_fallback:
            raise ValueError("Automatic split failed: " + " ".join(sem_notes))
        if not sem_res.fallback and sem_res.parts:
            expanded_parts: List[Tuple[str, trimesh.Trimesh]] = []
            # Reserve one slot per BOM item, even if the production BOM exceeds max_parts.
            extra = max(0, int(max_parts) - len(sem_res.parts))
            for sp in sem_res.parts:
                pieces = _print_sections(sp.mesh, sp.print_only_seams, printer, extra + 1) if split_for_print else [sp.mesh]
                extra -= len(pieces) - 1
                if len(pieces) > 1:
                    sem_notes.append(f"{sp.name}: split into {len(pieces)} sections for printing")
                for k, piece in enumerate(pieces, start=1):
                    name = f"{sp.name}_print_{k}" if len(pieces) > 1 else sp.name
                    expanded_parts.append((name, piece))
                    sem_meta_by_name[name] = sp

            if len(expanded_parts) >= 2:
                native_parts = expanded_parts
                strategy = "native_parts"
                max_parts = max(int(max_parts), len(expanded_parts))
                enforce_build_volume = False
                sem_active = True
            elif len(expanded_parts) == 1:
                p_name0, p_mesh0 = expanded_parts[0]
                man0 = to_manifold(p_mesh0)
                if man0 is None:
                    raise ValueError(f"Invalid production part: {p_name0}")
                native_parts = None
                sem_single_part = (p_name0, man0)
                enforce_build_volume = False
                sem_active = True
    elif norm_ptype == "generic":
        sem_fallback = True
        sem_notes.append(f"product_type={norm_ptype!r}: using generic geometric assembly planner")

    # Pass 1A: Tripo 3.5 Native Multi-Part DFA Path (when >=2 valid native parts are present)
    want_native = (strategy in ("auto", "native_parts")) and (not manual_splits) and (native_parts is not None) and (len(native_parts) >= 2)
    if want_native and native_parts is not None:
        prepared: List[Tuple[str, m3d.Manifold, trimesh.Trimesh]] = []
        for raw_name, p_mesh in native_parts:
            pm_man = to_manifold(p_mesh) if sem_active else _prepare_native_part_manifold(p_mesh)
            if sem_active and pm_man is None:
                raise ValueError(f"Invalid production part: {raw_name}")
            if pm_man is not None:
                prepared.append((raw_name, pm_man, from_manifold(pm_man)))

        if len(prepared) >= 2:
            # Order bottom-up so the lowest base part becomes root 0
            prepared.sort(key=lambda t: (
                sem_active and sem_meta_by_name[t[0]].process == "purchased_cushion",
                round(float(t[2].bounds[0, 2]), 2),
                -float(t[1].volume()),
            ))
            k_n = len(prepared)
            p_names = [t[0] for t in prepared]
            p_mans = [t[1] for t in prepared]
            p_meshes = [t[2] for t in prepared]

            samp_pts: List[np.ndarray] = []
            samp_trees: List[cKDTree] = []
            for m_i in p_meshes:
                n_s = min(1500, max(250, len(m_i.faces)))
                try:
                    pts_i, _ = trimesh.sample.sample_surface(m_i, n_s, seed=23)
                except Exception:
                    pts_i = np.asarray(m_i.vertices, dtype=np.float64)
                pts_i = np.asarray(pts_i, dtype=np.float64)
                samp_pts.append(pts_i)
                samp_trees.append(cKDTree(pts_i))

            edge_scores: Dict[Tuple[int, int], Tuple[float, float]] = {}
            p_bounds = [
                (np.asarray(m_i.bounds[0], dtype=np.float64), np.asarray(m_i.bounds[1], dtype=np.float64))
                for m_i in p_meshes
            ]
            for i in range(k_n):
                for j in range(i + 1, k_n):
                    if _aabbs_overlap(p_bounds[i][0], p_bounds[i][1], p_bounds[j][0], p_bounds[j][1], pad=4.0):
                        ov_ij = float((p_mans[i] ^ p_mans[j]).volume())
                        d_ij = float(np.min(samp_trees[i].query(samp_pts[j], k=1)[0]))
                    else:
                        ov_ij = 0.0
                        gap_v = np.maximum(0.0, np.maximum(p_bounds[i][0] - p_bounds[j][1], p_bounds[j][0] - p_bounds[i][1]))
                        d_ij = float(np.linalg.norm(gap_v))
                    if ov_ij > 1e-3:
                        sc = 1000.0 + ov_ij
                    elif d_ij <= 3.5:
                        sc = 500.0 - d_ij * 100.0
                    else:
                        sc = -d_ij
                    edge_scores[(i, j)] = (sc, d_ij)

            # Build root-first Prim spanning tree
            in_tree = {0}
            order = [0]
            tree_edges: List[Tuple[int, int, float, float]] = []
            while len(in_tree) < k_n:
                best_edge = None
                best_tuple = (-1e12, 0.0)
                for u_i in order:
                    for v_j in range(k_n):
                        if v_j in in_tree:
                            continue
                        key = (u_i, v_j) if u_i < v_j else (v_j, u_i)
                        sc, d_ij = edge_scores[key]
                        if sc > best_tuple[0]:
                            best_tuple = (sc, d_ij)
                            best_edge = (u_i, v_j, sc, d_ij)
                if best_edge is None:
                    break
                in_tree.add(best_edge[1])
                order.append(best_edge[1])
                tree_edges.append(best_edge)

            rank = {nid: idx for idx, nid in enumerate(order)}

            # Resolve inter-part intersections cleanly by tree hierarchy order BEFORE joint synthesis
            for r_i in range(len(order)):
                a = order[r_i]
                for r_j in range(r_i + 1, len(order)):
                    b = order[r_j]
                    ba0, ba1 = np.asarray(p_meshes[a].bounds[0]), np.asarray(p_meshes[a].bounds[1])
                    bb0, bb1 = np.asarray(p_meshes[b].bounds[0]), np.asarray(p_meshes[b].bounds[1])
                    if not _aabbs_overlap(ba0, ba1, bb0, bb1, pad=0.2):
                        continue
                    if not sem_active and float((p_mans[a] ^ p_mans[b]).volume()) > 1e-3:
                        diff = p_mans[b] - p_mans[a]
                        comps_d = [c for c in diff.decompose() if c.volume() > 1e-2]
                        if comps_d:
                            comps_d.sort(key=lambda c: -c.volume())
                            p_mans[b] = comps_d[0]
                            p_meshes[b] = from_manifold(p_mans[b])

            parent_map: Dict[int, Optional[int]] = {0: None}
            ins_map: Dict[int, Optional[np.ndarray]] = {0: None}
            primary_pairs = set()

            def _joint_preserves_parts(a, b, parent, child, axis):
                if not sem_active:
                    return True
                if any(sem_meta_by_name[p_names[i]].process == "purchased_cushion" for i in (a, b)):
                    return False
                # The connector cleanup keeps only the largest shell, which would fill enclosed voids.
                if len(p_mans[a].decompose()) > 1 or len(p_mans[b].decompose()) > 1:
                    return False
                parent_axis = ins_map.get(a)
                return not split_for_print or (
                    _fits_print_bed(from_manifold(parent), printer, -parent_axis if parent_axis is not None else None)
                    and _fits_print_bed(from_manifold(child), printer, -axis)
                )

            for pid_u, cid_v, _, d_raw in tree_edges:
                parent_map[cid_v] = pid_u
                primary_pairs.add((min(pid_u, cid_v), max(pid_u, cid_v)))
                # Re-measure trimmed interface distance cleanly
                m_u = p_meshes[pid_u]
                m_v = p_meshes[cid_v]
                pts_u, _ = trimesh.sample.sample_surface(m_u, min(1500, max(250, len(m_u.faces))), seed=31)
                pts_v, _ = trimesh.sample.sample_surface(m_v, min(1500, max(250, len(m_v.faces))), seed=37)
                pts_u = np.asarray(pts_u, dtype=np.float64)
                pts_v = np.asarray(pts_v, dtype=np.float64)
                d_cur = float(np.min(cKDTree(pts_u).query(pts_v, k=1)[0]))
                if d_cur <= 3.5 or d_raw <= 3.5:
                    p_orig = p_mans[pid_u]
                    c_orig = p_mans[cid_v]
                    n_j, off_j, seam_gap_j = _estimate_native_contact_plane(m_u, m_v, pts_u, pts_v, d_cur)
                    p_cand, c_cand, jrec = synthesize_joint(
                        parent_man=p_orig,
                        child_man=c_orig,
                        plane_normal=n_j,
                        plane_offset=off_j,
                        joint_type=joint_type,
                        printer=printer,
                        joint_id=len(joints),
                        parent_part_id=pid_u,
                        child_part_id=cid_v,
                        seam_gap_mm=seam_gap_j,
                    )
                    post_ov = float((p_cand ^ c_cand).volume())
                    ok_single = len(p_cand.decompose()) == 1 and len(c_cand.decompose()) == 1
                    ok_vol = p_cand.volume() >= 0.85 * p_orig.volume() and c_cand.volume() >= 0.85 * c_orig.volume()
                    if (post_ov < 0.05 and jrec.sweep_pass and ok_single and ok_vol
                            and _joint_preserves_parts(pid_u, cid_v, p_cand, c_cand, jrec.insertion_axis)):
                        p_mans[pid_u] = p_cand
                        p_mans[cid_v] = c_cand
                        p_meshes[pid_u] = from_manifold(p_cand)
                        p_meshes[cid_v] = from_manifold(c_cand)
                        joints.append(jrec)
                        ins_map[cid_v] = jrec.insertion_axis
                    elif (
                        float((p_orig ^ c_orig).volume()) < 0.05
                        and (sem_active or (len(p_orig.decompose()) == 1 and len(c_orig.decompose()) == 1))
                    ):
                        # Clean flush seam fallback if curved geometry prevents protruding pin
                        joints.append(
                            JointRecord(
                                joint_id=len(joints),
                                parent_part_id=pid_u,
                                child_part_id=cid_v,
                                joint_type="flush_seam",
                                plane_normal=n_j,
                                plane_offset=float(off_j),
                                insertion_axis=n_j,
                                insertion_depth_mm=0.0,
                                xy_clearance_mm=printer.xy_clearance_mm,
                                z_clearance_mm=printer.z_clearance_mm,
                                anchor_centers_world=jrec.section_center_world and [jrec.section_center_world] or [[0.0, 0.0, float(off_j)]],
                                section_center_world=jrec.section_center_world,
                                hardware_notes="Native seam flush mate (curved boundary guard)",
                                sweep_max_overlap_mm3=0.0,
                                sweep_pass=True,
                            )
                        )
                        ins_map[cid_v] = n_j

            # Closed-loop secondary contact synthesis: bridge opposite pillars along the same parallel insertion axis
            cos_parallel = float(np.cos(np.radians(14.0)))
            dag_adj: Dict[int, set] = {i: set() for i in range(k_n)}
            for j_ex in joints:
                dag_adj.setdefault(j_ex.parent_part_id, set()).add(j_ex.child_part_id)

            def _reaches(src_n: int, dst_n: int) -> bool:
                seen = {src_n}
                stk = [src_n]
                while stk:
                    cur = stk.pop()
                    if cur == dst_n:
                        return True
                    for nxt in dag_adj.get(cur, ()):
                        if nxt not in seen:
                            seen.add(nxt)
                            stk.append(nxt)
                return False

            for r_i in range(len(order)):
                pid_u2 = order[r_i]
                for r_j in range(r_i + 1, len(order)):
                    cid_v = order[r_j]
                    pair_k = (min(pid_u2, cid_v), max(pid_u2, cid_v))
                    if pair_k in primary_pairs:
                        continue
                    m_u2, m_v = p_meshes[pid_u2], p_meshes[cid_v]
                    if not _aabbs_overlap(np.asarray(m_u2.bounds[0]), np.asarray(m_u2.bounds[1]), np.asarray(m_v.bounds[0]), np.asarray(m_v.bounds[1]), pad=3.5):
                        continue
                    pts_u2, _ = trimesh.sample.sample_surface(m_u2, min(1200, max(200, len(m_u2.faces))), seed=41)
                    pts_v2, _ = trimesh.sample.sample_surface(m_v, min(1200, max(200, len(m_v.faces))), seed=43)
                    pts_u2 = np.asarray(pts_u2, dtype=np.float64)
                    pts_v2 = np.asarray(pts_v2, dtype=np.float64)
                    d_sec = float(np.min(cKDTree(pts_u2).query(pts_v2, k=1)[0]))
                    if d_sec > 2.5:
                        continue
                    n_2, off_2, gap_2 = _estimate_native_contact_plane(m_u2, m_v, pts_u2, pts_v2, d_sec)

                    # Orient secondary contact causally so closing-loop supports remain DAG parents before caps
                    ax_u = ins_map.get(pid_u2)
                    ax_v = ins_map.get(cid_v)
                    p_sec, c_sec, n_sec, off_sec = pid_u2, cid_v, n_2, float(off_2)
                    if ax_u is not None and float(np.dot(-n_2, ax_u)) >= cos_parallel:
                        p_sec, c_sec, n_sec, off_sec = cid_v, pid_u2, -n_2, -float(off_2)
                    elif ax_v is not None and float(np.dot(n_2, ax_v)) < -0.25 and not _reaches(pid_u2, cid_v):
                        p_sec, c_sec, n_sec, off_sec = cid_v, pid_u2, -n_2, -float(off_2)

                    if _reaches(c_sec, p_sec):
                        # Swap direction only if reverse does not create a cycle
                        if not _reaches(p_sec, c_sec):
                            p_sec, c_sec, n_sec, off_sec = c_sec, p_sec, -n_sec, -off_sec
                        else:
                            continue

                    prim_ax = ins_map.get(c_sec)
                    if prim_ax is not None and float(np.dot(n_sec, prim_ax)) >= cos_parallel:
                        p_orig, c_orig = p_mans[p_sec], p_mans[c_sec]
                        p_cand, c_cand, jrec2 = synthesize_joint(
                            parent_man=p_orig,
                            child_man=c_orig,
                            plane_normal=prim_ax,
                            plane_offset=off_sec,
                            joint_type=("dowel_keyed" if joint_type == "auto" else joint_type),
                            printer=printer,
                            joint_id=len(joints),
                            parent_part_id=p_sec,
                            child_part_id=c_sec,
                            seam_gap_mm=gap_2,
                        )
                        post_ov = float((p_cand ^ c_cand).volume())
                        ok_single = len(p_cand.decompose()) == 1 and len(c_cand.decompose()) == 1
                        ok_vol = p_cand.volume() >= 0.85 * p_orig.volume() and c_cand.volume() >= 0.85 * c_orig.volume()
                        if (post_ov < 0.05 and jrec2.sweep_pass and ok_single and ok_vol and jrec2.joint_type != "flush_seam"
                                and _joint_preserves_parts(p_sec, c_sec, p_cand, c_cand, prim_ax)):
                            p_mans[p_sec] = p_cand
                            p_mans[c_sec] = c_cand
                            p_meshes[p_sec] = from_manifold(p_cand)
                            p_meshes[c_sec] = from_manifold(c_cand)
                            joints.append(jrec2)
                            dag_adj.setdefault(p_sec, set()).add(c_sec)
                            continue
                    if d_sec <= 0.85:
                        joints.append(
                            JointRecord(
                                joint_id=len(joints),
                                parent_part_id=p_sec,
                                child_part_id=c_sec,
                                joint_type="flush_seam",
                                plane_normal=n_sec,
                                plane_offset=float(off_sec),
                                insertion_axis=(prim_ax if prim_ax is not None else n_sec),
                                insertion_depth_mm=0.0,
                                xy_clearance_mm=printer.xy_clearance_mm,
                                z_clearance_mm=printer.z_clearance_mm,
                                anchor_centers_world=[np.mean(pts_v2, axis=0).tolist()],
                                section_center_world=np.mean(pts_v2, axis=0).tolist(),
                                hardware_notes="Closed-loop secondary parallel mate",
                                sweep_max_overlap_mm3=0.0,
                                sweep_pass=True,
                            )
                        )
                        dag_adj.setdefault(p_sec, set()).add(c_sec)

            if sem_active:
                # Opposing pads cannot both travel through the centre of the headset.
                # Test a shallow lateral slide away from each flush seating plane.
                for joint in joints:
                    child = joint.child_part_id
                    if sem_meta_by_name[p_names[child]].process != "purchased_cushion":
                        continue
                    axis = joint.plane_normal.copy()
                    axis[1] += 6.0 if axis[1] > 0 else -6.0
                    axis /= np.linalg.norm(axis)
                    b0, b1 = p_meshes[child].bounds
                    peak = 0.0
                    for other, obstacle in enumerate(p_mans):
                        if other == child:
                            continue
                        lo, hi = p_meshes[other].bounds
                        travel = ((hi[1] - b0[1]) if axis[1] > 0 else (b1[1] - lo[1])) / abs(axis[1])
                        for dist in np.arange(0.5, travel, 2.0):
                            shift = axis * dist
                            if _aabbs_overlap(b0 + shift, b1 + shift, lo, hi):
                                ov = (p_mans[child].translate(shift.tolist()) ^ obstacle).volume()
                                peak = max(peak, float(ov))
                    joint.insertion_axis = ins_map[child] = axis
                    joint.sweep_max_overlap_mm3 = peak
                    joint.sweep_pass = peak < 0.05
                    joint.hardware_notes = f"Purchased cushion, slide out along {axis.round(3).tolist()}"

            nodes = [
                _WorkNode(
                    man=p_mans[i],
                    role=p_names[i],
                    pref_down=(-ins_map.get(i) if ins_map.get(i) is not None else np.array([0.0, 0.0, -1.0])),
                    parent_idx=parent_map.get(i),
                    ins_axis=ins_map.get(i),
                )
                for i in range(k_n)
            ]
            assembly_mode = "product_semantic_bom" if sem_active and not (auto_split and use_native) else "tripo_native_parts"

    if not nodes and sem_single_part is not None:
        s_name0, s_man0 = sem_single_part
        nodes = [
            _WorkNode(
                man=s_man0,
                role=s_name0,
                pref_down=np.array([0.0, 0.0, -1.0]),
                parent_idx=None,
                ins_axis=None,
            )
        ]
        assembly_mode = "product_semantic_single_part"

    use_curved_v = seam_mode.strip().lower() in ("curved_valley", "auto")
    use_global_curved = False

    # Pass 1B: Geometric split fallback (single-mesh input or <2 valid native parts)
    pending_edges: List[Dict[str, Any]] = []
    if not nodes:
        work_in = mesh
        base_man = to_manifold(work_in)
        if base_man is None:
            raise ValueError("Input mesh must be a valid watertight manifold for assembly decomposition")
        if len(work_in.faces) > 95_000:
            try:
                vs_a, fs_a = fast_simplification.simplify(
                    np.asarray(work_in.vertices, dtype=np.float64),
                    np.asarray(work_in.faces, dtype=np.int64),
                    target_count=70_000,
                    agg=6,
                )
                cand_a = trimesh.Trimesh(vertices=vs_a, faces=fs_a, process=False)
                cand_a.update_faces(cand_a.nondegenerate_faces())
                cand_a.remove_unreferenced_vertices()
                cand_a.merge_vertices()
                man_a = to_manifold(cand_a)
                if man_a is not None and man_a.volume() > 0.90 * base_man.volume():
                    base_man = man_a
                    work_in = from_manifold(base_man)
            except Exception:
                pass
        use_global_curved = _should_use_global_curved_seam(work_in, prim_model, seam_mode)
        use_curved_v = (seam_mode.strip().lower() == "curved_valley") or use_global_curved

        # Separate disconnected structural islands upfront so every part is single-component
        init_comps = sorted([c for c in base_man.decompose() if c.volume() > 1e-1], key=lambda c: -c.volume())
        if len(init_comps) > 1:
            sig_thresh = max(15.0, 0.015 * float(init_comps[0].volume()))
            sig_islands = [c for c in init_comps if float(c.volume()) >= sig_thresh][: max(1, int(max_parts))]
        else:
            sig_islands = init_comps if init_comps else [base_man]

        primary_mesh = from_manifold(sig_islands[0])
        splits = plan_part_splits(
            primary_mesh,
            prim_model=prim_model,
            printer=printer,
            strategy=("functional" if strategy == "native_parts" else strategy),
            joint_type=joint_type,
            max_parts=max(1, int(max_parts) - len(sig_islands) + 1),
            enforce_build_volume=False,
            manual_splits=manual_splits,
            seam_mode=seam_mode,
            will_enforce_build_volume=bool(enforce_build_volume),
        )
        nodes = [
            _WorkNode(
                man=isl,
                role=("main_body" if idx_i == 0 else f"island_{idx_i}"),
                pref_down=np.array([0.0, 0.0, -1.0]),
                parent_idx=None,
                ins_axis=None,
            )
            for idx_i, isl in enumerate(sig_islands)
        ]

    def _manifold_min_dist(man_a: m3d.Manifold, man_b: m3d.Manifold) -> float:
        va = np.asarray(man_a.to_mesh().vert_properties[:, :3], dtype=np.float64)
        vb = np.asarray(man_b.to_mesh().vert_properties[:, :3], dtype=np.float64)
        if len(va) == 0 or len(vb) == 0:
            return 1e9
        if len(va) > 2500:
            va = va[np.linspace(0, len(va) - 1, 2500, dtype=int)]
        if len(vb) > 2500:
            vb = vb[np.linspace(0, len(vb) - 1, 2500, dtype=int)]
        d_ab, _ = cKDTree(va).query(vb, k=1)
        return float(np.percentile(d_ab, 5))

    def _apply_split_to_node(
        idx_n: int,
        normal_in: np.ndarray,
        offset_in: float,
        jtype_in: str,
        tag: str,
        split_spec: Optional[SplitPlane] = None,
    ) -> bool:
        node = nodes[idx_n]
        n = normal_in / max(float(np.linalg.norm(normal_in)), 1e-15)
        m_node = from_manifold(node.man)
        proj = np.asarray(m_node.vertices, dtype=np.float64) @ n
        if float(np.min(proj)) >= offset_in - 8.0 or float(np.max(proj)) <= offset_in + 8.0:
            return False
        is_localized = bool(split_spec is not None and split_spec.local_center_world is not None and split_spec.local_radius_mm is not None)
        used_global_curved = False
        if is_localized and split_spec is not None:
            pos_list, neg_list = split_solid_localized(node.man, split_spec)
        elif (
            split_spec is not None
            and split_spec.global_curved
            and split_spec.valley_harmonics
            and split_spec.valley_r_scale > 1e-3
            and split_spec.valley_w_lim > 1e-3
        ):
            pos_list, neg_list = split_solid_curved_global(
                node.man,
                n,
                offset_in,
                split_spec.valley_harmonics,
                split_spec.valley_center_uv,
                split_spec.valley_r_scale,
                split_spec.valley_w_lim,
            )
            if pos_list and neg_list:
                used_global_curved = True
            else:
                pos_list, neg_list = split_solid_cleanly(node.man, n, offset_in)
        else:
            pos_list, neg_list = split_solid_cleanly(node.man, n, offset_in)
        if not pos_list or not neg_list:
            return False

        # Respect max_parts cap when multi-component cuts produce several children
        if len(nodes) - 1 + len(pos_list) + len(neg_list) > max_parts:
            return False

        if (not is_localized) and len(neg_list) >= 2 and len(pos_list) == 1:
            parent_man = pos_list[0]
            children = neg_list
            p_norm = -n
            child_pref_down = n
            parent_pref_down = None
        elif (not is_localized) and len(neg_list) >= 2 and len(pos_list) >= 2:
            # Multi-loop cut: keep largest half as primary parent and merge or attach remaining halves cleanly
            all_p = [(pm, False) for pm in neg_list] + [(pm, True) for pm in pos_list]
            neg_vol = sum(float(pm.volume()) for pm in neg_list)
            pos_vol = sum(float(pm.volume()) for pm in pos_list)
            if neg_vol >= pos_vol:
                neg_sorted = sorted(neg_list, key=lambda c: -c.volume())
                parent_man = neg_sorted[0]
                children = pos_list
                extra_roots = neg_sorted[1:]
                p_norm = n
                child_pref_down = -n
            else:
                pos_sorted = sorted(pos_list, key=lambda c: -c.volume())
                parent_man = pos_sorted[0]
                children = neg_list
                extra_roots = pos_sorted[1:]
                p_norm = -n
                child_pref_down = n
            parent_pref_down = None
            for ex_m in extra_roots:
                nodes.append(
                    _WorkNode(
                        man=ex_m,
                        role=f"subpart_{tag}_peer",
                        pref_down=node.pref_down,
                        parent_idx=None,
                        ins_axis=None,
                    )
                )
        else:
            parent_man = neg_list[0]
            children = pos_list
            p_norm = n
            child_pref_down = -n
            parent_pref_down = None

        p_offset = offset_in if np.allclose(p_norm, n) else -offset_in
        loc_c = split_spec.local_center_world if (is_localized and split_spec is not None) else None
        loc_r = split_spec.local_radius_mm if (is_localized and split_spec is not None) else None
        is_curved_sp = bool(is_localized and split_spec is not None and split_spec.curved_valley and split_spec.valley_amplitude_mm > 0.1)
        eff_jtype = "dowel_keyed" if (is_curved_sp and jtype_in == "auto") else jtype_in
        eff_gap = float(split_spec.valley_amplitude_mm + 0.45) if (is_curved_sp and split_spec is not None) else 0.0
        if is_curved_sp and split_spec is not None and split_spec.valley_harmonics:
            a0_shift = float(split_spec.valley_harmonics[0])
            p_offset = p_offset + (a0_shift if np.allclose(p_norm, n) else -a0_shift)

        cg_meta = (
            {
                "coeffs": list(split_spec.valley_harmonics),
                "center_uv": tuple(split_spec.valley_center_uv),
                "r_scale": float(split_spec.valley_r_scale),
                "w_lim": float(split_spec.valley_w_lim),
                "orig_n": n.copy(),
                "orig_offset": float(offset_in),
            }
            if (used_global_curved and split_spec is not None and split_spec.valley_harmonics)
            else None
        )

        nodes[idx_n] = _WorkNode(
            man=parent_man,
            role="base_housing" if (tag == "func_0" and idx_n == 0) else node.role,
            pref_down=parent_pref_down if parent_pref_down is not None else node.pref_down,
            parent_idx=node.parent_idx,
            ins_axis=node.ins_axis,
        )
        new_child_ids: List[int] = []
        for c_idx, c_man in enumerate(children):
            new_id = len(nodes)
            new_child_ids.append(new_id)
            nodes.append(
                _WorkNode(
                    man=c_man,
                    role=f"subpart_{tag}_{c_idx}",
                    pref_down=child_pref_down,
                    parent_idx=idx_n,
                    ins_axis=p_norm.copy(),
                )
            )
            pending_edges.append(
                {
                    "parent_id": idx_n,
                    "child_id": new_id,
                    "p_norm": p_norm.copy(),
                    "p_offset": float(p_offset),
                    "eff_jtype": eff_jtype,
                    "eff_gap": float(eff_gap),
                    "loc_c": loc_c,
                    "loc_r": loc_r,
                    "curved_global_meta": cg_meta,
                }
            )

        # Re-route any pre-existing deferred tree edges incident on idx_n to whichever split piece still touches the mate
        cand_holders = [idx_n] + new_child_ids
        for pe in pending_edges[: len(pending_edges) - len(new_child_ids)]:
            if pe["parent_id"] == idx_n:
                other_m = nodes[pe["child_id"]].man
                best_h = min(cand_holders, key=lambda hid: _manifold_min_dist(nodes[hid].man, other_m))
                pe["parent_id"] = best_h
                nodes[pe["child_id"]].parent_idx = best_h
            elif pe["child_id"] == idx_n:
                other_m = nodes[pe["parent_id"]].man
                best_h = min(cand_holders, key=lambda hid: _manifold_min_dist(nodes[hid].man, other_m))
                if best_h != idx_n:
                    # The child piece best_h inherited the upstream parent contact; flip the new internal edge so idx_n attaches to best_h!
                    pe["child_id"] = best_h
                    nodes[best_h].parent_idx = pe["parent_id"]
                    nodes[best_h].ins_axis = pe["p_norm"].copy()
                    for new_pe in pending_edges[len(pending_edges) - len(new_child_ids) :]:
                        if new_pe["parent_id"] == idx_n and new_pe["child_id"] == best_h:
                            new_pe["parent_id"] = best_h
                            new_pe["child_id"] = idx_n
                            new_pe["p_norm"] = -new_pe["p_norm"]
                            new_pe["p_offset"] = -new_pe["p_offset"]
                            nodes[idx_n].parent_idx = best_h
                            nodes[idx_n].ins_axis = new_pe["p_norm"].copy()
                            break
        return True

    for sp_idx, sp in enumerate(splits if assembly_mode == "geometric_split" else []):
        if _apply_split_to_node(0, sp.normal, sp.offset, sp.joint_type, f"func_{sp_idx}", split_spec=sp):
            continue
        for idx_n in range(1, len(nodes)):
            if _apply_split_to_node(idx_n, sp.normal, sp.offset, sp.joint_type, f"func_{sp_idx}", split_spec=sp):
                break

    # Pass 2: targeted recursive build-volume split directly on overflowing nodes (span-reducing branches first)
    if enforce_build_volume and assembly_mode == "geometric_split":
        bed_lim_z = printer.usable_z_mm - 4.0
        for bv_step in range(max_parts * 2):
            if len(nodes) >= max_parts:
                break
            bad_cands: List[Tuple[int, float, int]] = []
            for idx_n, nd in enumerate(nodes):
                m_nd = from_manifold(nd.man)
                _, T_pr_nd, o_aud = optimize_print_orientation(m_nd, printer, preferred_down_normal=nd.pref_down)
                pin_Allowance = 14.0 if nd.parent_idx is not None else 0.0
                ext_pr = np.asarray(o_aud.get("extents_mm", list(m_nd.extents)), dtype=np.float64)
                if nd.ins_axis is not None and float(np.linalg.norm(nd.ins_axis)) > 1e-6:
                    ins_u = np.asarray(nd.ins_axis, dtype=np.float64)
                    ins_u /= float(np.linalg.norm(ins_u))
                    ax_pr = np.abs(T_pr_nd[:3, :3] @ ins_u)
                else:
                    ax_pr = np.array([0.0, 0.0, 1.0], dtype=np.float64)
                ext_with_pin = ext_pr + pin_Allowance * ax_pr
                bed_xy_lim_p = min(printer.bed_x_mm, printer.bed_y_mm) - 4.0
                will_overflow_with_pin = (
                    (not o_aud.get("fits_bed", True))
                    or float(max(ext_with_pin[0], ext_with_pin[1])) > float(bed_xy_lim_p)
                    or float(ext_with_pin[2]) > float(bed_lim_z)
                )
                if will_overflow_with_pin:
                    ext_w = np.asarray(m_nd.extents, dtype=np.float64)
                    ax_i = 2 if (ext_w[2] + pin_Allowance > bed_lim_z and ext_w[2] >= max(ext_w[0], ext_w[1]) * 0.85) else int(np.argmax(ext_w))
                    bad_cands.append((idx_n, float(nd.man.volume()), ax_i))
            if not bad_cands:
                break
            idx_b, t_vol_b, ax_i = max(bad_cands, key=lambda t: t[1])
            t_man_b = nodes[idx_b].man
            t_mesh = from_manifold(t_man_b)
            tb0, tb1 = t_mesh.bounds
            span = float(tb1[ax_i] - tb0[ax_i])
            is_clamshell_half = any(sp.reason == "bilateral_clamshell_symmetry_split" for sp in splits)
            loc_cands = [] if is_clamshell_half else detect_localized_branch_splits(t_mesh, max_branches=3, joint_type=joint_type, curved_valley=use_curved_v)
            applied_loc = False
            for loc_sp in loc_cands:
                p_chk, n_chk = split_solid_localized(t_man_b, loc_sp)
                if p_chk and n_chk:
                    vp = sum(float(x.volume()) for x in p_chk)
                    vn = sum(float(x.volume()) for x in n_chk)
                    new_span = max(float(x.bounding_box()[3 + ax_i] - x.bounding_box()[ax_i]) for x in (p_chk + n_chk))
                    min_frac_br = 0.006 if new_span <= 0.85 * span else 0.04
                    if min(vp, vn) >= min_frac_br * max(t_vol_b, 1e-6) and new_span <= 0.88 * span:
                        if _apply_split_to_node(idx_b, loc_sp.normal, loc_sp.offset, loc_sp.joint_type, f"br{bv_step}", split_spec=loc_sp):
                            applied_loc = True
                            break
            if applied_loc:
                continue
            if span < 35.0:
                break
            norm = np.zeros(3, dtype=np.float64)
            norm[ax_i] = 1.0
            proj_n = np.asarray(t_mesh.vertices, dtype=np.float64) @ norm
            p_lo_n, p_hi_n = float(np.min(proj_n)), float(np.max(proj_n))
            span_n = max(p_hi_n - p_lo_n, 1e-6)
            u_t, v_t, n_t = _orthonormal_frame(norm)
            best_off = 0.5 * (p_lo_n + p_hi_n)
            best_area = -1.0
            for frac in (0.38, 0.44, 0.50, 0.56, 0.62):
                off_c = float(p_lo_n + frac * span_n)
                pls = _slice_polys_2d(t_mesh, off_c * n_t, u_t, v_t, n_t)
                ar = sum(g.area for g in pls)
                if ar > best_area:
                    best_area = ar
                    best_off = off_c
            if use_global_curved and ax_i in (0, 1):
                if int(np.sum(proj_n < best_off)) > int(np.sum(proj_n >= best_off)):
                    norm = -norm
                    best_off = -best_off
                    u_t, v_t, n_t = _orthonormal_frame(norm)
            bv_sp = None
            if use_global_curved and not is_clamshell_half:
                fit_bv = _fit_global_curved_seam_harmonics(t_mesh, best_off * n_t, u_t, v_t, n_t)
                if fit_bv is not None:
                    bv_c, bv_cuv, bv_rs, bv_wl, bv_amp = fit_bv
                    bv_sp = SplitPlane(
                        normal=norm,
                        offset=best_off,
                        reason=f"bv_{bv_step}_curved",
                        joint_type=joint_type,
                        curved_valley=True,
                        valley_harmonics=bv_c,
                        valley_amplitude_mm=bv_amp,
                        global_curved=True,
                        valley_center_uv=bv_cuv,
                        valley_r_scale=bv_rs,
                        valley_w_lim=bv_wl,
                    )
            if not _apply_split_to_node(idx_b, norm, best_off, joint_type, f"bv{bv_step}", split_spec=bv_sp):
                if bv_sp is None or not _apply_split_to_node(idx_b, norm, best_off, joint_type, f"bv{bv_step}"):
                    break

    # Pass 2.5: Synthesize mechanical joints once across the finalized arborescence of clean un-pinned leaf parts
    if assembly_mode == "geometric_split" and pending_edges:
        def _third_party_collision(p_m: m3d.Manifold, c_m: m3d.Manifold, p_idx: int, c_idx: int) -> float:
            pb = p_m.bounding_box()
            cb = c_m.bounding_box()
            pb0, pb1 = np.asarray(pb[:3], dtype=np.float64), np.asarray(pb[3:], dtype=np.float64)
            cb0, cb1 = np.asarray(cb[:3], dtype=np.float64), np.asarray(cb[3:], dtype=np.float64)
            max_3rd = 0.0
            for k_idx, nd_k in enumerate(nodes):
                if k_idx == p_idx or k_idx == c_idx:
                    continue
                kb = nd_k.man.bounding_box()
                kb0, kb1 = np.asarray(kb[:3], dtype=np.float64), np.asarray(kb[3:], dtype=np.float64)
                if _aabbs_overlap(pb0, pb1, kb0, kb1, pad=0.2):
                    max_3rd = max(max_3rd, float((p_m ^ nd_k.man).volume()))
                if _aabbs_overlap(cb0, cb1, kb0, kb1, pad=0.2):
                    max_3rd = max(max_3rd, float((c_m ^ nd_k.man).volume()))
                if max_3rd >= 0.05:
                    break
            return max_3rd

        for pe in pending_edges:
            p_id = int(pe["parent_id"])
            c_id = int(pe["child_id"])
            p_orig = nodes[p_id].man
            c_orig = nodes[c_id].man
            j_try_order = [pe["eff_jtype"]]
            if pe["eff_jtype"] in ("auto", "dowel_keyed") and "rabbet_lip" not in j_try_order:
                j_try_order.append("rabbet_lip")

            committed = False
            last_jrec: Optional[JointRecord] = None
            for jt_cand in j_try_order:
                p_cand, c_cand, jrec = synthesize_joint(
                    parent_man=p_orig,
                    child_man=c_orig,
                    plane_normal=pe["p_norm"],
                    plane_offset=pe["p_offset"],
                    joint_type=jt_cand,
                    printer=printer,
                    joint_id=len(joints),
                    parent_part_id=p_id,
                    child_part_id=c_id,
                    seam_gap_mm=pe["eff_gap"],
                    local_center_world=pe["loc_c"],
                    local_radius_mm=pe["loc_r"],
                    curved_global_meta=pe.get("curved_global_meta"),
                )
                last_jrec = jrec
                post_ov = float((p_cand ^ c_cand).volume())
                ok_single = len(p_cand.decompose()) == 1 and len(c_cand.decompose()) == 1
                ok_vol = p_cand.volume() >= 0.85 * p_orig.volume() and c_cand.volume() >= 0.85 * c_orig.volume()
                if post_ov < 0.05 and jrec.sweep_pass and ok_single and ok_vol:
                    third_ov = _third_party_collision(p_cand, c_cand, p_id, c_id)
                    if third_ov < 0.05:
                        nodes[p_id].man = p_cand
                        nodes[c_id].man = c_cand
                        nodes[c_id].parent_idx = p_id
                        nodes[c_id].ins_axis = jrec.insertion_axis
                        joints.append(jrec)
                        committed = True
                        break

            if not committed:
                c_b0, c_b1 = c_orig.bounding_box()[:3], c_orig.bounding_box()[3:]
                c_cen = (0.5 * (np.asarray(c_b0) + np.asarray(c_b1))).tolist()
                sec_c = (last_jrec.section_center_world if last_jrec is not None else None) or c_cen
                nodes[c_id].parent_idx = p_id
                nodes[c_id].ins_axis = pe["p_norm"]
                joints.append(
                    JointRecord(
                        joint_id=len(joints),
                        parent_part_id=p_id,
                        child_part_id=c_id,
                        joint_type="flush_seam",
                        plane_normal=pe["p_norm"],
                        plane_offset=float(pe["p_offset"]),
                        insertion_axis=pe["p_norm"],
                        insertion_depth_mm=0.0,
                        xy_clearance_mm=printer.xy_clearance_mm,
                        z_clearance_mm=printer.z_clearance_mm,
                        anchor_centers_world=[sec_c],
                        section_center_world=sec_c,
                        hardware_notes="Clean flush mate fallback (zero-collision & zero-deadlock guard)",
                        sweep_max_overlap_mm3=0.0,
                        sweep_pass=True,
                    )
                )

    # Build AssemblyPart objects with optimal print-bed orientation
    parts_dir = out_dir / "parts"
    parts_dir.mkdir(parents=True, exist_ok=True)
    parts: List[AssemblyPart] = []
    print_stls: List[Path] = []

    for pid, node in enumerate(nodes):
        m_assm = from_manifold(node.man)
        m_print, T_pr, o_audit = optimize_print_orientation(
            m_assm,
            printer=printer,
            preferred_down_normal=node.pref_down,
            seat_flat_tol_mm=0.20,
        )
        if sem_active and m_print.euler_number != m_assm.euler_number:
            # A ground trim may open a thin wall or sever a bridge.
            m_print, T_pr, o_audit = optimize_print_orientation(
                m_assm, printer, preferred_down_normal=node.pref_down, seat_flat_tol_mm=0.0,
            )
            sem_notes.append(f"{node.role}: skipped ground trim to preserve part topology")
        pname = f"Part_{pid:02d}_{node.role}"
        p_stl = parts_dir / f"{pname}_print.stl"
        a_stl = parts_dir / f"{pname}_assembled.stl"
        if sem_active:
            _export_production_stl(m_print, p_stl)
            _export_production_stl(m_assm, a_stl)
        else:
            m_print.export(str(p_stl))
            m_assm.export(str(a_stl))
        print_stls.append(p_stl)

        parts.append(
            AssemblyPart(
                part_id=pid,
                name=pname,
                role=node.role,
                mesh_assembled=m_assm,
                mesh_print=m_print,
                manifold_assembled=node.man,
                print_transform=T_pr,
                parent_id=node.parent_idx,
                insertion_axis=node.ins_axis,
                extents_print_mm=[round(float(x), 2) for x in m_print.extents],
                volume_mm3=float(node.man.volume()),
                orientation_audit=o_audit,
            )
        )

    verif = verify_assembly(parts, joints, printer)
    if sem_active and split_for_print and not verif.all_fit_bed:
        sem_notes.append(f"Parts still exceed the print bed after permitted cuts (max_parts={max_parts}).")

    # Export color-coded assembled & exploded GLBs (in meters, Z->Y not forced so viewers match CAD up)
    files: Dict[str, str] = {}
    scene_assm = trimesh.Scene()
    scene_exp = trimesh.Scene()
    diag = max(float(np.linalg.norm(mesh.extents)), 1.0)
    exp_dist = max(0.24 * diag, 25.0)
    off_map = {
        j.child_part_id: j.insertion_axis * (exp_dist * float(max(verif.assembly_stages.get(j.child_part_id, 1), 1)))
        for j in joints
    }

    for idx, p in enumerate(parts):
        col_u8 = [int(round(c * 255)) for c in PART_PALETTE_RGBA[idx % len(PART_PALETTE_RGBA)]]
        ma = p.mesh_assembled.copy()
        ma.apply_scale(0.001)
        ma.visual.face_colors = np.tile(col_u8, (len(ma.faces), 1))
        scene_assm.add_geometry(ma, node_name=p.name, geom_name=p.name)

        me = p.mesh_assembled.copy()
        me.apply_translation(off_map.get(p.part_id, np.zeros(3)))
        me.apply_scale(0.001)
        me.visual.face_colors = np.tile(col_u8, (len(me.faces), 1))
        scene_exp.add_geometry(me, node_name=p.name, geom_name=p.name)

    glb_assm = out_dir / "assembly_assembled.glb"
    glb_exp = out_dir / "assembly_exploded.glb"
    scene_assm.export(str(glb_assm))
    scene_exp.export(str(glb_exp))
    files["assembled_glb"] = str(glb_assm)
    files["exploded_glb"] = str(glb_exp)

    # Export Multi-Solid Named STEP Assembly via CadQuery with adaptive triangle budget per joint density
    if export_step:
        step_path = out_dir / "assembly_cad.step"
        asm = cq.Assembly(name=stem)
        for idx, p in enumerate(parts):
            inc_joints = sum(1 for j in joints if j.parent_part_id == p.part_id or j.child_part_id == p.part_id)
            sol = _mesh_to_ocp_solid(
                p.mesh_assembled, max_tris=min(5500, 2200 + 500 * inc_joints), preserve_voids=sem_active
            )
            if sem_active and sol is None:
                raise ValueError(f"Could not export production part {p.name} as a valid STEP solid")
            if sol is not None:
                c = PART_PALETTE_RGBA[idx % len(PART_PALETTE_RGBA)]
                asm.add(cq.Shape(sol), name=p.name, color=cq.Color(c[0], c[1], c[2], 1.0))
        if len(asm.children) > 0:
            asm.export(str(step_path), exportType="STEP")
            files["step"] = str(step_path)

            # Round-trip STEP audit
            reader = STEPControl_Reader()
            if reader.ReadFile(str(step_path)) == 1:
                reader.TransferRoots()
                sh = reader.OneShape()
                verif.step_valid = bool(BRepCheck_Analyzer(sh).IsValid())
                s_cnt = 0
                e = TopExp_Explorer(sh, TopAbs_SOLID)
                while e.More():
                    s_cnt += 1
                    e.Next()
                verif.step_solids = s_cnt
                if sem_active and s_cnt != len(parts):
                    verif.step_valid = False
        else:
            verif.step_valid = False
            verif.step_solids = 0

    # Tolerance Coupon matching primary joint
    if generate_coupon and joints:
        j0 = max(joints, key=lambda j: j.insertion_depth_mm)
        coup_meta = generate_tolerance_coupon(
            out_dir / "tolerance_coupon.stl",
            joint_type=j0.joint_type,
            base_clearance_mm=j0.xy_clearance_mm,
        )
        files["tolerance_coupon_stl"] = coup_meta["coupon_stl"]

    # Slice print-oriented STLs via Bambu Studio CLI if all parts fit bed
    slicer_audit: Dict[str, Any] = {"slice_ok": False, "reason": "skipped"}
    if run_slicer and verif.all_fit_bed:
        max_oh = max((float(p.orientation_audit.get("after_overhang_pct", 0.0)) for p in parts), default=0.0)
        slicer_audit = slice_with_bambu_studio(
            print_stls,
            out_dir / "assembly_print_plate.gcode.3mf",
            printer=printer,
            material=material,
            overhang_pct=max_oh,
            bed_contact_ratio=0.10,
        )
        if slicer_audit.get("slice_ok"):
            files["gcode_3mf"] = str(slicer_audit["gcode_3mf"])
    elif run_slicer and not verif.all_fit_bed:
        slicer_audit = {"slice_ok": False, "reason": "part_exceeds_single_printer_bed"}

    # Visual QA Sheet
    qa_png = _render_assembly_qa(parts, joints, printer, out_dir / "assembly_qa.png", assembly_stages=verif.assembly_stages)
    files["assembly_qa_png"] = str(qa_png)

    # Recommend smallest compatible Bambu printer that fits all parts cleanly without forced bed chopping
    recommended_printer = "split_for_print_required"
    for cand_name in ("bambu_a1_mini", "bambu_x1c"):
        prof_c = get_printer_profile(cand_name)
        fits = verif.all_fit_bed if cand_name == printer.name else all(
            _fits_print_bed(p.mesh_assembled, prof_c, nodes[p.part_id].pref_down) for p in parts
        )
        if fits:
            recommended_printer = cand_name
            break

    # BOM & Assembly Guide
    def _sem_part_lookup(p_role: str, p_full: str) -> Any:
        if p_role in sem_meta_by_name:
            return sem_meta_by_name[p_role]
        stripped = p_full
        if stripped.startswith("Part_") and len(stripped) > 8 and stripped[7] == "_":
            stripped = stripped[8:]
        return sem_meta_by_name.get(stripped)

    processes_map: Dict[str, str] = {}
    bom_parts: List[Dict[str, Any]] = []
    for p in parts:
        sp_meta = _sem_part_lookup(p.role, p.name)
        proc_str = sp_meta.process if sp_meta is not None else "additive_or_generic"
        mat_str = sp_meta.material if sp_meta is not None else material.name
        td_elig = bool(sp_meta.track_d_eligible) if sp_meta is not None else True
        processes_map[p.role] = proc_str
        bom_parts.append(
            {
                "part_id": p.part_id,
                "name": p.name,
                "role": p.role,
                "process": proc_str,
                "material_spec": mat_str,
                "track_d_eligible": td_elig,
                "parent_id": p.parent_id,
                "install_stage": int(verif.assembly_stages.get(p.part_id, 0)),
                "volume_cm3": round(p.volume_mm3 / 1000.0, 2),
                "est_mass_g": round((p.volume_mm3 / 1000.0) * material.density_g_cm3, 2),
                "extents_print_mm": p.extents_print_mm,
                "fits_bed": bool(p.orientation_audit.get("fits_bed", False)),
                "overhang_pct": round(float(p.orientation_audit.get("after_overhang_pct", 0.0)), 1),
            }
        )

    bom = {
        "product": stem,
        "product_type": norm_ptype or "generic",
        "split_intent": norm_intent,
        "semantic_fallback": sem_fallback,
        **({"auto_plan": sem_res.auto_plan} if sem_active and auto_split else {}),
        "semantic_notes": sem_notes,
        "split_volume_delta_mm3": sem_res.volume_delta_mm3 if sem_active else None,
        "processes": processes_map,
        "recommended_printer": recommended_printer,
        "assembly_mode": assembly_mode,
        "printer": printer.display_name,
        "material": material.name,
        "parts_count": len(parts),
        "joints_count": len(joints),
        "parts": bom_parts,
        "joints": [
            {
                "joint_id": j.joint_id,
                "parent_part_id": j.parent_part_id,
                "child_part_id": j.child_part_id,
                "joint_type": j.joint_type,
                "insertion_depth_mm": round(j.insertion_depth_mm, 2),
                "xy_clearance_mm": j.xy_clearance_mm,
                "z_clearance_mm": j.z_clearance_mm,
                "sweep_max_overlap_mm3": round(j.sweep_max_overlap_mm3, 5),
                "sweep_pass": j.sweep_pass,
                "hardware_notes": j.hardware_notes,
            }
            for j in joints
        ],
        "verification": {
            "all_watertight": verif.all_watertight,
            "all_single_component": verif.all_single_component,
            "max_collision_mm3": verif.max_collision_mm3,
            "collision_free": verif.collision_free,
            "all_sweeps_pass": verif.all_sweeps_pass,
            "all_fit_bed": verif.all_fit_bed,
            "deadlock_free_sequence": verif.deadlock_free_sequence,
            "assembly_order": verif.assembly_order,
            "assembly_stages": verif.assembly_stages,
            "step_valid": verif.step_valid,
            "step_solids": verif.step_solids,
        },
        "slicer_audit": slicer_audit,
    }
    bom_p = out_dir / "assembly_bom.json"
    bom_p.write_text(json.dumps(bom, indent=2, ensure_ascii=False), encoding="utf-8")
    files["bom_json"] = str(bom_p)

    guide_lines = [
        f"# Assembly & Manufacturing Guide (`{stem}`)",
        "",
        f"- **Product Type / Split Intent**: `{bom['product_type']}` / `{bom['split_intent']}` (**Recommended Printer**: `{recommended_printer}`)",
        f"- **Assembly Mode**: `{assembly_mode}`",
        f"- **Target Hardware / Material**: `{printer.display_name}` / `{material.name}`",
        f"- **Parts**: `{len(parts)}` | **Mechanical Joints**: `{len(joints)}`",
        f"- **Formal Verification**: Watertight=`{verif.all_watertight}`, Single-Island=`{verif.all_single_component}`, Collision=`{verif.max_collision_mm3:.5f} mm³` (`pass={verif.collision_free}`), Insertion Sweep=`{verif.all_sweeps_pass}`, Deadlock-Free Sequence=`{verif.deadlock_free_sequence}` (`order={verif.assembly_order}`), Bed Fit=`{verif.all_fit_bed}`, STEP Solids=`{verif.step_solids}` (valid=`{verif.step_valid}`)",
        "",
        "## Bill of Materials (BOM)",
        "",
        "| ID | Part Name | Est Mass (g PLA/eq) | Print Envelope (mm) | Bed Fit | Overhang % |",
        "| --- | --- | ---: | --- | :---: | ---: |",
    ]
    for b in bom["parts"]:
        guide_lines.append(
            f"| {b['part_id']} | `{b['name']}` | {b['est_mass_g']} | `{b['extents_print_mm']}` | `{b['fits_bed']}` | {b['overhang_pct']}% |"
        )
    guide_lines.extend(["", "## Assembly Sequence & Hardware", ""])
    for j in bom["joints"]:
        guide_lines.append(
            f"- **Step {j['joint_id'] + 1}**: Mate `Part_{j['child_part_id']:02d}` onto `Part_{j['parent_part_id']:02d}` via **`{j['joint_type']}`** ({j['hardware_notes']}, sweep overlap `{j['sweep_max_overlap_mm3']} mm³`)."
        )
    if slicer_audit.get("slice_ok"):
        guide_lines.append(
            f"\n- **{printer.display_name} G-code**: `{slicer_audit['n_plates']}` plate(s), `{slicer_audit['layer_count']}` layers, `{slicer_audit['estimated_print_time_s']/60.0:.1f} min`, `{slicer_audit['estimated_filament_g']:.2f} g`, outside_bed=`{slicer_audit['outside_bed']}`."
        )
    guide_p = out_dir / "assembly_guide.md"
    guide_p.write_text("\n".join(guide_lines) + "\n", encoding="utf-8")
    files["guide_md"] = str(guide_p)

    return AssemblyResult(
        parts=parts,
        joints=joints,
        verification=verif,
        slicer_audit=slicer_audit,
        files=files,
        bom=bom,
    )
