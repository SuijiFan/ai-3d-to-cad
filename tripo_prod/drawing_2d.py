"""Capability #6A: Automated ISO/JIS A3 2D engineering drawings (PDF + SVG + DXF + PNG) with HLR, Section A-A, Detail B & GD&T."""

from __future__ import annotations

from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import ezdxf
from ezdxf.enums import TextEntityAlignment
import fast_simplification
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
import numpy as np
from OCP.BRepAdaptor import BRepAdaptor_Curve
from OCP.GCPnts import GCPnts_UniformDeflection
from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt
from OCP.HLRAlgo import HLRAlgo_Projector
from OCP.HLRBRep import HLRBRep_Algo, HLRBRep_HLRToShape
from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS
from shapely.geometry import LineString, MultiLineString, Polygon
import trimesh

from . import __version__
from .assembly import _slice_polys_2d
from .draft_mold import DraftAudit
from .mold_profiles import InjectionMaterial


def _view_basis(view_dir: Tuple[float, float, float], up_hint: Tuple[float, float, float]) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    v = np.asarray(view_dir, dtype=np.float64)
    v /= max(float(np.linalg.norm(v)), 1e-12)
    up = np.asarray(up_hint, dtype=np.float64)
    up /= max(float(np.linalg.norm(up)), 1e-12)
    u = np.cross(up, v)
    if np.linalg.norm(u) < 1e-6:
        up = np.array([0.0, 1.0, 0.0], dtype=np.float64)
        u = np.cross(up, v)
    u /= max(float(np.linalg.norm(u)), 1e-12)
    w = np.cross(v, u)
    w /= max(float(np.linalg.norm(w)), 1e-12)
    return u, w, v


def _sample_ocp_compound_2d(comp: Any, deflect_mm: float = 0.25) -> List[np.ndarray]:
    if comp is None or comp.IsNull():
        return []
    polylines: List[np.ndarray] = []
    exp = TopExp_Explorer(comp, TopAbs_EDGE)
    while exp.More():
        edge = TopoDS.Edge_s(exp.Current())
        try:
            crv = BRepAdaptor_Curve(edge)
            algo = GCPnts_UniformDeflection(crv, deflect_mm)
            if algo.IsDone() and algo.NbPoints() >= 2:
                pts = []
                for k in range(1, algo.NbPoints() + 1):
                    p = algo.Value(k)
                    pts.append([float(p.X()), float(p.Y())])
                polylines.append(np.asarray(pts, dtype=np.float64))
        except Exception:
            pass
        exp.Next()
    return polylines


def project_shape_2d(
    mesh: trimesh.Trimesh,
    view_dir: Tuple[float, float, float],
    up_hint: Tuple[float, float, float],
    crease_deg: float = 34.0,
    ocp_shape: Optional[Any] = None,
) -> Dict[str, Any]:
    """Extract clean visible & hidden 2D projection polylines (using exact OCCT HLR when available)."""
    u, w, v = _view_basis(view_dir, up_hint)
    diag = max(float(np.linalg.norm(mesh.extents)), 1.0)

    # Path A: Exact OpenCascade HLR when shape is clean analytical B-Rep (<= 400 faces)
    if ocp_shape is not None:
        nf = 0
        fe = TopExp_Explorer(ocp_shape, TopAbs_FACE)
        while fe.More():
            nf += 1
            fe.Next()
            if nf > 400:
                break
        if 1 <= nf <= 400:
            try:
                ax2 = gp_Ax2(
                    gp_Pnt(0.0, 0.0, 0.0),
                    gp_Dir(float(v[0]), float(v[1]), float(v[2])),
                    gp_Dir(float(u[0]), float(u[1]), float(u[2])),
                )
                hlr = HLRBRep_Algo()
                hlr.Add(ocp_shape)
                hlr.Projector(HLRAlgo_Projector(ax2))
                hlr.Update()
                hlr.Hide()
                to_sh = HLRBRep_HLRToShape(hlr)
                defl = max(0.10, 0.002 * diag)
                vis = _sample_ocp_compound_2d(to_sh.VCompound(), defl) + _sample_ocp_compound_2d(to_sh.OutLineVCompound(), defl)
                hid = _sample_ocp_compound_2d(to_sh.HCompound(), defl) + _sample_ocp_compound_2d(to_sh.OutLineHCompound(), defl)
                if vis:
                    return {"visible": vis, "hidden": hid, "method": "ocp_hlr"}
            except Exception:
                pass

    # Path B: True Silhouette + Crease Edge extraction + Ray Visibility Culling on decimated mesh (<=20k tris)
    work_mesh = mesh
    if len(work_mesh.faces) > 20000:
        try:
            vs, fs = fast_simplification.simplify(
                np.asarray(work_mesh.vertices, dtype=np.float64),
                np.asarray(work_mesh.faces, dtype=np.int64),
                target_count=20000,
                agg=4,
            )
            cand = trimesh.Trimesh(vertices=vs, faces=fs, process=False)
            cand.merge_vertices()
            cand.fix_normals()
            if len(cand.faces) > 100:
                work_mesh = cand
        except Exception:
            work_mesh = mesh

    adj = np.asarray(work_mesh.face_adjacency, dtype=np.int64)
    edges = np.asarray(work_mesh.face_adjacency_edges, dtype=np.int64)
    fn = np.asarray(work_mesh.face_normals, dtype=np.float64)
    verts = np.asarray(work_mesh.vertices, dtype=np.float64)

    d0 = fn[adj[:, 0]] @ v
    d1 = fn[adj[:, 1]] @ v
    sil_mask = ((d0 * d1) <= 0.0) & ((np.abs(d0) > 1e-5) | (np.abs(d1) > 1e-5))

    dot_adj = np.clip(np.sum(fn[adj[:, 0]] * fn[adj[:, 1]], axis=1), -1.0, 1.0)
    crease_mask = (dot_adj < np.cos(np.radians(crease_deg))) & ((d0 > -0.15) | (d1 > -0.15) | sil_mask)

    keep_mask = sil_mask | crease_mask
    sel_edges = edges[keep_mask]
    sel_sil = sil_mask[keep_mask]
    sel_dot = dot_adj[keep_mask]
    if len(sel_edges) == 0:
        return {"visible": [], "hidden": [], "method": "mesh_edges"}

    p0 = verts[sel_edges[:, 0]]
    p1 = verts[sel_edges[:, 1]]
    x0 = p0 @ u
    y0 = p0 @ w
    x1 = p1 @ u
    y1 = p1 @ w
    len2d = np.hypot(x1 - x0, y1 - y0)
    min_seg = max(0.35, 0.0035 * diag)
    keep_len = len2d >= min_seg
    sel_edges = sel_edges[keep_len]
    sel_sil = sel_sil[keep_len]
    sel_dot = sel_dot[keep_len]
    p0, p1 = p0[keep_len], p1[keep_len]
    x0, y0, x1, y1 = x0[keep_len], y0[keep_len], x1[keep_len], y1[keep_len]
    len2d = len2d[keep_len]

    if len(sel_edges) == 0:
        return {"visible": [], "hidden": [], "method": "mesh_edges"}

    mids = 0.5 * (p0 + p1) + max(0.35, 0.0028 * diag) * v[None, :]
    dirs = np.tile(v, (len(mids), 1))
    try:
        occ = work_mesh.ray.intersects_any(ray_origins=mids, ray_directions=dirs)
    except Exception:
        occ = np.zeros(len(mids), dtype=bool)

    vis_lines = [np.array([[x0[i], y0[i]], [x1[i], y1[i]]], dtype=np.float64) for i in np.flatnonzero(~occ)]
    cos_hid = float(np.cos(np.radians(48.0)))
    min_hid_len = max(2.2, 0.018 * diag)
    hid_lines = [
        np.array([[x0[i], y0[i]], [x1[i], y1[i]]], dtype=np.float64)
        for i in np.flatnonzero(occ)
        if (sel_sil[i] or sel_dot[i] < cos_hid) and len2d[i] >= min_hid_len
    ]
    return {"visible": vis_lines, "hidden": hid_lines, "method": "mesh_silhouette_crease"}


def extract_section_view_2d(
    mesh: trimesh.Trimesh,
    plane_origin: np.ndarray,
    plane_normal: np.ndarray,
    u_dir: np.ndarray,
    v_dir: np.ndarray,
) -> List[Polygon]:
    """Extract true closed 2D cross-section polygons (with interior holes) in (u_dir, v_dir) plane."""
    return _slice_polys_2d(mesh, plane_origin, u_dir, v_dir, plane_normal)


def _hatch_lines_in_polygons(polys: List[Polygon], pitch_mm: float = 2.2) -> List[np.ndarray]:
    """Generate clean 45-degree CAD section hatch segments clipped strictly inside solid polygons."""
    if not polys:
        return []
    minx = min(p.bounds[0] for p in polys)
    miny = min(p.bounds[1] for p in polys)
    maxx = max(p.bounds[2] for p in polys)
    maxy = max(p.bounds[3] for p in polys)

    c_min = (minx + miny) - 2.0
    c_max = (maxx + maxy) + 2.0
    lines_out: List[np.ndarray] = []
    for c in np.arange(c_min, c_max, max(0.8, float(pitch_mm))):
        seg = LineString([(minx - 2.0, c - (minx - 2.0)), (maxx + 2.0, c - (maxx + 2.0))])
        for pl in polys:
            inter = pl.intersection(seg)
            if inter.is_empty:
                continue
            if isinstance(inter, LineString):
                lines_out.append(np.asarray(inter.coords, dtype=np.float64))
            elif isinstance(inter, MultiLineString):
                for g in inter.geoms:
                    if g.length > 0.25:
                        lines_out.append(np.asarray(g.coords, dtype=np.float64))
            elif hasattr(inter, "geoms"):
                for g in inter.geoms:
                    if isinstance(g, LineString) and g.length > 0.25:
                        lines_out.append(np.asarray(g.coords, dtype=np.float64))
    return lines_out


def _find_wall_probe_segment(polys: List[Polygon], wall_mm: float) -> Optional[Tuple[float, float, float]]:
    """Find a clean solid exterior wall interval (u_left, u_right, v_probe) on Section A-A near nominal wall thickness."""
    if not polys:
        return None
    main_p = max(polys, key=lambda p: p.area)
    all_minx = min(p.bounds[0] for p in polys)
    all_maxx = max(p.bounds[2] for p in polys)
    span_u = max(all_maxx - all_minx, 1e-6)
    minx, miny, maxx, maxy = main_p.bounds
    h = maxy - miny
    best = None
    best_score = 1e9
    for frac in (0.45, 0.55, 0.35, 0.65, 0.25, 0.75):
        vy = miny + frac * h
        scan = LineString([(all_minx - 2.0, vy), (all_maxx + 2.0, vy)])
        inter = main_p.intersection(scan)
        segs: List[LineString] = []
        if isinstance(inter, LineString):
            segs = [inter]
        elif hasattr(inter, "geoms"):
            segs = [g for g in inter.geoms if isinstance(g, LineString)]
        for sg in segs:
            xs = [float(sg.coords[0][0]), float(sg.coords[-1][0])]
            xa, xb = min(xs), max(xs)
            w = xb - xa
            if 0.45 * wall_mm <= w <= 2.4 * wall_mm:
                # Strongly prefer rightmost exterior wall so leader exits cleanly outside Section A-A
                inward_pen = 0.0 if xb >= (all_maxx - 0.22 * span_u) else 5.0 + 0.1 * (all_maxx - xb)
                score = abs(w - wall_mm) + inward_pen
                if score < best_score:
                    best_score = score
                    best = (xa, xb, float(vy))
    return best


def _choose_standard_scale(ext_x: float, ext_y: float, ext_z: float, max_box_w: float = 82.0, max_box_h: float = 68.0) -> float:
    req = max(ext_x / max_box_w, ext_y / max_box_w, ext_z / max_box_h, ext_y / max_box_h, 1e-6)
    for sc in (2.0, 1.0, 0.5, 0.4, 0.25, 0.2, 0.1, 0.05):
        if 1.0 / sc >= req * 0.99:
            return sc
    return round(1.0 / max(req, 1.0), 3)


def _format_scale(scale: float) -> str:
    if abs(scale - 1.0) < 1e-6:
        return "1:1"
    if scale > 1.0:
        return f"{int(round(scale))}:1"
    return f"1:{int(round(1.0 / scale))}"


class _SheetCollector:
    """Simultaneously records vector geometry in exact ISO A3 paper mm (0..420 x 0..297) for Matplotlib + ezdxf."""

    def __init__(self) -> None:
        self.lines: Dict[str, List[Tuple[float, float, float, float]]] = {
            "BORDER": [],
            "VISIBLE": [],
            "HIDDEN": [],
            "CENTER": [],
            "SECTION_HATCH": [],
            "DIMENSIONS": [],
            "GDT_NOTES": [],
            "TITLEBLOCK": [],
        }
        self.texts: List[Dict[str, Any]] = []
        self.hatch_polys_fill: List[np.ndarray] = []

    def add_line(self, layer: str, x0: float, y0: float, x1: float, y1: float) -> None:
        self.lines[layer].append((float(x0), float(y0), float(x1), float(y1)))

    def add_polyline(self, layer: str, pts: np.ndarray, closed: bool = False) -> None:
        if len(pts) < 2:
            return
        for k in range(len(pts) - 1):
            self.add_line(layer, pts[k, 0], pts[k, 1], pts[k + 1, 0], pts[k + 1, 1])
        if closed:
            self.add_line(layer, pts[-1, 0], pts[-1, 1], pts[0, 0], pts[0, 1])

    def add_rect(self, layer: str, x0: float, y0: float, w: float, h: float) -> None:
        pts = np.array([[x0, y0], [x0 + w, y0], [x0 + w, y0 + h], [x0, y0 + h]])
        self.add_polyline(layer, pts, closed=True)

    def add_circle(self, layer: str, cx: float, cy: float, r: float, n: int = 24) -> None:
        ang = np.linspace(0, 2 * np.pi, n, endpoint=False)
        pts = np.column_stack([cx + r * np.cos(ang), cy + r * np.sin(ang)])
        self.add_polyline(layer, pts, closed=True)

    def add_crosshair(self, cx: float, cy: float, r: float = 2.0) -> None:
        self.add_line("CENTER", cx - r * 1.4, cy, cx + r * 1.4, cy)
        self.add_line("CENTER", cx, cy - r * 1.4, cx, cy + r * 1.4)
        self.add_circle("CENTER", cx, cy, r)

    def add_text(
        self,
        layer: str,
        x: float,
        y: float,
        text: str,
        size_mm: float = 2.6,
        ha: str = "center",
        va: str = "center",
        bold: bool = False,
        rot_deg: float = 0.0,
    ) -> None:
        self.texts.append(
            {
                "layer": layer,
                "x": float(x),
                "y": float(y),
                "text": str(text),
                "size_mm": float(size_mm),
                "ha": ha,
                "va": va,
                "bold": bold,
                "rot_deg": float(rot_deg),
            }
        )

    def add_dim_h(self, x0: float, x1: float, y_feat: float, y_dim: float, label: str, text_above: bool = True) -> None:
        xa, xb = (x0, x1) if x0 <= x1 else (x1, x0)
        dy_sign = 1.0 if y_dim >= y_feat else -1.0
        self.add_line("DIMENSIONS", xa, y_feat + 1.0 * dy_sign, xa, y_dim + 2.0 * dy_sign)
        self.add_line("DIMENSIONS", xb, y_feat + 1.0 * dy_sign, xb, y_dim + 2.0 * dy_sign)
        self.add_line("DIMENSIONS", xa, y_dim, xb, y_dim)
        for x_tip, d in ((xa, 1.0), (xb, -1.0)):
            self.add_line("DIMENSIONS", x_tip, y_dim, x_tip + 2.0 * d, y_dim + 0.65)
            self.add_line("DIMENSIONS", x_tip, y_dim, x_tip + 2.0 * d, y_dim - 0.65)
        ty = y_dim + 1.6 if text_above else y_dim - 1.6
        va = "bottom" if text_above else "top"
        self.add_text("DIMENSIONS", 0.5 * (xa + xb), ty, label, size_mm=2.4, ha="center", va=va, bold=True)

    def add_dim_v(self, x_feat: float, x_dim: float, y0: float, y1: float, label: str) -> None:
        ya, yb = (y0, y1) if y0 <= y1 else (y1, y0)
        dx_sign = 1.0 if x_dim >= x_feat else -1.0
        self.add_line("DIMENSIONS", x_feat + 1.0 * dx_sign, ya, x_dim + 2.0 * dx_sign, ya)
        self.add_line("DIMENSIONS", x_feat + 1.0 * dx_sign, yb, x_dim + 2.0 * dx_sign, yb)
        self.add_line("DIMENSIONS", x_dim, ya, x_dim, yb)
        for y_tip, d in ((ya, 1.0), (yb, -1.0)):
            self.add_line("DIMENSIONS", x_dim, y_tip, x_dim + 0.65, y_tip + 2.0 * d)
            self.add_line("DIMENSIONS", x_dim, y_tip, x_dim - 0.65, y_tip + 2.0 * d)
        tx = x_dim - 2.0 if dx_sign < 0 else x_dim + 2.0
        ha = "right" if dx_sign < 0 else "left"
        self.add_text("DIMENSIONS", tx, 0.5 * (ya + yb), label, size_mm=2.4, ha=ha, va="center", bold=True, rot_deg=90.0)

    def add_projection_symbol(self, cx: float, cy: float, third_angle: bool) -> None:
        """Draw standard ISO 128 / JIS B 0001 projection cone + concentric rings symbol centered near (cx, cy)."""
        # Concentric circles at left (third_angle) or right (first_angle), truncated cone on the opposite side
        r_big, r_sm = 3.6, 1.8
        trap_w = 6.2
        if third_angle:
            cc_x = cx - 4.8
            tr_x0, tr_x1 = cx + 1.0, cx + 1.0 + trap_w
            w_l, w_r = r_sm, r_big
        else:
            cc_x = cx + 4.8
            tr_x0, tr_x1 = cx - 1.0 - trap_w, cx - 1.0
            w_l, w_r = r_big, r_sm

        self.add_circle("TITLEBLOCK", cc_x, cy, r_big, n=28)
        self.add_circle("TITLEBLOCK", cc_x, cy, r_sm, n=24)
        self.add_polyline(
            "TITLEBLOCK",
            np.array([[tr_x0, cy - w_l], [tr_x1, cy - w_r], [tr_x1, cy + w_r], [tr_x0, cy + w_l]]),
            closed=True,
        )
        # Centerlines
        x_lo = min(cc_x - r_big, tr_x0) - 1.5
        x_hi = max(cc_x + r_big, tr_x1) + 1.5
        self.add_line("CENTER", x_lo, cy, x_hi, cy)
        self.add_line("CENTER", cc_x, cy - r_big - 1.5, cc_x, cy + r_big + 1.5)


def _draw_detail_b_lip_groove(
    sheet: _SheetCollector,
    wall_mm: float,
    lip_height_mm: float = 1.2,
    xy_clr_mm: float = 0.15,
    z_clr_mm: float = 0.25,
    reveal_style: str = "v_groove",
) -> None:
    """Render enlarged 5:1 Parametric Lip-Groove & Reveal Mating Section in box [156, 14] -> [238, 78]."""
    bx, by, bw, bh = 156.0, 14.0, 82.0, 64.0
    sheet.add_rect("TITLEBLOCK", bx, by, bw, bh)
    sheet.add_line("TITLEBLOCK", bx, by + bh - 7.5, bx + bw, by + bh - 7.5)
    sheet.add_text("TITLEBLOCK", bx + 3.0, by + bh - 3.8, "DETAIL B - LIP SCHEMATIC (NTS)", size_mm=2.25, ha="left", bold=True)

    # Local detail scale mapped nicely inside [bx+8..bx+bw-8, by+6..by+bh-11]
    sc = 6.8
    w = max(1.2, float(wall_mm))
    hl = min(float(lip_height_mm), 0.56 * w)
    ox, oy = bx + 38.0, by + 29.0  # (dr=0 outer surface at ox, dz=0 parting line at oy)

    def _p(dr: float, dz: float) -> List[float]:
        return [ox + dr * sc, oy + dz * sc]

    r_step = -0.56 * w
    # Reveal cutout depth near outer parting line
    rev = reveal_style.strip().lower()
    rev_d = min(0.5, 0.30 * w) if rev in ("v_groove", "u_groove") else (min(0.35, 0.25 * w) if rev == "step_offset" else 0.0)

    # Lower housing cross-section with male tongue projecting upward on inner wall
    lo_pts = [
        _p(-w, -2.8),
        _p(0.0, -2.8),
        _p(0.0, -0.25 if rev_d > 0 else 0.0),
    ]
    if rev in ("v_groove", "u_groove") and rev_d > 0:
        lo_pts.append(_p(-rev_d, 0.0))
    else:
        lo_pts.append(_p(0.0, 0.0))
    lo_pts.extend(
        [
            _p(r_step, 0.0),
            _p(r_step - 0.06, hl),
            _p(-0.91 * w, hl),
            _p(-w, 0.0),
        ]
    )
    lo_arr = np.asarray(lo_pts, dtype=np.float64)
    sheet.add_polyline("VISIBLE", lo_arr, closed=True)

    # Upper housing cross-section with recessed female pocket (+xy_clr & +z_clr clearances)
    up_pts = [
        _p(-w, 2.8),
        _p(0.0, 2.8),
        _p(0.0, 0.25 if rev in ("v_groove", "u_groove") else (0.9 if rev == "step_offset" else 0.0)),
    ]
    if rev in ("v_groove", "u_groove") and rev_d > 0:
        up_pts.append(_p(-rev_d, 0.0))
    elif rev == "step_offset" and rev_d > 0:
        up_pts.extend([_p(-rev_d, 0.9), _p(-rev_d, 0.0)])
    else:
        up_pts.append(_p(0.0, 0.0))
    up_pts.extend(
        [
            _p(r_step + xy_clr_mm, 0.0),
            _p(r_step + xy_clr_mm - 0.05, hl + z_clr_mm),
            _p(-0.96 * w, hl + z_clr_mm),
            _p(-w, hl + z_clr_mm + 0.5),
        ]
    )
    up_arr = np.asarray(up_pts, dtype=np.float64)
    sheet.add_polyline("VISIBLE", up_arr, closed=True)

    # Hatch polygons lightly
    try:
        for seg in _hatch_lines_in_polygons([Polygon(lo_arr), Polygon(up_arr)], pitch_mm=2.2):
            sheet.add_polyline("SECTION_HATCH", seg, closed=False)
    except Exception:
        pass

    # Datum parting seam center line & dimension callouts
    sheet.add_line("CENTER", ox - w * sc - 5.0, oy, ox + 5.0, oy)
    sheet.add_dim_h(ox - w * sc, ox, oy - 2.8 * sc, oy - 3.6 * sc, f"t={w:.2f}", text_above=False)
    # Gap & lip callout leaders
    p_gap_x, p_gap_y = _p(r_step + 0.5 * xy_clr_mm, 0.5 * hl)
    sheet.add_line("DIMENSIONS", p_gap_x, p_gap_y, bx + bw - 26.0, by + 23.0)
    sheet.add_line("DIMENSIONS", bx + bw - 26.0, by + 23.0, bx + bw - 2.5, by + 23.0)
    sheet.add_text("DIMENSIONS", bx + bw - 3.0, by + 24.5, f"RAD CLR {xy_clr_mm:.2f}", size_mm=2.0, ha="right", bold=True)

    p_top_x, p_top_y = _p(r_step - 0.3, hl + 0.5 * z_clr_mm)
    sheet.add_line("DIMENSIONS", p_top_x, p_top_y, bx + bw - 26.0, by + 39.5)
    sheet.add_line("DIMENSIONS", bx + bw - 26.0, by + 39.5, bx + bw - 2.5, by + 39.5)
    sheet.add_text("DIMENSIONS", bx + bw - 3.0, by + 41.0, f"LIP H={hl:.2f} / CLR {z_clr_mm:.2f}", size_mm=2.0, ha="right", bold=True)
    if rev_d > 0:
        sheet.add_text("GDT_NOTES", bx + bw - 3.0, by + 11.0, f"REVEAL: {rev.upper()}", size_mm=1.9, ha="right")


def generate_engineering_drawing(
    mesh: trimesh.Trimesh,
    out_prefix: Path,
    part_name: str,
    part_number: str,
    material: InjectionMaterial,
    wall_mm: float,
    draft_audit: Optional[DraftAudit] = None,
    ctq_features: Optional[Dict[str, Any]] = None,
    ocp_shape: Optional[Any] = None,
    dfm_summary: Optional[Dict[str, Any]] = None,
    projection_angle: str = "third_angle",
) -> Dict[str, Any]:
    """Generate an A3 supplier review drawing in PDF, SVG, DXF and PNG."""
    out_prefix.parent.mkdir(parents=True, exist_ok=True)
    sheet = _SheetCollector()
    third_angle = projection_angle.strip().lower().startswith("third")
    single_part = (dfm_summary or {}).get("parting_mode") == "single_part_mold_analysis"
    reference_only = (dfm_summary or {}).get("reference_only", False)

    # 1. Sheet frame (A3 Landscape: 420 x 297 mm)
    sheet.add_rect("BORDER", 0.0, 0.0, 420.0, 297.0)
    sheet.add_rect("BORDER", 10.0, 10.0, 400.0, 277.0)
    for k in range(1, 8):
        xt = 10.0 + k * (400.0 / 8.0)
        sheet.add_line("BORDER", xt, 10.0, xt, 13.0)
        sheet.add_line("BORDER", xt, 284.0, xt, 287.0)
    for k, lbl in enumerate("ABCDEF"):
        yt = 287.0 - (k + 0.5) * (277.0 / 6.0)
        sheet.add_text("BORDER", 6.5, yt, lbl, size_mm=2.4)
        sheet.add_text("BORDER", 413.5, yt, lbl, size_mm=2.4)
    for k in range(8):
        xt = 10.0 + (k + 0.5) * (400.0 / 8.0)
        sheet.add_text("BORDER", xt, 290.5, str(k + 1), size_mm=2.4)
        sheet.add_text("BORDER", xt, 6.5, str(k + 1), size_mm=2.4)

    proj_mesh_cache: List[Optional[trimesh.Trimesh]] = [None]

    def _get_proj_mesh() -> trimesh.Trimesh:
        if proj_mesh_cache[0] is not None:
            return proj_mesh_cache[0]
        if len(mesh.faces) > 20000:
            try:
                vs, fs = fast_simplification.simplify(
                    np.asarray(mesh.vertices, dtype=np.float64),
                    np.asarray(mesh.faces, dtype=np.int64),
                    target_count=20000,
                    agg=4,
                )
                cand_m = trimesh.Trimesh(vertices=vs, faces=fs, process=False)
                cand_m.merge_vertices()
                cand_m.fix_normals()
                if len(cand_m.faces) > 100:
                    proj_mesh_cache[0] = cand_m
                    return cand_m
            except Exception:
                pass
        proj_mesh_cache[0] = mesh
        return mesh

    bmin, bmax = mesh.bounds
    ext_x, ext_y, ext_z = [float(x) for x in mesh.extents]
    cx, cy, cz = [float(0.5 * (bmin[i] + bmax[i])) for i in range(3)]
    scale = _choose_standard_scale(ext_x, ext_y, ext_z, max_box_w=82.0, max_box_h=66.0)
    scale_str = _format_scale(scale)

    def _map_view_lines(proj: Dict[str, Any], center_sheet: Tuple[float, float]) -> Tuple[float, float, float, float, float, float]:
        all_pts = [p for lst in (proj["visible"], proj["hidden"]) for p in lst if len(p) > 0]
        if not all_pts:
            return center_sheet[0] - 10, center_sheet[0] + 10, center_sheet[1] - 10, center_sheet[1] + 10, 0.0, 0.0
        cat = np.vstack(all_pts)
        umin, vmin = np.min(cat, axis=0)
        umax, vmax = np.max(cat, axis=0)
        uc = 0.5 * (umin + umax)
        vc = 0.5 * (vmin + vmax)
        sx0, sy0 = center_sheet

        for pl in proj["visible"]:
            m = np.column_stack([sx0 + (pl[:, 0] - uc) * scale, sy0 + (pl[:, 1] - vc) * scale])
            sheet.add_polyline("VISIBLE", m, closed=False)
        for pl in proj["hidden"]:
            m = np.column_stack([sx0 + (pl[:, 0] - uc) * scale, sy0 + (pl[:, 1] - vc) * scale])
            sheet.add_polyline("HIDDEN", m, closed=False)
        return (
            sx0 + (umin - uc) * scale,
            sx0 + (umax - uc) * scale,
            sy0 + (vmin - vc) * scale,
            sy0 + (vmax - vc) * scale,
            uc,
            vc,
        )

    # 2. Compute Front View (Elevation) & Top View (Plan) with OCCT HLR + extent guard
    ocp_shape_eff = ocp_shape
    pm_init = mesh if ocp_shape_eff is not None else _get_proj_mesh()
    front_proj = project_shape_2d(pm_init, view_dir=(0.0, -1.0, 0.0), up_hint=(0.0, 0.0, 1.0), ocp_shape=ocp_shape_eff)
    if front_proj.get("method") == "ocp_hlr" and front_proj["visible"]:
        cat_chk = np.vstack(front_proj["visible"])
        u_span = float(np.max(cat_chk[:, 0]) - np.min(cat_chk[:, 0]))
        v_span = float(np.max(cat_chk[:, 1]) - np.min(cat_chk[:, 1]))
        if abs(v_span - ext_z) > 0.15 * max(ext_z, 1.0) or abs(u_span - ext_x) > 0.15 * max(ext_x, 1.0):
            ocp_shape_eff = None
            front_proj = project_shape_2d(_get_proj_mesh(), view_dir=(0.0, -1.0, 0.0), up_hint=(0.0, 0.0, 1.0), ocp_shape=None)

    pm_use = mesh if ocp_shape_eff is not None else _get_proj_mesh()
    top_proj = project_shape_2d(pm_use, view_dir=(0.0, 0.0, 1.0), up_hint=(0.0, 1.0, 0.0), ocp_shape=ocp_shape_eff)
    if top_proj.get("method") == "ocp_hlr" and top_proj["visible"]:
        cat_t = np.vstack(top_proj["visible"])
        if abs(float(np.ptp(cat_t[:, 0])) - ext_x) > 0.15 * max(ext_x, 1.0) or abs(float(np.ptp(cat_t[:, 1])) - ext_y) > 0.15 * max(ext_y, 1.0):
            top_proj = project_shape_2d(_get_proj_mesh(), view_dir=(0.0, 0.0, 1.0), up_hint=(0.0, 1.0, 0.0), ocp_shape=None)

    # Third-Angle (JIS/ASME): Top View above (84, 213), Front View below (84, 96)
    # First-Angle (ISO/GB): Front View above (84, 213), Top View below (84, 96)
    front_center = (84.0, 96.0) if third_angle else (84.0, 213.0)
    top_center = (84.0, 213.0) if third_angle else (84.0, 96.0)
    front_title_y = 152.0 if third_angle else 280.5
    top_title_y = 280.5 if third_angle else 152.0

    # Place Front View (Elevation)
    fx0, fx1, fy0, fy1, fuc, fvc = _map_view_lines(front_proj, front_center)
    sheet.add_line("CENTER", front_center[0], fy0 - 5.0, front_center[0], fy1 + 5.0)
    sheet.add_text("GDT_NOTES", front_center[0], front_title_y, f"FRONT VIEW (ELEVATION)  SCALE {scale_str}", size_mm=2.9, bold=True)
    sheet.add_dim_h(fx0, fx1, fy1, fy1 + 7.5, f"{ext_x:.2f} ±0.15", text_above=True)
    sheet.add_dim_v(fx0, fx0 - 8.5, fy0, fy1, f"{ext_z:.2f} ±0.15")

    # Datum A (bottom seating plane) & Datum B (X-symmetry plane)
    sheet.add_line("GDT_NOTES", fx0, fy0, fx1 + 14.0, fy0)
    sheet.add_polyline("GDT_NOTES", np.array([[fx1 + 9.0, fy0], [fx1 + 7.5, fy0 - 3.0], [fx1 + 10.5, fy0 - 3.0]]), closed=True)
    sheet.add_rect("GDT_NOTES", fx1 + 6.5, fy0 - 8.5, 5.0, 5.5)
    sheet.add_text("GDT_NOTES", fx1 + 9.0, fy0 - 5.8, "A", size_mm=2.6, bold=True)
    sheet.add_rect("GDT_NOTES", fx1 + 12.0, fy0 - 8.5, 16.0, 5.5)
    sheet.add_text("GDT_NOTES", fx1 + 20.0, fy0 - 5.8, "FLAT 0.15", size_mm=2.0, bold=True)
    sheet.add_rect("GDT_NOTES", front_center[0] - 2.5, fy1 + 12.5, 5.0, 5.0)
    sheet.add_text("GDT_NOTES", front_center[0], fy1 + 15.0, "B", size_mm=2.5, bold=True)

    # Port Z location dimension on Front View (from Datum A bottom face)
    ports_cut = (ctq_features or {}).get("ports_cut", [])
    side_ports = [p for p in ports_cut if abs(float((p.get("normal") or [0, 0, 1])[2])) < 0.7]
    if side_ports:
        sp0 = side_ports[0]
        pcen = sp0.get("center_mm", [cx, cy, cz])
        sx_p = front_center[0] + (float(pcen[0]) - fuc) * scale
        sy_p = front_center[1] + (float(pcen[2]) - fvc) * scale
        if fy0 + 2.0 < sy_p < fy1 - 2.0:
            sheet.add_crosshair(sx_p, sy_p, r=1.8)
            z_rel = float(pcen[2]) - float(bmin[2])
            lead_y = max(sy_p + 7.0, fy0 + 9.5)
            sheet.add_line("DIMENSIONS", sx_p, sy_p, fx1 + 6.0, lead_y)
            sheet.add_line("DIMENSIONS", fx1 + 6.0, lead_y, fx1 + 34.0, lead_y)
            sheet.add_text(
                "DIMENSIONS",
                fx1 + 6.5,
                lead_y + 1.3,
                f"{sp0.get('name', 'PORT').upper()[:10]} Z={z_rel:.2f} ±0.15",
                size_mm=2.0,
                ha="left",
                va="bottom",
                bold=True,
            )

    # Place Top View (Plan)
    tx0, tx1, ty0, ty1, tuc, tvc = _map_view_lines(top_proj, top_center)
    sheet.add_line("CENTER", top_center[0], ty0 - 5.0, top_center[0], ty1 + 5.0)
    sheet.add_line("CENTER", tx0 - 6.0, top_center[1], tx1 + 6.0, top_center[1])
    sheet.add_text("GDT_NOTES", tx0 - 8.5, top_center[1] + 2.2, "A", size_mm=2.9, bold=True)
    sheet.add_text("GDT_NOTES", tx1 + 8.5, top_center[1] + 2.2, "A", size_mm=2.9, bold=True)
    sheet.add_text("GDT_NOTES", top_center[0], top_title_y, f"TOP VIEW (PLAN - DATUM B/C)  SCALE {scale_str}", size_mm=2.9, bold=True)
    sheet.add_dim_h(tx0, tx1, ty0, ty0 - 7.5, f"{ext_x:.2f} ±0.15", text_above=False)
    sheet.add_dim_v(tx0, tx0 - 8.5, ty0, ty1, f"{ext_y:.2f} ±0.15")

    # All Screw Boss & PCB Standoff Centerlines + Pitch Dimensions on Top View
    boss_xy = (ctq_features or {}).get("boss_xy_locations", [])
    standoff_locs = (ctq_features or {}).get("standoff_locations", [])
    screw_sz = (ctq_features or {}).get("screw_size", "M2.5")

    if boss_xy:
        mapped_b = []
        for bx, by in boss_xy:
            sx_b = top_center[0] + (float(bx) - tuc) * scale
            sy_b = top_center[1] + (float(by) - tvc) * scale
            sheet.add_crosshair(sx_b, sy_b, r=1.9)
            mapped_b.append((float(bx), float(by), sx_b, sy_b))
        # Callout leader on rightmost boss
        r_b = max(mapped_b, key=lambda p: p[2])
        sheet.add_line("GDT_NOTES", r_b[2], r_b[3], tx1 + 4.5, ty1 + 3.5)
        sheet.add_line("GDT_NOTES", tx1 + 4.5, ty1 + 3.5, tx1 + 31.0, ty1 + 3.5)
        sheet.add_text("GDT_NOTES", tx1 + 17.5, ty1 + 5.7, f"{len(boss_xy)}x {screw_sz} BOSS", size_mm=2.1, bold=True)
        sheet.add_text("GDT_NOTES", tx1 + 17.5, ty1 + 1.5, "POS 0.20 | A | B | C", size_mm=1.85)
        if len(mapped_b) >= 2:
            pitch_x = max(p[0] for p in mapped_b) - min(p[0] for p in mapped_b)
            pitch_y = max(p[1] for p in mapped_b) - min(p[1] for p in mapped_b)
            sx_l, sx_r = min(p[2] for p in mapped_b), max(p[2] for p in mapped_b)
            sy_b0, sy_t0 = min(p[3] for p in mapped_b), max(p[3] for p in mapped_b)
            if pitch_x > 10.0:
                sheet.add_dim_h(sx_l, sx_r, ty1, ty1 + 7.5, f"BOSS PITCH {pitch_x:.2f}", text_above=True)
            if pitch_y > 10.0:
                sheet.add_dim_v(tx1, tx1 + 8.5, sy_b0, sy_t0, f"PITCH {pitch_y:.2f}")

    if standoff_locs:
        mapped_s = []
        for st in standoff_locs:
            sx0_w, sy0_w = st["xy"]
            sx_s = top_center[0] + (float(sx0_w) - tuc) * scale
            sy_s = top_center[1] + (float(sy0_w) - tvc) * scale
            sheet.add_crosshair(sx_s, sy_s, r=1.4)
            mapped_s.append((float(sx0_w), float(sy0_w), sx_s, sy_s))
        if not boss_xy and mapped_s:
            r_s = max(mapped_s, key=lambda p: p[2])
            sheet.add_line("GDT_NOTES", r_s[2], r_s[3], tx1 + 4.5, ty1 + 3.5)
            sheet.add_line("GDT_NOTES", tx1 + 4.5, ty1 + 3.5, tx1 + 31.0, ty1 + 3.5)
            sheet.add_text("GDT_NOTES", tx1 + 17.5, ty1 + 5.7, f"{len(standoff_locs)}x PCB STANDOFF", size_mm=2.1, bold=True)
            if len(mapped_s) >= 2:
                sp_x = max(p[0] for p in mapped_s) - min(p[0] for p in mapped_s)
                if sp_x > 10.0:
                    sheet.add_dim_h(min(p[2] for p in mapped_s), max(p[2] for p in mapped_s), ty1, ty1 + 7.5, f"PCB PITCH {sp_x:.2f}", text_above=True)

    # 4. True Cross-Section View A-A at (216, 213) with TRUE local wall thickness leader
    sec_origin = np.array([cx, cy, cz], dtype=np.float64)
    sec_polys = extract_section_view_2d(
        mesh,
        plane_origin=sec_origin,
        plane_normal=np.array([0.0, -1.0, 0.0]),
        u_dir=np.array([1.0, 0.0, 0.0]),
        v_dir=np.array([0.0, 0.0, 1.0]),
    )
    section_title = "SECTION A-A"
    sheet.add_text("GDT_NOTES", 216.0, 280.5, section_title, size_mm=2.9, bold=True)
    if sec_polys:
        all_sb = np.vstack([np.array([[p.bounds[0], p.bounds[1]], [p.bounds[2], p.bounds[3]]]) for p in sec_polys])
        sumin, svmin = np.min(all_sb, axis=0)
        sumax, svmax = np.max(all_sb, axis=0)
        suc, svc = 0.5 * (sumin + sumax), 0.5 * (svmin + svmax)

        def _sec_map(arr: np.ndarray) -> np.ndarray:
            return np.column_stack([216.0 + (arr[:, 0] - suc) * scale, 213.0 + (arr[:, 1] - svc) * scale])

        for sp in sec_polys:
            ext_m = _sec_map(np.asarray(sp.exterior.coords, dtype=np.float64))
            sheet.add_polyline("VISIBLE", ext_m, closed=False)
            sheet.hatch_polys_fill.append(ext_m)
            for h_ring in sp.interiors:
                hm = _sec_map(np.asarray(h_ring.coords, dtype=np.float64))
                sheet.add_polyline("VISIBLE", hm, closed=False)

        hatch_segs = _hatch_lines_in_polygons(sec_polys, pitch_mm=max(0.95, 1.25 / max(scale, 0.2)))
        for seg in hatch_segs:
            sheet.add_polyline("SECTION_HATCH", _sec_map(seg), closed=False)

        sx0_v, sx1_v = 216.0 + (sumin - suc) * scale, 216.0 + (sumax - suc) * scale
        sy0_v, sy1_v = 213.0 + (svmin - svc) * scale, 213.0 + (svmax - svc) * scale
        # Fix: bottom dimension shows true cross-section width, NEVER wall thickness!
        sheet.add_dim_h(sx0_v, sx1_v, sy0_v, sy0_v - 7.5, f"SEC W={(sumax - sumin):.2f} ±0.15", text_above=False)

        # True local wall thickness leader pointed directly at wall span
        w_probe = None if reference_only else _find_wall_probe_segment(sec_polys, wall_mm=wall_mm)
        if w_probe is not None:
            wu0, wu1, wv = w_probe
            xw0 = 216.0 + (wu0 - suc) * scale
            xw1 = 216.0 + (wu1 - suc) * scale
            yw = 213.0 + (wv - svc) * scale
            # Opposing wall thickness arrows + leader extending cleanly past Section A-A right edge
            x_lead_r = max(xw1 + 11.0, sx1_v + 6.5)
            sheet.add_line("DIMENSIONS", xw0 - 3.5, yw, xw0, yw)
            sheet.add_line("DIMENSIONS", xw0, yw, xw0 - 1.6, yw + 0.5)
            sheet.add_line("DIMENSIONS", xw0, yw, xw0 - 1.6, yw - 0.5)
            sheet.add_line("DIMENSIONS", xw1, yw, x_lead_r, yw)
            sheet.add_line("DIMENSIONS", xw1, yw, xw1 + 1.6, yw + 0.5)
            sheet.add_line("DIMENSIONS", xw1, yw, xw1 + 1.6, yw - 0.5)
            sheet.add_text("DIMENSIONS", x_lead_r + 1.0, yw + 0.8, f"X WALL t={wu1 - wu0:.2f} REF", size_mm=2.2, ha="left", va="bottom", bold=True)
        elif not reference_only:
            sheet.add_text("DIMENSIONS", 216.0, sy0_v - 13.0, f"NOMINAL WALL t={wall_mm:.2f} mm", size_mm=2.3, bold=True)

        if not reference_only:
            sheet.add_text("GDT_NOTES", 216.0, sy1_v + 5.5, f"RIB <= {material.max_rib_wall_ratio * wall_mm:.2f} mm | DRAFT >= {material.min_draft_deg:.1f} deg", size_mm=2.2, bold=True)
    elif not reference_only:
        sheet.add_text("GDT_NOTES", 216.0, 213.0, f"NOMINAL WALL t={wall_mm:.2f} mm", size_mm=2.8, bold=True)

    # 5. Isometric View at (348, 213)
    iso_dir = (0.577, -0.577, 0.577)
    iso_proj = project_shape_2d(pm_use, view_dir=iso_dir, up_hint=(0.0, 0.0, 1.0), ocp_shape=ocp_shape_eff)
    _map_view_lines(iso_proj, (348.0, 213.0))
    sheet.add_text("GDT_NOTES", 348.0, 280.5, "ISOMETRIC VIEW (REFERENCE)", size_mm=2.9, bold=True)

    # 6. GD&T / CTQ Inspection Table & Mold Specification [156, 86] -> [404, 152]
    tx_tbl, ty_tbl, tw_tbl, th_tbl = 156.0, 86.0, 248.0, 65.0
    sheet.add_rect("TITLEBLOCK", tx_tbl, ty_tbl, tw_tbl, th_tbl)
    sheet.add_line("TITLEBLOCK", tx_tbl, ty_tbl + th_tbl - 8.0, tx_tbl + tw_tbl, ty_tbl + th_tbl - 8.0)
    heading = "GEOMETRY AND DRAFT / REFERENCE ONLY" if reference_only else "CRITICAL-TO-QUALITY (CTQ) / GD&T & MOLD DFM SPECIFICATION"
    sheet.add_text("TITLEBLOCK", tx_tbl + 4.0, ty_tbl + th_tbl - 4.0, heading, size_mm=2.5, ha="left", bold=True)
    sheet.add_text("TITLEBLOCK", tx_tbl + tw_tbl - 4.0, ty_tbl + th_tbl - 4.0,
                   "SUPPLIER REVIEW ONLY / TOLERANCES UNAPPROVED", size_mm=2.4, ha="right", bold=True)

    # Single parts stay in product coordinates. Housing views use the aligned mold frame.
    axis = "XYZ"[np.argmax(np.abs(draft_audit.pull_axis))] if single_part and draft_audit is not None else "Z"
    pull = f"+{axis} / -{axis}"
    tonnage = (dfm_summary or {}).get("clamping_tonnage_t")
    clamp_txt = f" | CLAMP >= {tonnage:.1f} TON" if tonnage is not None else ""
    envelope = f"1. ENVELOPE: {ext_x:.2f} x {ext_y:.2f} x {ext_z:.2f} mm"
    specs_lines = [
        envelope,
        f"2. ANALYSIS AXIS: {pull}",
        f"3. DRAFT REFERENCE: {material.min_draft_deg:.1f} deg",
        "4. MATERIAL AND PROCESS: SEE PRODUCTION BOM",
    ] if reference_only else [
        f"{envelope} (ISO 2768-mK) | SHRINKAGE COMP: {material.shrinkage_pct:.2f}%",
        f"2. NOMINAL WALL THICKNESS: {wall_mm:.2f} ±0.10 mm | MAX RIB THICKNESS: <= {material.max_rib_wall_ratio * wall_mm:.2f} mm (<= 60% WALL)",
        f"3. MOLD PULL AXIS: {pull} | MIN DRAFT: >= {material.min_draft_deg:.1f} deg (TEXTURED >= {material.textured_draft_deg:.1f} deg){clamp_txt}",
        f"4. SURFACE FINISH: {material.default_surface_finish} (A-SURFACE COSMETIC) | SPI C-2 (B-SIDE INTERNAL)",
    ]
    if draft_audit is not None and not reference_only:
        specs_lines.append(
            f"5. DRAFT AUDIT: OK_CAV={draft_audit.cavity_ok_pct:.1f}% OK_CORE={draft_audit.core_ok_pct:.1f}% ZERO={draft_audit.zero_draft_pct:.1f}% UNDERCUT={draft_audit.undercut_pct:.1f}% ({len(draft_audit.sliders)} SLIDERS)"
        )
    if dfm_summary and not single_part:
        p_mode = dfm_summary.get("parting_mode", "silhouette")
        rev = dfm_summary.get("reveal_style", "v_groove")
        lip_ok = dfm_summary.get("lip_groove_applied")
        lip_txt = " | LIP-GROOVE=ON" if lip_ok else ""
        snap_m = dfm_summary.get("snap_strain_pct")
        snap_txt = ""
        if snap_m is not None:
            comparison = "<=" if snap_m <= material.allowable_strain_pct else ">"
            snap_txt = f" | SNAP STRAIN={snap_m:.2f}% {comparison} {material.allowable_strain_pct:.1f}%"
        specs_lines.append(f"6. PARTING/JOINERY: {p_mode.upper()} | REVEAL={rev.upper()}{lip_txt}{snap_txt}")

    for idx_l, txt_l in enumerate(specs_lines[:6]):
        sheet.add_text("GDT_NOTES", tx_tbl + 4.0, ty_tbl + th_tbl - 13.5 - idx_l * 8.2, txt_l, size_mm=2.15, ha="left")

    # 7. Enlarged Detail B (5:1) Lip-and-Groove & Reveal Mating Section [156, 14] -> [238, 78]
    if not single_part and (dfm_summary or {}).get("lip_groove_applied"):
        _draw_detail_b_lip_groove(
            sheet,
            wall_mm=wall_mm,
            lip_height_mm=float((dfm_summary or {}).get("lip_height_mm", 1.2)),
            xy_clr_mm=float((dfm_summary or {}).get("lip_xy_clearance_mm", 0.15)),
            z_clr_mm=float((dfm_summary or {}).get("lip_z_clearance_mm", 0.25)),
            reveal_style=str((dfm_summary or {}).get("reveal_style", "v_groove")),
        )

    # 8. ISO 7200 Title Block [245, 14] -> [404, 78]
    tbx, tby, tbw, tbh = 245.0, 14.0, 159.0, 64.0
    sheet.add_rect("TITLEBLOCK", tbx, tby, tbw, tbh)
    sheet.add_line("TITLEBLOCK", tbx, tby + 20.0, tbx + tbw, tby + 20.0)
    sheet.add_line("TITLEBLOCK", tbx, tby + 42.0, tbx + tbw, tby + 42.0)
    sheet.add_line("TITLEBLOCK", tbx + 85.0, tby, tbx + 85.0, tby + 42.0)
    sheet.add_text("TITLEBLOCK", tbx + 4.0, tby + 56.0, f"PART: {part_name}", size_mm=3.1, ha="left", bold=True)
    sheet.add_text("TITLEBLOCK", tbx + 4.0, tby + 48.0, f"DWG NO: {part_number}", size_mm=2.7, ha="left", bold=True)
    mat_label = "SEE BOM" if reference_only else f"{material.name} ({material.density_g_cm3:.2f} g/cm3)"
    finish = "UNSPECIFIED" if reference_only else material.default_surface_finish
    sheet.add_text("TITLEBLOCK", tbx + 4.0, tby + 34.0, f"MATL: {mat_label}", size_mm=2.25, ha="left")
    sheet.add_text("TITLEBLOCK", tbx + 4.0, tby + 26.0, f"FINISH: {finish}", size_mm=2.15, ha="left")
    sheet.add_text("TITLEBLOCK", tbx + 89.0, tby + 34.0, f"SCALE: {scale_str}", size_mm=2.35, ha="left", bold=True)
    sheet.add_text("TITLEBLOCK", tbx + 89.0, tby + 26.0, "UNITS: MILLIMETERS", size_mm=2.15, ha="left")
    tol = "TBD" if reference_only else material.general_tolerance_std
    sheet.add_text("TITLEBLOCK", tbx + 4.0, tby + 13.5, f"GEN TOL: {tol}", size_mm=2.1, ha="left")
    proj_lbl = "PROJECTION: THIRD ANGLE (JIS/ASME)" if third_angle else "PROJECTION: ISO FIRST ANGLE"
    sheet.add_text("TITLEBLOCK", tbx + 4.0, tby + 5.5, proj_lbl, size_mm=1.95, ha="left")
    sheet.add_projection_symbol(tbx + 71.0, tby + 10.0, third_angle=third_angle)
    sheet.add_text("TITLEBLOCK", tbx + 89.0, tby + 13.5, f"SYSTEM: ai-3d-to-cad v{__version__}", size_mm=2.15, ha="left")
    sheet.add_text("TITLEBLOCK", tbx + 89.0, tby + 5.5, "SHEET: 1 OF 1 (A3)", size_mm=2.15, ha="left")

    # 9. Export DXF via ezdxf
    dxf_path = out_prefix.with_suffix(".dxf")
    doc = ezdxf.new("R2010")
    doc.units = ezdxf.units.MM
    msp = doc.modelspace()
    layer_colors = {
        "BORDER": 7,
        "VISIBLE": 7,
        "HIDDEN": 8,
        "CENTER": 1,
        "SECTION_HATCH": 3,
        "DIMENSIONS": 4,
        "GDT_NOTES": 5,
        "TITLEBLOCK": 7,
    }
    for lname, col in layer_colors.items():
        if lname not in doc.layers:
            doc.layers.add(lname, color=col)
    for lname, segs in sheet.lines.items():
        for x0, y0, x1, y1 in segs:
            msp.add_line((x0, y0), (x1, y1), dxfattribs={"layer": lname})
    for t in sheet.texts:
        align = TextEntityAlignment.LEFT if t["ha"] == "left" else (TextEntityAlignment.RIGHT if t["ha"] == "right" else TextEntityAlignment.CENTER)
        msp.add_text(
            t["text"],
            height=t["size_mm"],
            rotation=t["rot_deg"],
            dxfattribs={"layer": t["layer"]},
        ).set_placement((t["x"], t["y"]), align=align)
    doc.saveas(str(dxf_path))

    # 10. Render Vector PDF + SVG + PNG Preview
    pdf_path = out_prefix.with_suffix(".pdf")
    svg_path = out_prefix.with_suffix(".svg")
    png_path = out_prefix.parent / f"{out_prefix.name}_preview.png"

    fig = plt.figure(figsize=(420.0 / 25.4, 297.0 / 25.4), dpi=180, facecolor="#FFFFFF")
    ax = fig.add_axes([0.0, 0.0, 1.0, 1.0], facecolor="#FFFFFF")
    ax.set_xlim(0.0, 420.0)
    ax.set_ylim(0.0, 297.0)
    ax.set_aspect("equal", adjustable="box")
    ax.axis("off")

    styles = {
        "BORDER": {"color": "#0F172A", "linewidth": 1.1, "linestyle": "-"},
        "VISIBLE": {"color": "#0F172A", "linewidth": 1.25, "linestyle": "-"},
        "HIDDEN": {"color": "#64748B", "linewidth": 0.55, "linestyle": (0, (4, 3))},
        "CENTER": {"color": "#DC2626", "linewidth": 0.65, "linestyle": (0, (6, 2, 1.5, 2))},
        "SECTION_HATCH": {"color": "#059669", "linewidth": 0.55, "linestyle": "-"},
        "DIMENSIONS": {"color": "#1D4ED8", "linewidth": 0.75, "linestyle": "-"},
        "GDT_NOTES": {"color": "#0F172A", "linewidth": 0.85, "linestyle": "-"},
        "TITLEBLOCK": {"color": "#0F172A", "linewidth": 1.0, "linestyle": "-"},
    }
    for lname, segs in sheet.lines.items():
        if segs:
            lc = LineCollection([[(x0, y0), (x1, y1)] for x0, y0, x1, y1 in segs], **styles[lname])
            ax.add_collection(lc)

    for t in sheet.texts:
        col = "#1D4ED8" if t["layer"] == "DIMENSIONS" else "#0F172A"
        ax.text(
            t["x"],
            t["y"],
            t["text"],
            fontsize=t["size_mm"] * 2.55,
            fontweight="bold" if t["bold"] else "normal",
            ha=t["ha"],
            va=t["va"],
            rotation=t["rot_deg"],
            color=col,
            family="DejaVu Sans",
        )

    fig.savefig(str(pdf_path), format="pdf")
    fig.savefig(str(svg_path), format="svg")
    fig.savefig(str(png_path), dpi=180)
    plt.close(fig)

    return {
        "pdf": str(pdf_path),
        "svg": str(svg_path),
        "dxf": str(dxf_path),
        "preview_png": str(png_path),
        "scale": scale_str,
        "projection_angle": "third_angle" if third_angle else "first_angle",
        "projection_method": front_proj.get("method", "mesh_silhouette_crease"),
        "review_only": True,
        "section_source": "mesh",
        "visible_segments": len(sheet.lines["VISIBLE"]),
        "hatch_segments": len(sheet.lines["SECTION_HATCH"]),
    }
