"""Capability #6B: Parametric CadQuery / Hybrid DFM script export for editable factory CAD reconstruction."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import cadquery as cq
import numpy as np
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common, BRepAlgoAPI_Cut
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeWire
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepPrimAPI import BRepPrimAPI_MakeRevol
from OCP.GeomAbs import GeomAbs_C2
from OCP.GeomAPI import GeomAPI_PointsToBSpline
from OCP.gp import gp_Ax1, gp_Dir, gp_Pnt
from OCP.ShapeFix import ShapeFix_Face, ShapeFix_Solid
from OCP.TColgp import TColgp_Array1OfPnt
from OCP.TopAbs import TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS
import trimesh

from .mold_profiles import InjectionMaterial, SCREW_BOSS_TABLE
from .packaging import PackagingSpec
from .parting_line import PartingSurface
from .primitives import PrimitiveModel


def extract_revolved_profile_rz(mesh: trimesh.Trimesh, n_slices: int = 36) -> Optional[List[Tuple[float, float]]]:
    """Return sorted (r, z) outer meridian samples if `mesh` is axisymmetric around its XY center."""
    if len(mesh.faces) < 32:
        return None
    bmin, bmax = mesh.bounds
    ext = np.maximum(mesh.extents, 1e-6)
    diag = float(np.linalg.norm(ext))
    h = float(bmax[2] - bmin[2])
    if h < 0.25 * diag or abs(ext[0] - ext[1]) > 0.08 * max(ext[0], ext[1]):
        return None

    cx = 0.5 * float(bmin[0] + bmax[0])
    cy = 0.5 * float(bmin[1] + bmax[1])
    pts, _ = trimesh.sample.sample_surface(mesh, 16000, seed=5)
    z0, z1 = float(bmin[2]), float(bmax[2])

    z_edges = np.linspace(z0 + 0.01 * h, z1 - 0.01 * h, n_slices + 1)
    zs: List[float] = []
    rs: List[float] = []
    stds: List[float] = []
    weights: List[int] = []

    for k in range(n_slices):
        m = (pts[:, 2] >= z_edges[k]) & (pts[:, 2] < z_edges[k + 1])
        cnt = int(np.sum(m))
        if cnt < 16:
            continue
        pk = pts[m]
        dx = pk[:, 0] - cx
        dy = pk[:, 1] - cy
        r = np.hypot(dx, dy)
        ang = np.sort(np.arctan2(dy, dx))
        gaps = np.diff(np.concatenate([ang, [ang[0] + 2.0 * np.pi]]))
        if float(np.max(gaps)) > np.radians(65.0):
            return None
        zs.append(0.5 * float(z_edges[k] + z_edges[k + 1]))
        rs.append(float(np.median(r)))
        stds.append(float(np.std(r)))
        weights.append(cnt)

    if len(zs) < int(0.85 * n_slices):
        return None
    mean_std = float(np.sum(np.asarray(stds) * np.asarray(weights)) / max(np.sum(weights), 1.0))
    if mean_std > 0.016 * diag:
        return None

    r_prof = np.asarray(rs, dtype=np.float64)
    z_prof = np.asarray(zs, dtype=np.float64)
    if float(np.min(r_prof)) < 0.5:
        return None
    # Smooth lightly & include exact bottom/top endpoint rows
    for _ in range(2):
        rn = r_prof.copy()
        rn[1:-1] = 0.25 * r_prof[:-2] + 0.50 * r_prof[1:-1] + 0.25 * r_prof[2:]
        r_prof = rn
    prof = [(round(float(r_prof[0]), 3), round(z0, 3))]
    for rk, zk in zip(r_prof, z_prof):
        prof.append((round(float(rk), 3), round(float(zk), 3)))
    prof.append((round(float(r_prof[-1]), 3), round(z1, 3)))
    return prof


def _revolve_meridian_ocp(pts: List[Tuple[float, float]], cx: float, cy: float) -> Optional[Any]:
    """Build a guaranteed outward-oriented valid OCCT revolved solid around (cx, cy, +Z)."""
    if len(pts) < 4:
        return None
    pts_sorted = sorted(pts, key=lambda pz: float(pz[1]))
    arr = TColgp_Array1OfPnt(1, len(pts_sorted))
    for idx, (rk, zk) in enumerate(pts_sorted, 1):
        arr.SetValue(idx, gp_Pnt(float(cx + max(0.5, float(rk))), float(cy), float(zk)))
    z0 = float(pts_sorted[0][1])
    crv = GeomAPI_PointsToBSpline(arr, 3, 6, GeomAbs_C2, 0.15).Curve()
    p_s = crv.Value(crv.FirstParameter())
    p_e = crv.Value(crv.LastParameter())
    if p_s.X() - cx <= 0.2 or p_e.X() - cx <= 0.2:
        return None

    ax_bot = gp_Pnt(float(cx), float(cy), float(p_s.Z()))
    ax_top = gp_Pnt(float(cx), float(cy), float(p_e.Z()))
    wb = BRepBuilderAPI_MakeWire()
    wb.Add(BRepBuilderAPI_MakeEdge(ax_bot, p_s).Edge())
    wb.Add(BRepBuilderAPI_MakeEdge(crv).Edge())
    wb.Add(BRepBuilderAPI_MakeEdge(p_e, ax_top).Edge())
    wb.Add(BRepBuilderAPI_MakeEdge(ax_top, ax_bot).Edge())
    if not wb.IsDone():
        return None

    fb = BRepBuilderAPI_MakeFace(wb.Wire(), True)
    if not fb.IsDone():
        return None
    ff = ShapeFix_Face(fb.Face())
    ff.Perform()
    prof_face = ff.Face()
    rev = BRepPrimAPI_MakeRevol(
        prof_face,
        gp_Ax1(gp_Pnt(float(cx), float(cy), z0), gp_Dir(0.0, 0.0, 1.0)),
        2.0 * float(np.pi),
    )
    rev.Build()
    if not rev.IsDone():
        return None
    sh = rev.Shape()
    es = TopExp_Explorer(sh, TopAbs_SOLID)
    if es.More():
        sf = ShapeFix_Solid(TopoDS.Solid_s(es.Current()))
        sf.Perform()
        sol = sf.Solid()
        if BRepCheck_Analyzer(sol).IsValid():
            return sol
    return sh if BRepCheck_Analyzer(sh).IsValid() else None


def build_revolved_ocp_shape(profile_rz: List[Tuple[float, float]], center_xy: Tuple[float, float], wall_mm: float = 0.0) -> Optional[Any]:
    """Construct an exact OCCT revolved B-Rep solid (optionally hollowed) with valid outward orientation."""
    try:
        cx, cy = float(center_xy[0]), float(center_xy[1])
        pts = [(max(0.5, float(r)), float(z)) for r, z in profile_rz]
        outer_sh = _revolve_meridian_ocp(pts, cx, cy)
        if outer_sh is None:
            return None
        if wall_mm > 0.5:
            in_pts = []
            z_lo = pts[0][1] + wall_mm
            z_hi = pts[-1][1] - wall_mm
            for idx, (rk, zk) in enumerate(pts):
                if zk < z_lo or zk > z_hi:
                    continue
                if 0 < idx < len(pts) - 1:
                    dr = pts[idx + 1][0] - pts[idx - 1][0]
                    dz = pts[idx + 1][1] - pts[idx - 1][1]
                elif idx == 0:
                    dr, dz = pts[1][0] - rk, pts[1][1] - zk
                else:
                    dr, dz = rk - pts[-2][0], zk - pts[-2][1]
                n_len = max(float(np.hypot(dz, -dr)), 1e-9)
                nr = rk - wall_mm * (dz / n_len)
                nz = zk + wall_mm * (dr / n_len)
                if nr > 0.6 and z_lo <= nz <= z_hi:
                    in_pts.append((float(nr), float(nz)))
            if len(in_pts) >= 4:
                in_pts_cap = [(in_pts[0][0], z_lo)] + in_pts + [(in_pts[-1][0], z_hi)]
                inner_sh = _revolve_meridian_ocp(in_pts_cap, cx, cy)
                if inner_sh is not None:
                    cut = BRepAlgoAPI_Cut(outer_sh, inner_sh)
                    cut.Build()
                    if cut.IsDone() and BRepCheck_Analyzer(cut.Shape()).IsValid():
                        return cut.Shape()
        return outer_sh
    except Exception:
        return None


def build_revolved_ocp_halves(
    profile_rz: List[Tuple[float, float]],
    center_xy: Tuple[float, float],
    wall_mm: float,
    parting_z_mm: float,
) -> Tuple[Optional[Any], Optional[Any]]:
    """Split exact revolved analytical OCCT shell into valid (Upper_Solid, Lower_Solid) along Z = parting_z_mm."""
    sh_full = build_revolved_ocp_shape(profile_rz, center_xy, wall_mm=wall_mm)
    if sh_full is None:
        return None, None
    try:
        cx, cy = float(center_xy[0]), float(center_xy[1])
        r_max = max(float(r) for r, _ in profile_rz)
        z_min = min(float(z) for _, z in profile_rz)
        z_max = max(float(z) for _, z in profile_rz)
        bw = 4.0 * r_max + 40.0
        zp = float(parting_z_mm)
        up_box = cq.Workplane("XY").workplane(offset=zp).box(bw, bw, z_max - zp + 20.0, centered=(True, True, False)).translate((cx, cy, 0.0))
        lo_box = cq.Workplane("XY").workplane(offset=z_min - 10.0).box(bw, bw, zp - z_min + 10.0, centered=(True, True, False)).translate((cx, cy, 0.0))

        c_up = BRepAlgoAPI_Common(sh_full, up_box.val().wrapped)
        c_up.Build()
        c_lo = BRepAlgoAPI_Common(sh_full, lo_box.val().wrapped)
        c_lo.Build()
        if not (c_up.IsDone() and c_lo.IsDone()):
            return None, None
        up_sh, lo_sh = c_up.Shape(), c_lo.Shape()

        def _extract_solid(sh_in: Any) -> Optional[Any]:
            e = TopExp_Explorer(sh_in, TopAbs_SOLID)
            if e.More():
                sol = TopoDS.Solid_s(e.Current())
                if BRepCheck_Analyzer(sol).IsValid():
                    return sol
            return sh_in if BRepCheck_Analyzer(sh_in).IsValid() else None

        return _extract_solid(up_sh), _extract_solid(lo_sh)
    except Exception:
        return None, None


def export_parametric_cad_script(
    mesh: trimesh.Trimesh,
    out_script: Path,
    stem: str,
    material: InjectionMaterial,
    wall_mm: float,
    draft_deg: float,
    parting: PartingSurface,
    skin_stl_path: Optional[Path] = None,
    packaging: Optional[PackagingSpec] = None,
    boss_meta: Optional[Dict[str, Any]] = None,
    snap_meta: Optional[Dict[str, Any]] = None,
    prim_model: Optional[PrimitiveModel] = None,
) -> Dict[str, Any]:
    """Emit an editable standalone Python parametric CAD / DFM rebuild script tailored to geometry complexity."""
    out_script.parent.mkdir(parents=True, exist_ok=True)
    bmin, bmax = mesh.bounds
    cx, cy = float(0.5 * (bmin[0] + bmax[0])), float(0.5 * (bmin[1] + bmax[1]))
    ext_x, ext_y, ext_z = [float(x) for x in mesh.extents]

    rev_prof = extract_revolved_profile_rz(mesh, n_slices=32)
    ana_pct = 0.0
    if prim_model is not None and prim_model.patches:
        tot_a = max(float(sum(p.area for p in prim_model.patches.values())), 1e-6)
        ana_a = sum(p.area for p in prim_model.patches.values() if p.ptype in ("plane", "cylinder", "cone", "sphere"))
        ana_pct = 100.0 * ana_a / tot_a

    boss_xy = (boss_meta or {}).get("boss_xy_locations", [])
    screw_sz = (boss_meta or {}).get("screw_size", "M2.5")
    binfo = SCREW_BOSS_TABLE.get(screw_sz, SCREW_BOSS_TABLE["M2.5"])

    step_out_name = f"{stem}_parametric.step"

    if rev_prof is not None:
        tier = "native_analytical_revolved"
        params = {
            "wall_mm": round(float(wall_mm), 3),
            "parting_z_mm": round(float(parting.z_mean), 3),
            "center_xy": [round(cx, 3), round(cy, 3)],
            "material": material.name,
            "shrinkage_pct": material.shrinkage_pct,
            "boss_xy_locations": boss_xy,
            "boss_od_mm": float(binfo["boss_od_mm"]),
            "pilot_dia_mm": float(binfo["pilot_dia_mm"]),
        }
        code = f'''"""Auto-generated Parametric CadQuery Script (Tier A: Native Analytical Revolved B-Rep)."""

from __future__ import annotations

import json
import math
from pathlib import Path
import cadquery as cq

PARAMS = {json.dumps(params, indent=4)}

PROFILE_RZ = {json.dumps(rev_prof)}


def build_parametric_assembly(params: dict) -> cq.Assembly:
    pts = [(max(0.6, float(r)), float(z)) for r, z in PROFILE_RZ]
    wall = float(params["wall_mm"])
    cx, cy = [float(v) for v in params["center_xy"]]

    pts_rev = list(reversed(pts[:-1]))
    outer = (
        cq.Workplane("XZ")
        .moveTo(0.0, pts[-1][1])
        .lineTo(pts[-1][0], pts[-1][1])
        .spline(pts_rev)
        .lineTo(0.0, pts[0][1])
        .close()
        .revolve(360.0, (0.0, 0.0, 0.0), (0.0, 1.0, 0.0))
        .translate((cx, cy, 0.0))
    )

    in_pts = []
    z_lo = pts[0][1] + wall
    z_hi = pts[-1][1] - wall
    for idx, (rk, zk) in enumerate(pts):
        if zk < z_lo or zk > z_hi:
            continue
        if 0 < idx < len(pts) - 1:
            dr, dz = pts[idx + 1][0] - pts[idx - 1][0], pts[idx + 1][1] - pts[idx - 1][1]
        elif idx == 0:
            dr, dz = pts[1][0] - rk, pts[1][1] - zk
        else:
            dr, dz = rk - pts[-2][0], zk - pts[-2][1]
        n_len = max(math.hypot(dz, -dr), 1e-9)
        nr = rk - wall * (dz / n_len)
        nz = zk + wall * (dr / n_len)
        if nr > 0.8 and z_lo <= nz <= z_hi:
            in_pts.append((nr, nz))

    shell_wp = outer
    if len(in_pts) >= 4:
        in_rev = list(reversed(in_pts[:-1]))
        inner = (
            cq.Workplane("XZ")
            .moveTo(0.0, in_pts[-1][1])
            .lineTo(in_pts[-1][0], in_pts[-1][1])
            .spline(in_rev)
            .lineTo(0.0, in_pts[0][1])
            .close()
            .revolve(360.0, (0.0, 0.0, 0.0), (0.0, 1.0, 0.0))
            .translate((cx, cy, 0.0))
        )
        shell_wp = outer.cut(inner)

    zp = float(params["parting_z_mm"])
    z_min, z_max = pts[0][1], pts[-1][1]
    box_w = 4.0 * max(r for r, _ in pts) + 40.0
    upper_mask = cq.Workplane("XY").workplane(offset=zp).box(box_w, box_w, z_max - zp + 20.0, centered=(True, True, False)).translate((cx, cy, 0.0))
    lower_mask = cq.Workplane("XY").workplane(offset=z_min - 10.0).box(box_w, box_w, zp - z_min + 10.0, centered=(True, True, False)).translate((cx, cy, 0.0))

    upper = shell_wp.intersect(upper_mask)
    lower = shell_wp.intersect(lower_mask)

    asm = cq.Assembly(name="{stem}_parametric")
    asm.add(upper, name="Upper_Housing", color=cq.Color(0.20, 0.48, 0.82, 1.0))
    asm.add(lower, name="Lower_Housing", color=cq.Color(0.84, 0.50, 0.18, 1.0))
    return asm


if __name__ == "__main__":
    out_step = Path(__file__).resolve().parent / "{step_out_name}"
    asm = build_parametric_assembly(PARAMS)
    asm.export(str(out_step), exportType="STEP")
    print(json.dumps({{"step": str(out_step), "tier": "{tier}", "params": PARAMS}}))
'''
    elif ana_pct >= 55.0:
        tier = "native_analytical_enclosure"
        is_cyl = any(p.ptype == "cylinder" and p.area > 0.25 * sum(pp.area for pp in prim_model.patches.values()) for p in prim_model.patches.values())
        ports_data = [
            {
                "name": p.name,
                "shape": p.shape,
                "center_mm": p.center_mm,
                "normal": p.normal,
                "width_mm": p.width_mm + 2.0 * p.clearance_mm,
                "height_mm": p.height_mm + 2.0 * p.clearance_mm,
            }
            for p in (packaging.ports if packaging else [])
        ]
        params = {
            "enclosure_shape": "cylinder" if is_cyl else "rounded_box",
            "outer_dx_mm": round(ext_x, 2),
            "outer_dy_mm": round(ext_y, 2),
            "height_mm": round(ext_z, 2),
            "z_min_mm": round(float(bmin[2]), 2),
            "center_xy": [round(cx, 2), round(cy, 2)],
            "wall_mm": round(float(wall_mm), 3),
            "draft_deg": round(float(draft_deg), 2),
            "parting_z_mm": round(float(parting.z_mean), 2),
            "boss_xy_locations": boss_xy,
            "boss_od_mm": float(binfo["boss_od_mm"]),
            "pilot_dia_mm": float(binfo["pilot_dia_mm"]),
            "ports": ports_data,
        }
        code = f'''"""Auto-generated Parametric CadQuery Script (Tier B: Native Analytical Enclosure B-Rep)."""

from __future__ import annotations

import json
import math
from pathlib import Path
import cadquery as cq

PARAMS = {json.dumps(params, indent=4)}


def build_parametric_assembly(params: dict) -> cq.Assembly:
    dx = float(params["outer_dx_mm"])
    dy = float(params["outer_dy_mm"])
    h = float(params["height_mm"])
    z0 = float(params["z_min_mm"])
    zp = float(params["parting_z_mm"])
    wall = float(params["wall_mm"])
    draft = float(params["draft_deg"])
    cx, cy = [float(v) for v in params["center_xy"]]
    shape_kind = params["enclosure_shape"]

    def _drafted_frustum(rx0: float, ry0: float, rx1: float, ry1: float, z_a: float, z_b: float) -> cq.Workplane:
        if shape_kind == "cylinder":
            r0, r1 = max(2.0, 0.5 * (rx0 + ry0)), max(2.0, 0.5 * (rx1 + ry1))
            return cq.Workplane("XY").workplane(offset=z_a).circle(r0).workplane(offset=z_b - z_a).circle(r1).loft()
        return cq.Workplane("XY").workplane(offset=z_a).rect(max(4.0, rx0), max(4.0, ry0)).workplane(offset=z_b - z_a).rect(max(4.0, rx1), max(4.0, ry1)).loft()

    h_up = max(4.0, z0 + h - zp)
    h_dn = max(4.0, zp - z0)
    tap_up = h_up * math.tan(math.radians(draft))
    tap_dn = h_dn * math.tan(math.radians(draft))

    outer_up = _drafted_frustum(dx, dy, max(6.0, dx - 2 * tap_up), max(6.0, dy - 2 * tap_up), zp, z0 + h).translate((cx, cy, 0.0))
    outer_dn = _drafted_frustum(max(6.0, dx - 2 * tap_dn), max(6.0, dy - 2 * tap_dn), dx, dy, z0, zp).translate((cx, cy, 0.0))
    inner_up = _drafted_frustum(max(2.0, dx - 2 * wall), max(2.0, dy - 2 * wall), max(2.0, dx - 2 * wall - 2 * tap_up), max(2.0, dy - 2 * wall - 2 * tap_up), zp - 0.5, z0 + h - wall).translate((cx, cy, 0.0))
    inner_dn = _drafted_frustum(max(2.0, dx - 2 * wall - 2 * tap_dn), max(2.0, dy - 2 * wall - 2 * tap_dn), max(2.0, dx - 2 * wall), max(2.0, dy - 2 * wall), z0 + wall, zp + 0.5).translate((cx, cy, 0.0))

    upper = outer_up.cut(inner_up)
    lower = outer_dn.cut(inner_dn)

    # Parametric screw bosses on parting plane
    r_od = 0.5 * float(params["boss_od_mm"])
    r_pil = 0.5 * float(params["pilot_dia_mm"])
    for bx, by in params.get("boss_xy_locations", []):
        up_b = cq.Workplane("XY").workplane(offset=zp + 0.2).center(bx, by).circle(r_od).extrude(max(2.0, h_up - wall)).faces(">Z").hole(2.0 * r_pil, max(2.0, min(6.5, h_up - wall - 0.8)))
        dn_b = cq.Workplane("XY").workplane(offset=z0 + wall).center(bx, by).circle(r_od).extrude(max(2.0, h_dn - wall - 0.2))
        thru = cq.Workplane("XY").workplane(offset=z0 - 1.0).center(bx, by).circle(r_pil + 0.4).extrude(h_dn + 2.0)
        upper = upper.union(up_b)
        lower = lower.union(dn_b).cut(thru)

    asm = cq.Assembly(name="{stem}_parametric")
    asm.add(upper, name="Upper_Housing", color=cq.Color(0.20, 0.48, 0.82, 1.0))
    asm.add(lower, name="Lower_Housing", color=cq.Color(0.84, 0.50, 0.18, 1.0))
    return asm


if __name__ == "__main__":
    out_step = Path(__file__).resolve().parent / "{step_out_name}"
    asm = build_parametric_assembly(PARAMS)
    asm.export(str(out_step), exportType="STEP")
    print(json.dumps({{"step": str(out_step), "tier": "{tier}", "params": PARAMS}}))
'''
    else:
        tier = "hybrid_organic_parametric_dfm"
        skin_ref = str(skin_stl_path.name) if skin_stl_path is not None else f"{stem}_skin_canonical.stl"
        params = {
            "skin_stl": skin_ref,
            "material": material.name,
            "wall_mm": round(float(wall_mm), 3),
            "draft_deg": round(float(draft_deg), 2),
            "parting_mode": parting.mode,
            "reveal_style": "v_groove",
            "reveal_width_mm": 0.5,
            "reveal_depth_mm": 0.5,
            "enable_ribs": True,
            "enable_bosses": bool((boss_meta or {}).get("bosses_placed", 0) > 0),
            "enable_snaps": bool((snap_meta or {}).get("snaps_placed", 0) > 0),
        }
        code = f'''"""Auto-generated Hybrid Parametric DFM Rebuild Script (Tier C Organic Skin + Parametric Injection Features)."""

from __future__ import annotations

import json
from pathlib import Path
import trimesh

from tripo_prod.factory_pipeline import run_factory_dfm_pipeline

PARAMS = {json.dumps(params, indent=4)}


if __name__ == "__main__":
    here = Path(__file__).resolve().parent
    mesh = trimesh.load(str(here / PARAMS["skin_stl"]), force="mesh")
    res = run_factory_dfm_pipeline(
        mesh,
        out_dir=here / "rebuilt_dfm",
        stem="{stem}",
        material_name=PARAMS["material"],
        wall_mm=PARAMS["wall_mm"],
        draft_deg=PARAMS["draft_deg"],
        parting_mode=PARAMS["parting_mode"],
        reveal_style=PARAMS["reveal_style"],
        reveal_width_mm=PARAMS["reveal_width_mm"],
        reveal_depth_mm=PARAMS["reveal_depth_mm"],
        enable_ribs=PARAMS["enable_ribs"],
        enable_bosses=PARAMS["enable_bosses"],
        enable_snaps=PARAMS["enable_snaps"],
        generate_drawings=True,
        export_step=True,
        export_parametric=False,
    )
    print(json.dumps({{"step": res.files.get("step"), "tier": "{tier}", "params": PARAMS}}))
'''

    out_script.write_text(code, encoding="utf-8")
    return {
        "script_path": str(out_script),
        "parametric_tier": tier,
        "analytical_coverage_pct": round(ana_pct, 1),
        "revolved_profile_pts": len(rev_prof) if rev_prof else 0,
        "ocp_revolved_available": rev_prof is not None,
        "revolved_profile_rz": rev_prof,
    }
