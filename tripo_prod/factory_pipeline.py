"""Unified v0.5 Factory DFM, Injection-Molding Enclosure & JIS/ISO 2D Engineering Drawing Pipeline."""

from __future__ import annotations

from dataclasses import dataclass
import json
from pathlib import Path
import shutil
from typing import Any, Dict, List, Optional, Tuple, Union

import cadquery as cq
import fast_simplification
import manifold3d as m3d
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import numpy as np
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.STEPControl import STEPControl_Reader
from scipy.ndimage import binary_fill_holes, distance_transform_edt, gaussian_filter
from scipy.spatial import cKDTree
from shapely.geometry import Polygon
import trimesh

from . import __version__
from .assembly import _mesh_to_ocp_solid, _slice_polys_2d
from .config import OptimizationConfig
from .draft_mold import (
    DraftAudit,
    DraftEnvelopeGrid,
    analyze_draft_and_undercuts,
    evaluate_pull_direction_and_tonnage,
    pull_axis_alignment_matrices,
    reconstruct_drafted_solid,
    split_draft_by_surface,
)
from .drawing_2d import generate_engineering_drawing
from .engineering import _python_sdf_shell_fallback
from .injection_dfm import (
    SDFVolumeCache,
    build_inner_clip_manifold,
    build_port_keepout_manifold,
    build_sdf_volume_cache,
    synthesize_cantilever_snap_fits,
    synthesize_injection_bosses,
    synthesize_stiffening_ribs,
)
from .mold_profiles import InjectionMaterial, get_injection_material
from .packaging import (
    PackagingSpec,
    _port_cutter_manifold,
    apply_packaging_features,
    audit_packaging,
    auto_generate_packaging_spec,
    build_component_manifolds,
    save_packaging_spec,
    transform_packaging_spec,
)
from .overmolding import OVERMOLD_ELASTOMERS, synthesize_2k_overmold_grip
from .parametric_export import build_revolved_ocp_halves, export_parametric_cad_script
from .parting_line import (
    PartingSurface,
    apply_parting_lip_groove,
    apply_reveal_groove,
    extract_parting_surface,
    split_along_parting_surface,
)
from .preprocess import from_manifold, to_manifold, vtk_isosurface, vtk_voxelize_solid
from .primitives import PrimitiveModel


_REVIEW_ONLY = "SUPPLIER REVIEW ONLY. Tooling and production release withheld."


def _matches_resin(part, material: InjectionMaterial) -> bool:
    """Only estimate clamp force for a single, matching injection resin."""
    resin = "PC_ABS" if part.material == "ABS_PC" else part.material
    return part.process == "injection_molding" and resin == material.name


def _step_summary(checks: Dict[str, Any]) -> str:
    if checks["step_expected_solids"] is None:
        return "disabled"
    delta = checks.get("max_abs_step_volume_delta_pct")
    volume = f"Largest absolute mesh-to-STEP volume change {delta:.2f}%. " if delta is not None else ""
    return (f"{checks['step_solids']}/{checks['step_expected_solids']} solids "
            f"({checks['step_representation']}, validity and count check={checks['step_valid']}). "
            f"{volume}Verify all features and dimensions against the design before reuse.")


def _step_readback(path, assembly, sources):
    """Record proxy drift separately from topological validity. Never attribute an unmatched body."""
    reader = STEPControl_Reader()
    if reader.ReadFile(str(path)) != 1 or not reader.TransferRoots():
        return False, 0, {}
    shape = reader.OneShape()
    solids = cq.Shape.cast(shape).Solids()
    count = len(solids)
    rows = {}
    for child in assembly.children:
        ref = child.obj
        found = next((i for i, s in enumerate(solids)
                      if np.isclose(s.Volume(), ref.Volume(), rtol=1e-6)
                      and (s.Center() - ref.Center()).Length < 1e-4), None)
        if found is None:
            continue
        actual = solids.pop(found).Volume()
        source = float(sources[child.name].volume)
        rows[child.name] = dict(mesh_mm3=source, step_mm3=actual,
                                delta_pct=100 * (actual / source - 1) if source > 0 else None)
    valid = count == len(sources) and rows.keys() == sources.keys() and bool(BRepCheck_Analyzer(shape).IsValid())
    return valid, count, rows


def _max_volume_delta(rows):
    return max((abs(r["delta_pct"]) for r in rows.values() if r["delta_pct"] is not None), default=None)


@dataclass
class FactoryDFMResult:
    """Complete outputs, formal audits, CAD/2D drawing deliverables and paths."""

    upper_mesh: trimesh.Trimesh
    lower_mesh: trimesh.Trimesh
    skin_mesh: trimesh.Trimesh
    draft_pre: DraftAudit
    draft_post_upper: DraftAudit
    draft_post_lower: DraftAudit
    parting_meta: Dict[str, Any]
    packaging_audit: Dict[str, Any]
    injection_meta: Dict[str, Any]
    drawing_files: Dict[str, Dict[str, Any]]
    parametric_meta: Dict[str, Any]
    verification: Dict[str, Any]
    files: Dict[str, str]
    report: Dict[str, Any]


def _resolve_pull_axis(pull_axis: Union[str, Tuple[float, float, float], List[float]]) -> Tuple[Tuple[float, float, float], bool]:
    if isinstance(pull_axis, str):
        s = pull_axis.strip().lower()
        if s == "auto":
            return (0.0, 0.0, 1.0), True
        if s == "x":
            return (1.0, 0.0, 0.0), False
        if s == "y":
            return (0.0, 1.0, 0.0), False
        return (0.0, 0.0, 1.0), False
    vec = np.asarray(pull_axis, dtype=np.float64)
    n = max(float(np.linalg.norm(vec)), 1e-12)
    vec = vec / n
    return (float(vec[0]), float(vec[1]), float(vec[2])), False


def _render_factory_qa(
    skin_pre: trimesh.Trimesh,
    draft_pre: DraftAudit,
    upper_mesh: trimesh.Trimesh,
    lower_mesh: trimesh.Trimesh,
    draft_upper: DraftAudit,
    parting: PartingSurface,
    comp_meshes: List[Tuple[str, trimesh.Trimesh]],
    report: Dict[str, Any],
    out_png: Path,
    overmold_parts: Optional[List[Tuple[str, trimesh.Trimesh]]] = None,
) -> Path:
    """Render 6-panel visual QA sheet inspecting draft heatmap, parting groove, exploded components, cutaway & interior."""
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig = plt.figure(figsize=(18.0, 11.5), dpi=140, facecolor="#F8FAFC")

    def _decimate_with_classes(m: trimesh.Trimesh, cls: Optional[np.ndarray], max_f: int = 22000):
        if len(m.faces) <= max_f:
            return m.vertices, m.faces, np.nan_to_num(m.face_normals, nan=0.0), cls
        vs, fs = fast_simplification.simplify(
            np.asarray(m.vertices, dtype=np.float64),
            np.asarray(m.faces, dtype=np.int64),
            target_count=max_f,
            agg=4,
        )
        mt = trimesh.Trimesh(vertices=vs, faces=fs, process=False)
        mt.update_faces(mt.nondegenerate_faces(height=1e-7))
        mt.remove_unreferenced_vertices()
        mt.fix_normals()
        cls_out = None
        if cls is not None:
            tree = cKDTree(np.asarray(m.triangles_center, dtype=np.float64))
            _, nn = tree.query(np.asarray(mt.triangles_center, dtype=np.float64), k=1)
            cls_out = cls[nn]
        return mt.vertices, mt.faces, np.nan_to_num(mt.face_normals, nan=0.0), cls_out

    def _plot_3d(ax, items, center, half, title: str, elev: float = 24, azim: float = -126):
        ldir1 = np.array([-0.38, -0.52, 0.76])
        ldir2 = np.array([0.55, 0.35, 0.25])
        for m, col_or_cls, alpha in items:
            vs, fs, fn, cl = _decimate_with_classes(m, col_or_cls if isinstance(col_or_cls, np.ndarray) else None)
            tris = vs[fs]
            shade = 0.38 + 0.44 * np.maximum(0.0, fn @ ldir1) + 0.20 * np.maximum(0.0, fn @ ldir2)
            if cl is not None:
                lut = np.array(
                    [
                        [0.18, 0.72, 0.42, 1.0],
                        [0.22, 0.54, 0.82, 1.0],
                        [0.95, 0.76, 0.14, 1.0],
                        [0.88, 0.22, 0.24, 1.0],
                    ]
                )
                fc = lut[np.clip(cl, 0, 3)].copy()
                fc[:, 3] = alpha
            else:
                fc = np.tile(np.array(col_or_cls), (len(tris), 1))
                fc[:, 3] = alpha
            fc[:, :3] = np.clip(fc[:, :3] * shade[:, None], 0.0, 1.0)
            ax.add_collection3d(Poly3DCollection(tris, facecolors=fc, edgecolors="none", antialiased=False))
        ax.set_xlim(center[0] - half, center[0] + half)
        ax.set_ylim(center[1] - half, center[1] + half)
        ax.set_zlim(center[2] - half, center[2] + half)
        ax.view_init(elev=elev, azim=azim)
        ax.set_box_aspect([1, 1, 1])
        ax.set_axis_off()
        ax.set_title(title, fontsize=10.5, fontweight="bold")

    all_b = np.vstack([upper_mesh.bounds, lower_mesh.bounds])
    gmin, gmax = np.min(all_b, axis=0), np.max(all_b, axis=0)
    center = 0.5 * (gmin + gmax)
    half = 0.58 * max(float(np.max(gmax - gmin)), 1.0)

    # 1. Pre-DFM Draft & Undercut Heatmap
    ax1 = fig.add_subplot(231, projection="3d", facecolor="#F8FAFC")
    _plot_3d(
        ax1,
        [(skin_pre, draft_pre.face_classes, 1.0)],
        center,
        half,
        f"1. Pre-DFM Draft (Zero={draft_pre.zero_draft_pct:.1f}%, UC={draft_pre.undercut_pct:.1f}%)",
    )

    # 2. Assembled Post-DFM Shell + Contoured Parting Line
    ax2 = fig.add_subplot(232, projection="3d", facecolor="#F8FAFC")
    assm_items = [(upper_mesh, (0.20, 0.48, 0.82, 1.0), 1.0), (lower_mesh, (0.84, 0.50, 0.18, 1.0), 1.0)]
    for _, om_m in (overmold_parts or []):
        assm_items.append((om_m, (0.20, 0.24, 0.30, 1.0), 1.0))
    _plot_3d(
        ax2,
        assm_items,
        center,
        half,
        f"2. Post-DFM Parting ({parting.mode}, ΔZ={2.0*parting.z_amplitude_mm:.1f}mm) & Reveal",
    )
    pts_c = parting.contour_xyz
    ax2.plot(pts_c[:, 0], pts_c[:, 1], pts_c[:, 2], color="#DC2626", linewidth=2.2)

    # 3. Exploded Assembly + Packaging Internals + 2K Overmolding
    ax3 = fig.add_subplot(233, projection="3d", facecolor="#F8FAFC")
    sh = max(0.32 * float(gmax[2] - gmin[2]), 18.0)
    u_exp = upper_mesh.copy()
    u_exp.apply_translation([0.0, 0.0, sh])
    l_exp = lower_mesh.copy()
    l_exp.apply_translation([0.0, 0.0, -0.5 * sh])
    exp_items = [(u_exp, (0.20, 0.48, 0.82, 1.0), 0.92), (l_exp, (0.84, 0.50, 0.18, 1.0), 0.92)]
    for _, cm in comp_meshes:
        exp_items.append((cm, (0.12, 0.72, 0.44, 1.0), 1.0))
    for _, om_m in (overmold_parts or []):
        om_e = om_m.copy()
        d_rad = om_e.centroid - center
        d_rad[2] = 0.0
        n_rad = float(np.linalg.norm(d_rad))
        shift_v = (d_rad / n_rad * (0.42 * sh)) if n_rad > 1e-4 else np.array([0.0, 0.0, 0.25 * sh])
        om_e.apply_translation([shift_v[0], shift_v[1], 0.18 * sh])
        exp_items.append((om_e, (0.20, 0.24, 0.30, 1.0), 1.0))
    _plot_3d(
        ax3,
        exp_items,
        center,
        half * 1.25,
        f"3. Exploded + Packaging ({len(comp_meshes)} Internals, Col={report['verification']['max_collision_mm3']:.3f}mm³)",
    )

    # 4. Mid-Plane Y Cutaway Section (Wall, Lip-Groove, Ribs, Standoffs, Bosses & PCB)
    ax4 = fig.add_subplot(234, facecolor="#FFFFFF")
    sec_orig = np.array([center[0], center[1], center[2]], dtype=np.float64)
    sec_n = np.array([0.0, 1.0, 0.0])
    cut_items = [
        (upper_mesh, "#1D4ED8", "Upper Housing"),
        (lower_mesh, "#EA580C", "Lower Housing"),
    ] + [(cm, "#059669", cname) for cname, cm in comp_meshes]
    for idx_om, (_, om_m) in enumerate(overmold_parts or []):
        cut_items.append((om_m, "#334155", "2K TPE Grip" if idx_om == 0 else None))
    for m_obj, col_hex, lbl in cut_items:
        sec = m_obj.section(plane_origin=sec_orig, plane_normal=sec_n)
        if sec is not None:
            first = True
            for ent in sec.entities:
                pts3 = sec.vertices[ent.points]
                ax4.plot(pts3[:, 0], pts3[:, 2], color=col_hex, linewidth=1.6, label=lbl if first else None)
                first = False
    ax4.set_aspect("equal", adjustable="box")
    ax4.grid(True, linestyle="--", alpha=0.35)
    ax4.legend(loc="upper right", fontsize=7.5)
    ax4.set_title("4. Center Cutaway (Wall, Lip-Groove, Bosses & Internals)", fontsize=10.5, fontweight="bold")
    ax4.set_xlabel("X (mm)")
    ax4.set_ylabel("Z (mm)")

    # 5. Top-Down Interior View into Lower Housing
    ax5 = fig.add_subplot(235, projection="3d", facecolor="#F8FAFC")
    _plot_3d(
        ax5,
        [(lower_mesh, (0.86, 0.56, 0.24, 1.0), 1.0)],
        lower_mesh.centroid,
        half * 0.9,
        f"5. Lower Interior (B-Side Zero-Draft={report['draft_post_lower']['surface_split']['b_side_zero_draft_pct']:.1f}%)",
        elev=72,
        azim=-90,
    )

    # 6. Quantitative Scorecard Summary
    ax6 = fig.add_subplot(236, facecolor="#FFFFFF")
    ax6.axis("off")
    v = report["verification"]
    inj = report["injection_dfm"]
    pa = report["packaging_audit"]
    ton = report.get("mold_tonnage", {})
    lip_ok = report["parting"]["lip_groove"].get("lip_groove_applied", False)
    lines = [
        f"MATERIAL: {report['material']['name']} | WALL: {report['wall_mm']:.2f} mm | CLAMP: {ton.get('clamping_tonnage_t', 0.0):.1f} TON",
        f"SHRINKAGE: {report['material']['shrinkage_pct']:.2f}% | FINISH: {report['material']['default_surface_finish']}",
        "",
        f"[#1 Draft/Mold] Pre Zero-Draft={draft_pre.zero_draft_pct:.1f}% | CoreMethod={report['draft_reconstruction'].get('core_method', 'sdf')}",
        f"    A-surf Zero U/L={report['draft_post_upper']['surface_split']['a_surface_zero_draft_pct']:.1f}%/{report['draft_post_lower']['surface_split']['a_surface_zero_draft_pct']:.1f}% | B-side={report['draft_post_upper']['surface_split']['b_side_zero_draft_pct']:.1f}%/{report['draft_post_lower']['surface_split']['b_side_zero_draft_pct']:.1f}% | Sliders={len(draft_upper.sliders) + len(report['draft_post_lower']['sliders'])}",
        f"[#2 Injection] Ribs={inj['ribs_total_added']} (t/w={inj['rib_wall_ratio']:.2f}) | Bosses={inj['bosses'].get('bosses_placed', 0)}",
        f"    Snap-Fits={inj['snaps'].get('snaps_placed', 0)} (Free={inj['snaps'].get('free_beam_verified', False)}, Strain={inj['snaps'].get('mechanics', {}).get('bending_strain_pct', 0.0):.2f}% / SF={inj['snaps'].get('mechanics', {}).get('safety_factor', 0.0):.2f})",
        f"[#3 Packaging] Components={pa.get('component_count', 0)} | Collision={pa.get('max_hard_collision_mm3', 0.0):.4f} mm³",
        f"    Standoffs={inj.get('packaging_features', {}).get('standoffs_built', 0)} | Ports={len(inj.get('packaging_features', {}).get('ports_cut', []))}",
        f"[#5 Parting] Mode={parting.mode} (ΔZ={2*parting.z_amplitude_mm:.2f} mm) | Lip-Groove={lip_ok} | Reveal={report['parting']['reveal'].get('style', 'none')}"
        + (
            f" | 2K={report['overmolding'].get('elastomer')}({report['overmolding'].get('pads_count', 0)}p)"
            if report.get("overmolding", {}).get("overmolding_applied")
            else ""
        ),
        f"[#6 Deliver] STEP Solids={v.get('step_solids')} (Valid={v.get('step_valid')}) | HLR={report['drawings_2d'].get('upper_housing', {}).get('projection_method', 'mesh')}",
        f"[GATE PASS v{__version__}] Watertight={v['all_watertight']} | Shell Collision={v['max_collision_mm3']:.5f} mm³",
    ]
    ax6.text(0.03, 0.94, "\n".join(lines), va="top", ha="left", fontsize=9.0, family="monospace", color="#0F172A")
    ax6.set_title(f"6. Factory DFM v{__version__} | SUPPLIER REVIEW ONLY", fontsize=10.5, fontweight="bold")

    plt.tight_layout(pad=1.0)
    fig.savefig(str(out_png), dpi=140)
    plt.close(fig)
    return out_png


def _seal_prehollowed_open_cavity_for_dfm(
    base_man: m3d.Manifold,
    base_mesh: trimesh.Trimesh,
    wall_mm: float,
) -> Tuple[m3d.Manifold, trimesh.Trimesh, Optional[m3d.Manifold], Optional[m3d.Manifold], Dict[str, Any]]:
    """Detect pre-shelled/open-top vessel cavities and normalize into a clean solid outer envelope + top port cutters."""
    if len(base_mesh.faces) < 24:
        return base_man, base_mesh, None, None, {"prehollowed_sealed": False}

    eval_m = base_mesh
    if len(base_mesh.faces) > 22000:
        try:
            vs_s, fs_s = fast_simplification.simplify(
                np.asarray(base_mesh.vertices, dtype=np.float64),
                np.asarray(base_mesh.faces, dtype=np.int64),
                target_count=20000,
                agg=4,
            )
            eval_m = trimesh.Trimesh(vertices=vs_s, faces=fs_s, process=False)
            eval_m.fix_normals()
        except Exception:
            eval_m = base_mesh

    bmin, bmax = eval_m.bounds
    ext = np.maximum(bmax - bmin, 1e-6)
    h = float(ext[2])
    if h < 20.0:
        return base_man, base_mesh, None, None, {"prehollowed_sealed": False}

    ux = np.array([1.0, 0.0, 0.0])
    uy = np.array([0.0, 1.0, 0.0])
    uz = np.array([0.0, 0.0, 1.0])
    hollow_slices = 0
    for z in np.linspace(float(bmin[2]) + 0.20 * h, float(bmin[2]) + 0.82 * h, 9):
        pls = _slice_polys_2d(eval_m, np.array([0.0, 0.0, float(z)]), ux, uy, uz)
        if any(
            len(p.interiors) > 0 and sum(Polygon(ir).area for ir in p.interiors) >= 0.06 * max(p.area, 1e-6)
            for p in pls
        ):
            hollow_slices += 1

    if hollow_slices < 4:
        return base_man, base_mesh, None, None, {"prehollowed_sealed": False}

    # Scan upper dome [78%..98% H] to extract functional top mist/pouring opening polygons before filling cavity
    z_throat = float(bmin[2]) + 0.88 * h
    throat_holes: List[Polygon] = []
    for z_u in np.linspace(float(bmin[2]) + 0.78 * h, float(bmin[2]) + 0.98 * h, 24):
        pls_u = _slice_polys_2d(eval_m, np.array([0.0, 0.0, float(z_u)]), ux, uy, uz)
        holes_u = [Polygon(ir) for p in pls_u for ir in p.interiors if Polygon(ir).area >= 6.0]
        if holes_u:
            z_throat = float(z_u)
            throat_holes = holes_u

    diag = max(float(np.linalg.norm(ext)), 1.0)
    pitch = float(np.clip(diag / 165.0, 0.55, 1.05))
    origin = bmin - 3.0 * pitch
    gmax = bmax + 3.0 * pitch
    shape = tuple(int(x) for x in (np.ceil((gmax - origin) / pitch).astype(int) + 1))
    occ = vtk_voxelize_solid(base_mesh, origin=origin, spacing=pitch, shape=shape)
    occ_zf = np.stack([binary_fill_holes(occ[:, :, k]) for k in range(shape[2])], axis=2)
    cav = occ_zf & (~occ)
    if int(np.sum(cav)) < 12:
        return base_man, base_mesh, None, None, {"prehollowed_sealed": False}

    dist_ext = distance_transform_edt(occ_zf).astype(np.float32) * np.float32(pitch)
    sdf_cav = (distance_transform_edt(~cav) - distance_transform_edt(cav)).astype(np.float32) * np.float32(pitch)
    margin_ext = float(max(1.0, 0.42 * wall_mm))
    field_plug = np.minimum(-(sdf_cav - np.float32(0.95 * pitch)), dist_ext - np.float32(margin_ext))
    field_plug = gaussian_filter(field_plug, sigma=0.7).astype(np.float32)

    plug_mesh = vtk_isosurface(field_plug, origin=origin, spacing=pitch, level=0.0)
    plug_man = to_manifold(plug_mesh) if len(plug_mesh.faces) >= 12 else None
    if plug_man is None or plug_man.volume() <= 10.0:
        return base_man, base_mesh, None, None, {"prehollowed_sealed": False}

    sealed_man = base_man + plug_man
    comps = sorted([c for c in sealed_man.decompose() if c.volume() > 1e-2], key=lambda c: -c.volume())
    if not comps:
        return base_man, base_mesh, None, None, {"prehollowed_sealed": False}
    thresh = max(15.0, 0.025 * float(comps[0].volume()))
    kept = [c for c in comps if float(c.volume()) >= thresh] or [comps[0]]
    sealed_man = kept[0] if len(kept) == 1 else m3d.Manifold.compose(kept)
    sealed_mesh = from_manifold(sealed_man)

    def _extrude_holes(polys: List[Polygon], buf_mm: float, z0: float, z1: float) -> Optional[m3d.Manifold]:
        parts: List[m3d.Manifold] = []
        h_ext = max(z1 - z0, 1.0)
        for ph in polys:
            pg = ph.buffer(buf_mm) if abs(buf_mm) > 1e-6 else ph
            geoms = [pg] if isinstance(pg, Polygon) else [g for g in getattr(pg, "geoms", []) if isinstance(g, Polygon)]
            for g in geoms:
                if g.is_empty or g.area < 4.0:
                    continue
                coords = np.asarray(g.exterior.coords, dtype=np.float64)[:-1, :2]
                if len(coords) >= 3:
                    parts.append(m3d.Manifold.extrude(m3d.CrossSection([coords]), h_ext).translate([0.0, 0.0, z0]))
        if not parts:
            return None
        out = parts[0]
        for pm in parts[1:]:
            out = out + pm
        return out

    z_cut_lo = max(float(bmin[2]) + 0.58 * h, float(z_throat) - max(4.5 * wall_mm, 14.0))
    z_cut_hi = float(bmax[2]) + 6.0
    port_cutter = _extrude_holes(throat_holes, -0.15, z_cut_lo, z_cut_hi)
    port_keepout = _extrude_holes(throat_holes, 3.2, z_cut_lo - 4.0, z_cut_hi)

    return (
        sealed_man,
        sealed_mesh,
        port_cutter,
        port_keepout,
        {
            "prehollowed_sealed": True,
            "hollow_slices_detected": int(hollow_slices),
            "throat_z_mm": round(float(z_throat), 2),
            "top_ports_preserved": int(len(throat_holes)),
            "plug_volume_cm3": round(float(plug_man.volume()) / 1000.0, 2),
        },
    )


def analyze_single_part_mold(
    mesh: trimesh.Trimesh,
    material: Union[str, InjectionMaterial],
    out_dir: Path,
    name: str,
    projection_angle: str = "third_angle",
    *,
    wall_mm: Optional[float] = None,
    export_step: bool = True,
    generate_drawings: bool = True,
    preferred_pull_axis: Optional[Tuple[float, float, float]] = None,
    injection_molding: bool = True,
) -> Dict[str, Any]:
    """Analyze single rigid non-enclosure/monolithic part moldability without hollowing into Upper/Lower halves."""
    from .product_split import _solid_components

    out_dir.mkdir(parents=True, exist_ok=True)
    mat = get_injection_material(material) if isinstance(material, str) else material
    wall = float(wall_mm if wall_mm is not None else mat.nominal_wall_mm)

    part_mesh = mesh.copy()
    if not part_mesh.is_watertight:
        trimesh.repair.fill_holes(part_mesh)
        trimesh.repair.fix_normals(part_mesh)
    man = to_manifold(part_mesh)
    single_component = man is not None and len(_solid_components(man)) == 1

    init_ax = tuple(float(v) for v in preferred_pull_axis) if preferred_pull_axis is not None else (0.0, 0.0, 1.0)
    tonnage_meta = evaluate_pull_direction_and_tonnage(
        part_mesh,
        pull_axis=init_ax,
        min_draft_deg=mat.min_draft_deg,
        cavity_pressure_mpa=mat.cavity_pressure_mpa,
        auto_search=True,
    )
    sel_axis = tonnage_meta["recommended_axis"]
    # The top-level projected area and tonnage describe init_ax, not the recommended axis.
    selected = next(c for c in tonnage_meta["candidates"] if c["axis"] == sel_axis)
    tonnage = selected["clamping_tonnage_t"] if injection_molding else None
    draft_audit = analyze_draft_and_undercuts(
        part_mesh,
        pull_axis=tuple(sel_axis),
        min_draft_deg=mat.min_draft_deg,
    )

    stl_path = out_dir / f"{name}.stl"
    part_mesh.export(str(stl_path))
    files: Dict[str, str] = {"stl": str(stl_path)}

    ocp_sol = None
    volumes = {}
    step_valid: Optional[bool] = None
    step_solids: Optional[int] = None
    if export_step:
        step_valid = False
        step_solids = 0
        step_path = out_dir / f"{name}.step"
        ocp_sol = _mesh_to_ocp_solid(part_mesh, max_tris=2800, preserve_voids=True) if single_component else None
        if ocp_sol is not None:
            asm = cq.Assembly(name=f"{name}_assembly")
            asm.add(cq.Shape(ocp_sol), name=name, color=cq.Color(0.22, 0.50, 0.78, 1.0))
            asm.export(str(step_path), exportType="STEP")
            files["step"] = str(step_path)
            step_valid, step_solids, volumes = _step_readback(step_path, asm, {name: part_mesh})

    drawing_meta: Dict[str, Any] = {}
    if generate_drawings:
        dwg_dir = out_dir / "drawings_2d"
        dfm_summary_txt = {
            "parting_mode": "single_part_mold_analysis",
            "reference_only": not injection_molding,
            "reveal_style": "none",
            "lip_groove_applied": False,
            "clamping_tonnage_t": tonnage,
        }
        d_res = generate_engineering_drawing(
            part_mesh,
            out_prefix=dwg_dir / f"{name}_Mold_Drawing",
            part_name=name,
            part_number=name.upper()[:16],
            material=mat,
            wall_mm=wall,
            draft_audit=draft_audit,
            ocp_shape=None,
            dfm_summary=dfm_summary_txt,
            projection_angle=projection_angle,
        )
        drawing_meta = d_res
        files["drawing_pdf"] = str(d_res["pdf"])
        files["drawing_dxf"] = str(d_res["dxf"])

    return {
        "name": name,
        "mode": "single_part_mold_analysis",
        "analysis_scope": "injection_estimate" if injection_molding else "geometry_only",
        "ready_for_production": False,
        "ready_for_tooling": False,
        "pull_axis": sel_axis,
        "undercut_pct": round(float(draft_audit.undercut_pct), 2),
        "zero_draft_pct": round(float(draft_audit.zero_draft_pct), 2),
        "cavity_ok_pct": round(float(draft_audit.cavity_ok_pct), 2),
        "core_ok_pct": round(float(draft_audit.core_ok_pct), 2),
        "slider_count": int(len(draft_audit.sliders)) if injection_molding else None,
        "sliders": draft_audit.to_summary_dict().get("sliders", []) if injection_molding else None,
        "tonnage_t": tonnage,
        "projected_area_cm2": selected["projected_area_cm2"],
        "step_valid": step_valid,
        "step_solids": step_solids,
        "step_expected_solids": 1 if export_step else None,
        "step_volume_comparison": volumes,
        "max_abs_step_volume_delta_pct": _max_volume_delta(volumes),
        "step_representation": "faceted_mesh_proxy" if export_step else None,
        "watertight": bool(part_mesh.is_watertight),
        "single_component": single_component,
        "drawing": drawing_meta,
        "files": files,
        "_draft_audit": draft_audit,
    }


def _render_production_parts_qa(
    parts_render: List[Tuple[Any, Optional[DraftAudit]]],
    product_type: str,
    factory_mode: str,
    prod_records: List[Dict[str, Any]],
    notes: List[str],
    out_png: Path,
) -> Path:
    """Render semantic multi-part assembled draft heatmap & manufacturing summary table."""
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig = plt.figure(figsize=(18.0, 9.5), dpi=140, facecolor="#F8FAFC")
    ax3d = fig.add_subplot(121, projection="3d", facecolor="#F8FAFC")

    bounds_list = [sp.mesh.bounds for sp, _ in parts_render if len(sp.mesh.vertices) > 0]
    if bounds_list:
        all_b = np.vstack(bounds_list)
        gmin, gmax = np.min(all_b, axis=0), np.max(all_b, axis=0)
    else:
        gmin, gmax = np.zeros(3), np.ones(3)
    center = 0.5 * (gmin + gmax)
    half = 0.58 * max(float(np.max(gmax - gmin)), 1.0)

    ldir1 = np.array([-0.38, -0.52, 0.76])
    ldir2 = np.array([0.55, 0.35, 0.25])
    lut = np.array(
        [
            [0.18, 0.72, 0.42, 1.0],
            [0.22, 0.54, 0.82, 1.0],
            [0.95, 0.76, 0.14, 1.0],
            [0.88, 0.22, 0.24, 1.0],
        ]
    )

    for sp, d_aud in parts_render:
        m = sp.mesh
        cls = d_aud.face_classes if d_aud is not None else None
        if len(m.faces) > 16000:
            vs, fs = fast_simplification.simplify(
                np.asarray(m.vertices, dtype=np.float64),
                np.asarray(m.faces, dtype=np.int64),
                target_count=16000,
                agg=4,
            )
            mt = trimesh.Trimesh(vertices=vs, faces=fs, process=False)
            mt.update_faces(mt.nondegenerate_faces(height=1e-7))
            mt.remove_unreferenced_vertices()
            mt.fix_normals()
            if cls is not None:
                tree = cKDTree(np.asarray(m.triangles_center, dtype=np.float64))
                _, nn = tree.query(np.asarray(mt.triangles_center, dtype=np.float64), k=1)
                cls = cls[nn]
            vs_p, fs_p, fn_p = mt.vertices, mt.faces, np.nan_to_num(mt.face_normals, nan=0.0)
        else:
            vs_p, fs_p, fn_p = m.vertices, m.faces, np.nan_to_num(m.face_normals, nan=0.0)

        tris = vs_p[fs_p]
        shade = 0.38 + 0.44 * np.maximum(0.0, fn_p @ ldir1) + 0.20 * np.maximum(0.0, fn_p @ ldir2)
        if cls is not None and len(cls) == len(tris):
            fc = lut[np.clip(cls, 0, 3)].copy()
        elif sp.role == "foam_cushion":
            fc = np.tile(np.array([0.52, 0.56, 0.64, 0.85]), (len(tris), 1))
        else:
            fc = np.tile(np.array([0.24, 0.52, 0.80, 1.0]), (len(tris), 1))
        fc[:, :3] = np.clip(fc[:, :3] * shade[:, None], 0.0, 1.0)
        ax3d.add_collection3d(Poly3DCollection(tris, facecolors=fc, edgecolors="none", antialiased=False))

    ax3d.set_xlim(center[0] - half, center[0] + half)
    ax3d.set_ylim(center[1] - half, center[1] + half)
    ax3d.set_zlim(center[2] - half, center[2] + half)
    ax3d.view_init(elev=22, azim=-126)
    ax3d.set_box_aspect([1, 1, 1])
    ax3d.set_axis_off()
    ax3d.set_title(
        f"Assembled Draft & Tooling Heatmaps ({product_type} | {factory_mode})",
        fontsize=12.0,
        fontweight="bold",
    )

    ax_txt = fig.add_subplot(122, facecolor="#FFFFFF")
    ax_txt.axis("off")
    lines = [
        "PRODUCT-SEMANTIC TRACK D | SUPPLIER REVIEW ONLY",
        f"Type: {product_type}    Mode: {factory_mode}    Parts: {len(prod_records)}",
        "-" * 88,
        f"{'Part':<20} {'Process':<26} {'Mode':<15} {'Pull':<13} {'UC%':>5} {'Sld':>3} {'Ton':>6}",
        "-" * 88,
    ]
    for r in prod_records:
        nm = str(r.get("name", ""))[:19]
        pr = str(r.get("process", ""))[:25]
        md = str(r.get("routing_mode", ""))[:14]
        ax_v = r.get("pull_axis")
        ax_s = f"({ax_v[0]:.0f},{ax_v[1]:.0f},{ax_v[2]:.0f})" if isinstance(ax_v, (list, tuple)) and len(ax_v) == 3 else "n/a"
        uc = f"{r['undercut_pct']:.1f}" if "undercut_pct" in r and r["undercut_pct"] is not None else "-"
        sl = str(r.get("slider_count", "-")) if r.get("slider_count") is not None else "-"
        tn = f"{r['tonnage_t']:.1f}" if "tonnage_t" in r and r["tonnage_t"] is not None else "-"
        lines.append(f"{nm:<20} {pr:<26} {md:<15} {ax_s:<13} {uc:>5} {sl:>3} {tn:>6}")
    if notes:
        lines.append("-" * 88)
        for nt in notes[:6]:
            lines.append(f"* {nt[:86]}")
    ax_txt.text(
        0.02,
        0.96,
        "\n".join(lines),
        va="top",
        ha="left",
        family="monospace",
        fontsize=9.2,
        color="#0F172A",
        transform=ax_txt.transAxes,
    )
    plt.tight_layout()
    fig.savefig(str(out_png), dpi=140, facecolor="#F8FAFC")
    plt.close(fig)
    return out_png


def _union_production_group(members: List[Any]) -> Optional[trimesh.Trimesh]:
    """Only re-shell a connected enclosure with no sealed internal boundaries."""
    solids = [to_manifold(sp.mesh) for sp in members]
    if any(m is None for m in solids):
        return None
    merged = solids[0]
    for other in solids[1:]:
        merged = merged + other
    if merged.status() != m3d.Error.NoError or len(merged.decompose()) != 1:
        return None
    return from_manifold(merged)


def _production_verification(
    groups: List[FactoryDFMResult], singles: List[Dict[str, Any]], export_step: bool,
) -> Dict[str, Any]:
    """Summarize checks per exported file. Shell collision checks are local to each enclosure."""
    shells = [g.verification for g in groups]
    packaged = [g.verification for g in groups if g.packaging_audit.get("component_count", 0) > 0]
    overmolded = [v for v in shells if v["overmold_pads"]]
    checks = shells + singles
    step_valid = step_solids = step_expected = step_representation = None
    if export_step:
        step_expected = len(singles)
        kinds = {v.get("step_representation", "unknown") for v in checks}
        step_representation = ", ".join(sorted(kinds))
        step_solids = sum(int(v.get("step_solids") or 0) for v in checks)
        step_valid = (
            bool(checks)
            and all(v.get("step_valid") is True for v in checks)
            and all(v.get("step_solids") == 1 for v in singles)
        )
        for group in groups:
            v = group.verification
            expected = 2 + v["overmold_pads"] + group.packaging_audit.get("component_count", 0)
            step_expected += expected
            if v.get("step_solids") != expected:
                step_valid = False

    verification = {
        "all_watertight": all(v["all_watertight"] for v in shells) and all(p["watertight"] for p in singles),
        "all_single_component": all(v["all_single_component"] for v in shells) and all(p["single_component"] for p in singles),
        "max_collision_mm3": max((v["max_collision_mm3"] for v in shells), default=None),
        "collision_free": all(v["collision_free"] for v in shells) if shells else None,
        "packaging_collision_free": all(v["packaging_collision_free"] for v in packaged) if packaged else None,
        "has_hollow_cavity": bool(shells) and all(v["has_hollow_cavity"] for v in shells),
        "overmold_pads": sum(v["overmold_pads"] for v in shells),
        "overmold_collision_free": all(v["overmold_collision_free"] for v in overmolded) if overmolded else None,
        "step_valid": step_valid,
        "step_solids": step_solids,
        "step_expected_solids": step_expected,
        "max_abs_step_volume_delta_pct": max((v["max_abs_step_volume_delta_pct"] for v in checks
                                              if v.get("max_abs_step_volume_delta_pct") is not None), default=None),
        "step_representation": step_representation,
        "drawings_count": sum(v["drawings_count"] for v in shells) + sum(bool(p["drawing"]) for p in singles),
    }
    if shells:
        for key in ("base_body_count", "upper_body_count", "lower_body_count"):
            verification[key] = sum(v[key] for v in shells)
    return verification


def _run_product_semantic_factory(
    mesh: trimesh.Trimesh,
    out_dir: Path,
    stem: str,
    product_type: str,
    *,
    native_parts: Optional[List[Tuple[str, trimesh.Trimesh]]],
    material_name: str,
    wall_mm: Optional[float],
    draft_deg: Optional[float],
    enforce_draft: bool,
    parting_mode: str,
    reveal_style: str,
    reveal_width_mm: float,
    reveal_depth_mm: float,
    add_lip_groove: bool,
    packaging_spec: Optional[PackagingSpec],
    auto_packaging: bool,
    enable_ribs: bool,
    enable_bosses: bool,
    enable_snaps: bool,
    generate_drawings: bool,
    export_step: bool,
    export_parametric: bool,
    prim_model: Optional[PrimitiveModel],
    projection_angle: str,
    enable_overmold: bool,
    overmold_depth_mm: float,
    overmold_material: str,
) -> Optional[FactoryDFMResult]:
    """Route Track D by product-semantic BOM: full hollowing/split ONLY for enclosure_groups."""
    from .product_split import segment_production_parts

    sem_res = segment_production_parts(mesh, product_type, native_parts=native_parts)
    if sem_res.fallback or not sem_res.parts:
        if product_type == "auto":
            raise ValueError("Automatic split failed: " + " ".join(sem_res.notes))
        return None

    out_dir.mkdir(parents=True, exist_ok=True)
    material = get_injection_material(material_name)
    notes: List[str] = list(sem_res.notes)
    notes.append(f"Injection estimates use the {material.name} profile. Confirm the resin grade with the supplier.")
    notes.append("Unmatched singles receive geometry checks only. Draft metrics use the same reference profile.")
    total_vol = max(sum(float(p.mesh.volume) for p in sem_res.parts), 1e-6)

    # Identify qualifying enclosure_groups (>=8% product volume, sorted largest first, cap at 3 groups)
    group_map: Dict[str, List[Any]] = {}
    for p in sem_res.parts:
        if p.track_d_eligible and p.enclosure_group:
            group_map.setdefault(str(p.enclosure_group), []).append(p)

    sorted_groups = sorted(
        group_map.items(),
        key=lambda kv: -sum(float(m.mesh.volume) for m in kv[1]),
    )
    selected_groups: List[Tuple[str, List[Any], trimesh.Trimesh]] = []
    skipped_group_reasons: Dict[str, str] = {}
    for gname, gmembers in sorted_groups:
        gvol = sum(float(m.mesh.volume) for m in gmembers)
        if gvol < 0.08 * total_vol:
            skipped_group_reasons[gname] = f"Enclosure group '{gname}' ({100.0*gvol/total_vol:.1f}% < 8% threshold) routed to single-part mold analysis."
            continue
        if len(selected_groups) >= 3:
            skipped_group_reasons[gname] = f"Enclosure group '{gname}' exceeds 3-group limit; routed to single-part mold analysis."
            continue
        grp_mesh = _union_production_group(gmembers)
        if grp_mesh is None:
            skipped_group_reasons[gname] = f"Enclosure group '{gname}' has multiple shells or an invalid union. Analyzing parts individually."
            continue
        selected_groups.append((gname, gmembers, grp_mesh))

    selected_group_names = {g for g, _, _ in selected_groups}
    for msg in skipped_group_reasons.values():
        notes.append(msg)

    # Run recursive enclosure Track D on each selected group
    group_results: List[Tuple[str, List[Any], Tuple[float, float, float], Path, FactoryDFMResult]] = []
    group_records: List[Dict[str, Any]] = []
    for g_idx, (gname, gmembers, grp_mesh) in enumerate(selected_groups):
        matched = all(_matches_resin(m, material) for m in gmembers)
        if not matched:
            notes.append(f"Group '{gname}' simulates injection with {material.name}. Confirm actual materials and processes.")
        grp_axis = tuple(float(v) for v in gmembers[0].pull_axis)
        grp_dir = out_dir / f"enclosure_{gname}"
        grp_stem = f"{stem}_{gname}"
        grp_res = run_factory_dfm_pipeline(
            grp_mesh,
            out_dir=grp_dir,
            stem=grp_stem,
            material_name=material_name,
            wall_mm=wall_mm,
            draft_deg=draft_deg,
            enforce_draft=enforce_draft,
            parting_mode=parting_mode,
            reveal_style=reveal_style,
            reveal_width_mm=reveal_width_mm,
            reveal_depth_mm=reveal_depth_mm,
            add_lip_groove=add_lip_groove,
            packaging_spec=(packaging_spec if g_idx == 0 else None),
            auto_packaging=bool(auto_packaging and g_idx == 0),
            enable_ribs=enable_ribs,
            enable_bosses=enable_bosses,
            enable_snaps=enable_snaps,
            generate_drawings=generate_drawings,
            export_step=export_step,
            export_parametric=export_parametric,
            prim_model=prim_model,
            pull_axis=grp_axis,
            projection_angle=projection_angle,
            enable_overmold=bool(enable_overmold and g_idx == 0),
            overmold_depth_mm=overmold_depth_mm,
            overmold_material=overmold_material,
            product_type=None,
        )
        group_results.append((gname, gmembers, grp_axis, grp_dir, grp_res))
        group_records.append(
            {
                "group": gname,
                "members": [m.name for m in gmembers],
                "pull_axis": list(grp_axis),
                "dir": str(grp_dir),
                "analysis_scope": "injection_estimate" if matched else "assumed_injection",
                "tonnage_t": grp_res.report["mold_tonnage"]["clamping_tonnage_t"] if matched else None,
                "world_pull_axis": grp_res.report.get("mold_tonnage", {}).get("world_pull_axis", list(grp_axis)),
                "step_valid": grp_res.verification.get("step_valid"),
                "step_solids": grp_res.verification.get("step_solids", 0),
                "step_expected_solids": grp_res.verification["step_expected_solids"],
                "step_volume_comparison": grp_res.verification["step_volume_comparison"],
                "step_representation": grp_res.verification["step_representation"],
                "drawings_count": grp_res.verification.get("drawings_count", 0),
            }
        )

    # Analyze non-enclosure parts & skip purchased cushions
    prod_records: List[Dict[str, Any]] = []
    parts_render: List[Tuple[Any, Optional[DraftAudit]]] = []
    single_checks: List[Dict[str, Any]] = []
    single_largest_audit: Optional[Tuple[trimesh.Trimesh, DraftAudit]] = None
    drawing_files_merged: Dict[str, Dict[str, Any]] = {}
    files_merged: Dict[str, str] = {}

    group_result_by_name = {g["group"]: g for g in group_records}
    for sp in sem_res.parts:
        in_selected_group = bool(sp.track_d_eligible and sp.enclosure_group in selected_group_names)
        if sp.role == "foam_cushion":
            prod_records.append(
                {
                    "name": sp.name,
                    "role": sp.role,
                    "material": sp.material,
                    "process": sp.process,
                    "routing_mode": "purchased_cushion",
                    "analysis_scope": "purchased",
                    "track_d_eligible": False,
                    "pull_axis": list(sp.pull_axis),
                    "undercut_pct": None,
                    "zero_draft_pct": None,
                    "slider_count": None,
                    "tonnage_t": None,
                    "notes": "Purchased foam/PU soft part; exempt from mold hollowing/tooling.",
                }
            )
            parts_render.append((sp, None))
            continue

        if in_selected_group:
            group = group_result_by_name[str(sp.enclosure_group)]
            grp_axis = tuple(group["pull_axis"])
            d_part = analyze_draft_and_undercuts(sp.mesh, pull_axis=grp_axis, min_draft_deg=material.min_draft_deg)
            prod_records.append(
                {
                    "name": sp.name,
                    "role": sp.role,
                    "material": sp.material,
                    "process": sp.process,
                    "routing_mode": "enclosure_group",
                    "analysis_scope": group["analysis_scope"],
                    "enclosure_group": sp.enclosure_group,
                    "track_d_eligible": True,
                    "pull_axis": list(grp_axis),
                    "undercut_pct": round(float(d_part.undercut_pct), 2),
                    "zero_draft_pct": round(float(d_part.zero_draft_pct), 2),
                    "slider_count": int(len(d_part.sliders)) if group["tonnage_t"] is not None else None,
                    "tonnage_t": group["tonnage_t"],
                }
            )
            parts_render.append((sp, d_part))
            continue

        # Single-part moldability analysis (never sliced into Upper/Lower housings)
        part_out_dir = out_dir / "production_parts" / sp.name
        sp_meta = analyze_single_part_mold(
            sp.mesh,
            material=material,
            out_dir=part_out_dir,
            name=sp.name,
            projection_angle=projection_angle,
            wall_mm=wall_mm,
            export_step=export_step,
            generate_drawings=generate_drawings,
            preferred_pull_axis=sp.pull_axis,
            injection_molding=_matches_resin(sp, material),
        )
        d_aud = sp_meta.pop("_draft_audit")
        if single_largest_audit is None or sp.mesh.volume > single_largest_audit[0].volume:
            single_largest_audit = (sp.mesh, d_aud)
        single_checks.append(sp_meta)
        if sp_meta.get("drawing"):
            drawing_files_merged[sp.name] = sp_meta["drawing"]
        prod_records.append(
            {
                "name": sp.name,
                "role": sp.role,
                "material": sp.material,
                "process": sp.process,
                "routing_mode": "single_part_mold",
                "track_d_eligible": bool(sp.track_d_eligible),
                "enclosure_group": sp.enclosure_group,
                **sp_meta,
            }
        )
        parts_render.append((sp, d_aud))

    factory_mode = "enclosure_groups" if group_results else "solid_part_mold_analysis"
    merged_verif = _production_verification([gres for _, _, _, _, gres in group_results], single_checks, export_step)
    if group_results:
        notes.append("Shell collisions are checked within each enclosure. Use Track C for assembly fit.")

    # Build top-level production_parts_qa.png & factory_dfm_qa.png
    prod_qa_png = _render_production_parts_qa(
        parts_render=parts_render,
        product_type=product_type,
        factory_mode=factory_mode,
        prod_records=prod_records,
        notes=notes,
        out_png=out_dir / "production_parts_qa.png",
    )
    files_merged["production_parts_qa_png"] = str(prod_qa_png)

    top_qa_png = out_dir / "factory_dfm_qa.png"
    if factory_mode == "enclosure_groups":
        primary_res = group_results[0][4]
        src_qa = Path(primary_res.files.get("factory_dfm_qa_png", ""))
        if src_qa.is_file():
            shutil.copy2(src_qa, top_qa_png)
        else:
            shutil.copy2(prod_qa_png, top_qa_png)
        for gname, _, _, _, gres in group_results:
            for dk, dv in gres.drawing_files.items():
                drawing_files_merged[f"{gname}_{dk}"] = dv
            for fk, fv in gres.files.items():
                files_merged.setdefault(fk, fv)
        files_merged["factory_dfm_qa_png"] = str(top_qa_png)

        merged_report = {
            **primary_res.report,
            "mold_tonnage": {**primary_res.report["mold_tonnage"],
                             "scope": group_records[0]["analysis_scope"],
                             "group": group_records[0]["group"],
                             "clamping_tonnage_t": group_records[0]["tonnage_t"]},
            "product": stem,
            "product_type": product_type,
            "factory_mode": factory_mode,
            "enclosure_groups": group_records,
            "production_parts": prod_records,
            "notes": notes,
            "drawings_2d": drawing_files_merged,
            "verification": merged_verif,
        }
    else:
        shutil.copy2(prod_qa_png, top_qa_png)
        files_merged["factory_dfm_qa_png"] = str(top_qa_png)
        max_sp = max(sem_res.parts, key=lambda p: p.mesh.volume)
        if single_largest_audit is None:
            d0 = analyze_draft_and_undercuts(max_sp.mesh, pull_axis=max_sp.pull_axis, min_draft_deg=material.min_draft_deg)
            single_largest_audit = (max_sp.mesh, d0)
        lg_mesh, lg_audit = single_largest_audit
        largest_rec = next((r for r in single_checks if r["name"] == max_sp.name), {})
        merged_report = {
            "product": stem,
            "version": __version__,
            "product_type": product_type,
            "factory_mode": factory_mode,
            "enclosure_groups": [],
            "production_parts": prod_records,
            "notes": notes,
            "material": {"name": material.name, "display_name": material.display_name},
            "mold_tonnage": {
                "selected_axis": largest_rec.get("pull_axis"),
                "world_pull_axis": largest_rec.get("pull_axis"),
                "clamping_tonnage_t": largest_rec.get("tonnage_t"),
            },
            "drawings_2d": drawing_files_merged,
            "verification": merged_verif,
        }

    merged_report.update(ready_for_tooling=False, ready_for_production=False, status=_REVIEW_ONLY,
                         analysis_scope="per_part")
    if sem_res.auto_plan:
        merged_report["auto_plan"] = sem_res.auto_plan
        merged_report["split_volume_delta_mm3"] = sem_res.volume_delta_mm3
    rep_json = out_dir / "factory_dfm_report.json"
    rep_json.write_text(json.dumps(merged_report, indent=2, ensure_ascii=False), encoding="utf-8")
    files_merged["report_json"] = str(rep_json)

    md_lines = [
        f"# Factory DFM Engineering Report (`{stem}` — {product_type})",
        "",
        _REVIEW_ONLY,
        "",
        f"- **Factory Routing Mode**: `{factory_mode}`",
        f"- **Enclosure Groups Run**: `{len(group_records)}` | **Total Production Parts**: `{len(prod_records)}`",
        f"- **STEP** {_step_summary(merged_verif)} | **Drawings** `{merged_verif['drawings_count']}`",
        "",
        "| Part | Role | Material | Process | Analysis | Pull Axis | UC % | Sliders | Tonnage (t) |",
        "| --- | --- | --- | --- | --- | --- | ---: | ---: | ---: |",
    ]
    for r in prod_records:
        uc_s = f"{r['undercut_pct']:.1f}%" if r.get("undercut_pct") is not None else "-"
        sl_s = str(r.get("slider_count")) if r.get("slider_count") is not None else "-"
        tn_s = f"{r['tonnage_t']:.1f}" if r.get("tonnage_t") is not None else "-"
        md_lines.append(
            f"| `{r['name']}` | `{r['role']}` | `{r['material']}` | `{r['process']}` | `{r['analysis_scope']}` | `{r.get('pull_axis')}` | {uc_s} | {sl_s} | {tn_s} |"
        )
    if notes:
        md_lines.extend(["", "## Notes"] + [f"- {nt}" for nt in notes])
    rep_md = out_dir / "factory_dfm_report.md"
    rep_md.write_text("\n".join(md_lines) + "\n", encoding="utf-8")
    files_merged["report_md"] = str(rep_md)

    if factory_mode == "enclosure_groups":
        primary_res = group_results[0][4]
        return FactoryDFMResult(
            upper_mesh=primary_res.upper_mesh,
            lower_mesh=primary_res.lower_mesh,
            skin_mesh=primary_res.skin_mesh,
            draft_pre=primary_res.draft_pre,
            draft_post_upper=primary_res.draft_post_upper,
            draft_post_lower=primary_res.draft_post_lower,
            parting_meta=primary_res.parting_meta,
            packaging_audit=primary_res.packaging_audit,
            injection_meta=primary_res.injection_meta,
            drawing_files=drawing_files_merged,
            parametric_meta=primary_res.parametric_meta,
            verification=merged_verif,
            files=files_merged,
            report=merged_report,
        )
    return FactoryDFMResult(
        upper_mesh=lg_mesh,
        lower_mesh=trimesh.Trimesh(),
        skin_mesh=lg_mesh,
        draft_pre=lg_audit,
        draft_post_upper=lg_audit,
        draft_post_lower=lg_audit,
        parting_meta={},
        packaging_audit={},
        injection_meta={},
        drawing_files=drawing_files_merged,
        parametric_meta={},
        verification=merged_verif,
        files=files_merged,
        report=merged_report,
    )


def run_factory_dfm_pipeline(
    mesh: trimesh.Trimesh,
    out_dir: Path,
    stem: str = "product",
    material_name: str = "PC_ABS",
    wall_mm: Optional[float] = None,
    draft_deg: Optional[float] = None,
    enforce_draft: bool = True,
    parting_mode: str = "silhouette",
    reveal_style: str = "v_groove",
    reveal_width_mm: float = 0.5,
    reveal_depth_mm: float = 0.5,
    add_lip_groove: bool = True,
    packaging_spec: Optional[PackagingSpec] = None,
    auto_packaging: bool = False,
    enable_ribs: bool = True,
    enable_bosses: bool = True,
    enable_snaps: bool = True,
    generate_drawings: bool = True,
    export_step: bool = True,
    export_parametric: bool = True,
    prim_model: Optional[PrimitiveModel] = None,
    pull_axis: Union[str, Tuple[float, float, float], List[float]] = "z",
    projection_angle: str = "third_angle",
    enable_overmold: bool = False,
    overmold_depth_mm: float = 0.9,
    overmold_material: str = "TPE_65A",
    product_type: Optional[str] = None,
    native_parts: Optional[List[Tuple[str, trimesh.Trimesh]]] = None,
) -> FactoryDFMResult:
    """Run complete v0.5 Factory DFM pipeline: Dual-Cone Core, Swept Lip-Groove, SDF Cache, Free-Beam Snaps & JIS/ISO Drawings."""
    norm_ptype = (product_type or "").strip().lower()
    if norm_ptype and norm_ptype != "generic":
        sem_dfm = _run_product_semantic_factory(
            mesh,
            out_dir=out_dir,
            stem=stem,
            product_type=norm_ptype,
            native_parts=native_parts,
            material_name=material_name,
            wall_mm=wall_mm,
            draft_deg=draft_deg,
            enforce_draft=enforce_draft,
            parting_mode=parting_mode,
            reveal_style=reveal_style,
            reveal_width_mm=reveal_width_mm,
            reveal_depth_mm=reveal_depth_mm,
            add_lip_groove=add_lip_groove,
            packaging_spec=packaging_spec,
            auto_packaging=auto_packaging,
            enable_ribs=enable_ribs,
            enable_bosses=enable_bosses,
            enable_snaps=enable_snaps,
            generate_drawings=generate_drawings,
            export_step=export_step,
            export_parametric=export_parametric,
            prim_model=prim_model,
            projection_angle=projection_angle,
            enable_overmold=enable_overmold,
            overmold_depth_mm=overmold_depth_mm,
            overmold_material=overmold_material,
        )
        if sem_dfm is not None:
            return sem_dfm
    out_dir.mkdir(parents=True, exist_ok=True)
    material = get_injection_material(material_name)
    wall = float(wall_mm if wall_mm is not None else material.nominal_wall_mm)
    target_draft = float(draft_deg if draft_deg is not None else max(2.0, material.min_draft_deg))

    base_mesh = mesh.copy()
    base_man = to_manifold(base_mesh)
    if base_man is None:
        trimesh.repair.fill_holes(base_mesh)
        trimesh.repair.fix_normals(base_mesh)
        base_man = to_manifold(base_mesh)
    if base_man is None:
        raise ValueError("Input mesh could not be repaired into a watertight manifold")
    def _keep_significant_manifold(
        man_in: m3d.Manifold,
        min_ratio: float = 0.025,
        min_vol: float = 15.0,
    ) -> Tuple[m3d.Manifold, int]:
        comps = sorted([c for c in man_in.decompose() if c.volume() > 1e-2], key=lambda c: -c.volume())
        if not comps:
            return man_in, 0
        thresh = max(float(min_vol), float(min_ratio) * float(comps[0].volume()))
        kept = [c for c in comps if float(c.volume()) >= thresh]
        if not kept:
            kept = [comps[0]]
        out_m = kept[0] if len(kept) == 1 else m3d.Manifold.compose(kept)
        return out_m, len(kept)

    base_man, base_body_count = _keep_significant_manifold(base_man)
    base_mesh = from_manifold(base_man)
    base_man, base_mesh, preserved_port_cutter, preserved_port_keepout, prehollow_meta = (
        _seal_prehollowed_open_cavity_for_dfm(base_man, base_mesh, wall)
    )
    if len(base_mesh.faces) > 100_000:
        try:
            vs_d, fs_d = fast_simplification.simplify(
                np.asarray(base_mesh.vertices, dtype=np.float64),
                np.asarray(base_mesh.faces, dtype=np.int64),
                target_count=75_000,
                agg=6,
            )
            cand_d = trimesh.Trimesh(vertices=vs_d, faces=fs_d, process=False)
            cand_d.update_faces(cand_d.nondegenerate_faces())
            cand_d.remove_unreferenced_vertices()
            cand_d.merge_vertices()
            man_d = to_manifold(cand_d)
            if man_d is not None and man_d.volume() > 0.90 * base_man.volume():
                man_sig_d, cnt_sig_d = _keep_significant_manifold(man_d)
                if cnt_sig_d > 0 and man_sig_d.volume() > 0.90 * base_man.volume():
                    base_man = man_sig_d
                    base_body_count = cnt_sig_d
                    base_mesh = from_manifold(base_man)
        except Exception:
            pass

    # F0: Pull Axis Evaluation & Alignment + Mold Clamping Tonnage Estimation
    init_axis, auto_axis = _resolve_pull_axis(pull_axis)
    tonnage_meta = evaluate_pull_direction_and_tonnage(
        base_mesh,
        pull_axis=init_axis,
        min_draft_deg=material.min_draft_deg,
        cavity_pressure_mpa=material.cavity_pressure_mpa,
        auto_search=True,
    )
    active_axis = tuple(tonnage_meta["recommended_axis"]) if auto_axis else init_axis
    world_pull_axis = [float(active_axis[0]), float(active_axis[1]), float(active_axis[2])]
    T_to, _ = pull_axis_alignment_matrices(active_axis, center=0.5 * (base_mesh.bounds[0] + base_mesh.bounds[1]))
    T_world_to_mold = np.eye(4, dtype=np.float64)
    if not np.allclose(T_to, np.eye(4)):
        base_mesh = base_mesh.copy().apply_transform(T_to)
        dz_mold = -float(base_mesh.bounds[0, 2])
        base_mesh.apply_translation([0.0, 0.0, dz_mold])
        T_z = np.eye(4, dtype=np.float64)
        T_z[2, 3] = dz_mold
        T_world_to_mold = T_z @ T_to
        tonnage_meta = evaluate_pull_direction_and_tonnage(
            base_mesh,
            pull_axis=(0.0, 0.0, 1.0),
            min_draft_deg=material.min_draft_deg,
            cavity_pressure_mpa=material.cavity_pressure_mpa,
            auto_search=False,
        )
    tonnage_meta["world_pull_axis"] = world_pull_axis
    tonnage_meta["world_to_mold_matrix"] = T_world_to_mold.tolist()
    if not np.allclose(T_world_to_mold, np.eye(4)):
        if preserved_port_cutter is not None:
            preserved_port_cutter = preserved_port_cutter.transform(T_world_to_mold[:3, :])
        if preserved_port_keepout is not None:
            preserved_port_keepout = preserved_port_keepout.transform(T_world_to_mold[:3, :])

    # F1: Initial Parting Surface Extraction (#5)
    parting_init = extract_parting_surface(base_mesh, mode=parting_mode)

    # F2: Draft Audit & Dual-Cone Draft Envelope Reconstruction (#1)
    draft_pre = analyze_draft_and_undercuts(base_mesh, min_draft_deg=material.min_draft_deg)
    if prim_model is not None and len(base_mesh.faces) > 0:
        analyt_area = sum(
            p.area for p in prim_model.patches.values() if p.ptype in ("plane", "cylinder", "cone", "sphere")
        )
        analyt_pct = 100.0 * analyt_area / max(float(base_mesh.area), 1e-9)
    else:
        try:
            m_chk = base_mesh
            if len(base_mesh.faces) > 25000:
                vs_c, fs_c = fast_simplification.simplify(
                    np.asarray(base_mesh.vertices, dtype=np.float64),
                    np.asarray(base_mesh.faces, dtype=np.int64),
                    target_count=12000,
                    agg=4,
                )
                m_chk = trimesh.Trimesh(vertices=vs_c, faces=fs_c, process=False)
                m_chk.fix_normals()
            ang_chk = np.asarray(m_chk.face_adjacency_angles, dtype=np.float64)
            sharp_r = float(np.mean(ang_chk > np.radians(32.0))) if len(ang_chk) > 0 else 1.0
            analyt_pct = 0.0 if sharp_r < 0.06 else 50.0
        except Exception:
            analyt_pct = 50.0

    draft_rec_meta: Dict[str, Any] = {"reconstructed": False, "reason": "disabled", "core_method": "sdf_cached"}
    skin_mesh = base_mesh
    draft_env: Optional[DraftEnvelopeGrid] = None
    if enforce_draft and (draft_pre.zero_draft_pct <= 2.5 and draft_pre.undercut_pct <= 1.2):
        draft_rec_meta = {
            "reconstructed": False,
            "reason": "already_draft_compliant",
            "core_method": "sdf_cached",
        }
    elif enforce_draft:
        skin_cand, draft_rec_meta, env_cand = reconstruct_drafted_solid(
            base_mesh,
            parting=parting_init,
            target_draft_deg=target_draft,
            audit_draft_deg=material.min_draft_deg,
            return_envelope=True,
        )
        is_deep_organic_sculpture = bool(
            draft_pre.undercut_pct >= 14.0
            and analyt_pct < 40.0
            and (float(draft_rec_meta.get("max_dev_mm", 0.0)) > 3.0 or float(draft_rec_meta.get("p95_dev_mm", 0.0)) > 0.90)
        )
        if is_deep_organic_sculpture:
            skin_mesh = base_mesh
            draft_env = None
            draft_rec_meta = {
                **draft_rec_meta,
                "reconstructed": False,
                "reason": "organic_slider_mold_a_surface_preserved",
                "core_method": "sdf_cached",
            }
        elif draft_rec_meta.get("reconstructed") and len(skin_cand.faces) >= 12:
            skin_mesh = skin_cand
            draft_env = env_cand

    skin_stl = out_dir / f"{stem}_skin_canonical.stl"
    skin_mesh.export(str(skin_stl))

    # Re-extract generalized parting contour cleanly onto finalized drafted A-surface
    parting = extract_parting_surface(skin_mesh, mode=parting_mode)

    # F3: Dual-Cone Drafted Core Shelling OR Single-Pass SDFVolumeCache Reuse (eliminates 5x redundant EDT)
    diag = max(float(np.linalg.norm(skin_mesh.extents)), 1.0)
    voxel_mm = float(np.clip(min(wall / 3.5, diag / 190.0), 0.35, 1.1))
    skin_man = to_manifold(skin_mesh)
    assert skin_man is not None
    outer_vol = max(float(skin_man.volume()), 1.0)

    shell_man: Optional[m3d.Manifold] = None
    core_method = "sdf_cached"
    sdf_cache: Optional[SDFVolumeCache] = None

    if draft_env is not None:
        core_man = draft_env.erode_solid_manifold(wall, extra_draft_deg=0.25)
        if core_man is not None and 10.0 < core_man.volume() < outer_vol:
            cand_shell = skin_man - core_man
            if 0.02 * outer_vol < float(cand_shell.volume()) < 0.95 * outer_vol:
                shell_man = cand_shell
                core_method = "dual_cone_drafted_core"

    if shell_man is None:
        sdf_cache = build_sdf_volume_cache(skin_mesh, voxel_mm=voxel_mm, pad_mm=max(4.0, wall + 6.5))
        core_man_sdf = sdf_cache.isosurface_manifold(wall)
        if core_man_sdf is not None and 10.0 < core_man_sdf.volume() < outer_vol:
            cand_shell = skin_man - core_man_sdf
            if 0.02 * outer_vol < float(cand_shell.volume()) < 0.95 * outer_vol:
                shell_man = cand_shell
                core_method = "sdf_cached"

    if shell_man is None:
        shelled_mesh = _python_sdf_shell_fallback(skin_mesh, wall_mm=wall, voxel_mm=voxel_mm, open_bottom=False)
        shell_man = to_manifold(shelled_mesh)
        core_method = "sdf_fallback"

    draft_rec_meta["core_method"] = core_method
    shell_vol = float(shell_man.volume()) if shell_man is not None else 0.0
    has_hollow_cavity = bool(shell_man is not None and 0.02 * outer_vol < shell_vol < 0.95 * outer_vol)
    if not has_hollow_cavity or shell_man is None:
        shell_man = skin_man
        has_hollow_cavity = False

    inner_clip_tongue = build_inner_clip_manifold(
        skin_mesh, inset_mm=0.55 * wall, voxel_mm=voxel_mm, sdf_cache=sdf_cache, draft_envelope=draft_env
    )
    inner_clip_groove = build_inner_clip_manifold(
        skin_mesh, inset_mm=max(0.32 * wall, 0.42 * wall), voxel_mm=voxel_mm, sdf_cache=sdf_cache, draft_envelope=draft_env
    )

    # F4: Contoured Non-Convex Split + Swept Lip-and-Groove + Reveal Groove (#5)
    upper_man, lower_man, split_meta = split_along_parting_surface(shell_man, parting)
    lip_meta: Dict[str, Any] = {"lip_groove_applied": False}
    if add_lip_groove and has_hollow_cavity:
        lower_man, upper_man, lip_meta = apply_parting_lip_groove(
            lower_man,
            upper_man,
            shell_man,
            inner_clip_tongue,
            inner_clip_groove,
            parting,
            outer_mesh=skin_mesh,
            wall_mm=wall,
        )

    reveal_meta: Dict[str, Any] = {"reveal_applied": False}
    if reveal_style and reveal_style.lower() not in ("none", "off"):
        upper_man, lower_man, reveal_meta = apply_reveal_groove(
            upper_man,
            lower_man,
            skin_mesh,
            parting,
            style=reveal_style,
            width_mm=reveal_width_mm,
            depth_mm=reveal_depth_mm,
            wall_mm=wall,
        )

    # F5: Packaging (#3) & Injection-Molding Cored Ribs / Drafted Bosses / Free-Beam Snaps (#2)
    spec = transform_packaging_spec(packaging_spec, T_world_to_mold) if packaging_spec is not None else None
    if spec is None and auto_packaging and has_hollow_cavity:
        spec = auto_generate_packaging_spec(skin_mesh, wall_mm=wall, parting_z=parting.z_mean, product_name=stem)

    keepout_man: Optional[m3d.Manifold] = None
    if spec is not None and spec.components:
        ko_list = [ko for _, ko in build_component_manifolds(spec, extra_inflate_mm=1.0).values()]
        if ko_list:
            keepout_man = ko_list[0] if len(ko_list) == 1 else m3d.Manifold.compose(ko_list)

    port_keepout_man = build_port_keepout_manifold(spec, skin_mesh, margin_mm=3.5)
    if preserved_port_keepout is not None and preserved_port_keepout.volume() > 1e-2:
        port_keepout_man = (
            preserved_port_keepout
            if port_keepout_man is None
            else (port_keepout_man + preserved_port_keepout)
        )

    pack_feat_meta: Dict[str, Any] = {"standoffs_built": 0, "retention_cradles_built": 0, "ports_cut": []}
    if spec is not None and has_hollow_cavity:
        lower_man, upper_man, pack_feat_meta = apply_packaging_features(
            lower_man,
            upper_man,
            inner_clip_tongue,
            spec,
            wall_mm=wall,
            material=material,
            outer_mesh=skin_mesh,
        )

    ribs_lower_meta: Dict[str, Any] = {"ribs_added": 0}
    ribs_upper_meta: Dict[str, Any] = {"ribs_added": 0}
    if enable_ribs and has_hollow_cavity:
        lower_man, ribs_lower_meta = synthesize_stiffening_ribs(
            lower_man,
            skin_mesh,
            inner_clip_tongue,
            keepout_man,
            parting,
            is_upper=False,
            wall_mm=wall,
            material=material,
            sdf_cache=sdf_cache,
            draft_envelope=draft_env,
        )
        upper_man, ribs_upper_meta = synthesize_stiffening_ribs(
            upper_man,
            skin_mesh,
            inner_clip_tongue,
            keepout_man,
            parting,
            is_upper=True,
            wall_mm=wall,
            material=material,
            sdf_cache=sdf_cache,
            draft_envelope=draft_env,
        )

    boss_meta: Dict[str, Any] = {"bosses_placed": 0}
    if enable_bosses and has_hollow_cavity:
        lower_man, upper_man, boss_meta = synthesize_injection_bosses(
            lower_man,
            upper_man,
            skin_mesh,
            inner_clip_tongue,
            keepout_man,
            parting,
            wall_mm=wall,
            material=material,
            port_keepout_man=port_keepout_man,
        )

    snap_meta: Dict[str, Any] = {"snaps_placed": 0, "free_beam_verified": False}
    if enable_snaps and has_hollow_cavity:
        lower_man, upper_man, snap_meta = synthesize_cantilever_snap_fits(
            lower_man,
            upper_man,
            skin_mesh,
            inner_clip_tongue,
            keepout_man,
            parting,
            wall_mm=wall,
            material=material,
            boss_xy=boss_meta.get("boss_xy_locations"),
            port_keepout_man=port_keepout_man,
        )

    # Final safety trim: re-apply interior-clipped packaging nominal + port subtracts & enforce zero shell overlap
    if spec is not None:
        for nm, _ in build_component_manifolds(spec).values():
            nm_trim = nm ^ inner_clip_tongue
            if nm_trim.volume() > 1e-4:
                lower_man = lower_man - nm_trim
                upper_man = upper_man - nm_trim
        for p in spec.ports:
            c = _port_cutter_manifold(p, skin_mesh)
            if c is not None:
                lower_man = lower_man - c
                upper_man = upper_man - c

    if preserved_port_cutter is not None and preserved_port_cutter.volume() > 1e-2:
        upper_man = upper_man - preserved_port_cutter
        lower_man = lower_man - preserved_port_cutter

    ov_final = float((upper_man ^ lower_man).volume())
    if ov_final > 1e-6:
        upper_man = upper_man - lower_man

    upper_man, u_body_count = _keep_significant_manifold(upper_man, min_ratio=0.025, min_vol=15.0)
    lower_man, l_body_count = _keep_significant_manifold(lower_man, min_ratio=0.025, min_vol=15.0)

    # F5.5: Stage 5E 2K Soft-Touch TPE/TPU Overmolding Grip Synthesis
    overmold_parts: List[Tuple[str, trimesh.Trimesh]] = []
    overmold_meta: Dict[str, Any] = {"overmolding_applied": False}
    if enable_overmold:
        upper_man, lower_man, om_mans, overmold_meta = synthesize_2k_overmold_grip(
            upper_man=upper_man,
            lower_man=lower_man,
            full_shell_man=shell_man,
            outer_skin_mesh=skin_mesh,
            parting=parting,
            wall_mm=wall,
            overmold_depth_mm=overmold_depth_mm,
            elastomer_name=overmold_material,
            sdf_cache=sdf_cache,
            draft_envelope=draft_env,
            port_keepout_man=port_keepout_man,
        )
        for om_name, om_man in om_mans:
            overmold_parts.append((om_name, from_manifold(om_man)))

    upper_mesh = from_manifold(upper_man)
    lower_mesh = from_manifold(lower_man)
    for idx_m, m_raw in enumerate((upper_mesh, lower_mesh)):
        m_cand = m_raw.copy()
        m_cand.update_faces(m_cand.nondegenerate_faces(height=1e-8))
        m_cand.remove_unreferenced_vertices()
        m_cand.fix_normals()
        if m_cand.is_watertight and len(m_cand.faces) >= 12:
            if idx_m == 0:
                upper_mesh = m_cand
            else:
                lower_mesh = m_cand

    # F6: Quantitative Verification & Post-Feature Draft / Slider Audit
    shell_ov = float((upper_man ^ lower_man).volume())
    om_collision_mm3 = float(overmold_meta.get("max_tpe_collision_mm3", 0.0)) if overmold_meta.get("overmolding_applied") else 0.0
    max_total_collision = max(shell_ov, om_collision_mm3)
    pack_audit = (
        audit_packaging({"Upper_Housing": upper_man, "Lower_Housing": lower_man}, spec, outer_solid_man=skin_man)
        if spec is not None
        else {"component_count": 0, "all_hard_collision_free": True, "max_hard_collision_mm3": 0.0}
    )
    draft_post_upper = analyze_draft_and_undercuts(upper_mesh, min_draft_deg=material.min_draft_deg)
    draft_post_lower = analyze_draft_and_undercuts(lower_mesh, min_draft_deg=material.min_draft_deg)
    surf_split_upper = split_draft_by_surface(draft_post_upper, upper_mesh, skin_mesh, wall)
    surf_split_lower = split_draft_by_surface(draft_post_lower, lower_mesh, skin_mesh, wall)

    # F7: Export STLs, GLBs, Parametric CAD Script (#6B), Analytical/Shared-Edge STEP & 2D Drawings (#6A)
    files: Dict[str, str] = {"skin_canonical_stl": str(skin_stl)}
    parts_dir = out_dir / "parts"
    parts_dir.mkdir(parents=True, exist_ok=True)
    up_stl = parts_dir / "Upper_Housing.stl"
    lo_stl = parts_dir / "Lower_Housing.stl"
    upper_mesh.export(str(up_stl))
    lower_mesh.export(str(lo_stl))
    files["upper_stl"] = str(up_stl)
    files["lower_stl"] = str(lo_stl)
    for om_name, om_mesh in overmold_parts:
        om_stl = parts_dir / f"{om_name}.stl"
        om_mesh.export(str(om_stl))
        files[f"overmold_{om_name.lower()}_stl"] = str(om_stl)

    comp_meshes: List[Tuple[str, trimesh.Trimesh]] = []
    if spec is not None:
        files["packaging_spec_json"] = str(save_packaging_spec(spec, out_dir / "packaging_spec.json"))
        for cname, (nm_man, _) in build_component_manifolds(spec).items():
            cm = from_manifold(nm_man)
            cm.export(str(parts_dir / f"Comp_{cname}.stl"))
            comp_meshes.append((cname, cm))

    sc_assm = trimesh.Scene()
    sc_exp = trimesh.Scene()
    exp_shift = max(0.32 * float(skin_mesh.extents[2]), 18.0)

    def _add_glb(scene_obj, m_in: trimesh.Trimesh, rgba: List[int], shift_z: float, name: str):
        ms = m_in.copy()
        if abs(shift_z) > 1e-6:
            ms.apply_translation([0.0, 0.0, shift_z])
        ms.apply_scale(0.001)
        ms.visual.face_colors = np.tile(rgba, (len(ms.faces), 1))
        scene_obj.add_geometry(ms, node_name=name, geom_name=name)

    _add_glb(sc_assm, upper_mesh, [51, 122, 209, 255], 0.0, "Upper_Housing")
    _add_glb(sc_assm, lower_mesh, [214, 128, 46, 255], 0.0, "Lower_Housing")
    _add_glb(sc_exp, upper_mesh, [51, 122, 209, 255], exp_shift, "Upper_Housing")
    _add_glb(sc_exp, lower_mesh, [214, 128, 46, 255], -0.5 * exp_shift, "Lower_Housing")
    for cname, cm in comp_meshes:
        _add_glb(sc_assm, cm, [30, 184, 112, 180], 0.0, f"Comp_{cname}")
        _add_glb(sc_exp, cm, [30, 184, 112, 255], 0.0, f"Comp_{cname}")
    for om_name, om_mesh in overmold_parts:
        _add_glb(sc_assm, om_mesh, [55, 65, 81, 255], 0.0, om_name)
        _add_glb(sc_exp, om_mesh, [55, 65, 81, 255], 0.15 * exp_shift, om_name)

    glb_a = out_dir / "factory_assembled.glb"
    glb_e = out_dir / "factory_exploded.glb"
    sc_assm.export(str(glb_a))
    sc_exp.export(str(glb_e))
    files["assembled_glb"] = str(glb_a)
    files["exploded_glb"] = str(glb_e)

    # The revolved fit represents only a plain housing with a planar split.
    parametric_meta: Dict[str, Any] = {}
    rev_prof_rz: Optional[List[Tuple[float, float]]] = None
    if export_parametric:
        parametric_meta = export_parametric_cad_script(
            mesh=skin_mesh,
            out_script=out_dir / f"{stem}_parametric_cad.py",
            stem=stem,
            material=material,
            wall_mm=wall,
            draft_deg=target_draft,
            parting=parting,
            skin_stl_path=skin_stl,
            packaging=spec,
            boss_meta=boss_meta,
            snap_meta=snap_meta,
            prim_model=prim_model,
        )
        files["parametric_script"] = str(parametric_meta["script_path"])
        rev_prof_rz = parametric_meta.get("revolved_profile_rz")
    else:
        from .parametric_export import extract_revolved_profile_rz

        rev_prof_rz = extract_revolved_profile_rz(skin_mesh, n_slices=32)

    ocp_upper, ocp_lower = None, None
    if (rev_prof_rz is not None and spec is None and parting.mode == "planar"
            and not lip_meta["lip_groove_applied"] and not reveal_meta["reveal_applied"]
            and not (enable_ribs or enable_bosses or enable_snaps or overmold_parts)):
        ocp_upper, ocp_lower = build_revolved_ocp_halves(
            rev_prof_rz,
            (float(parting.center_xy[0]), float(parting.center_xy[1])),
            wall_mm=wall,
            parting_z_mm=float(parting.z_mean),
        )

    # One expected solid per housing, packaging component and overmold pad.
    step_valid: Optional[bool] = None
    step_solids: Optional[int] = None
    step_expected = 2 + len(comp_meshes) + len(overmold_parts) if export_step else None
    volumes = {}
    use_rev_step = ocp_upper is not None and ocp_lower is not None
    if export_step:
        step_valid, step_solids = False, 0
        step_path = out_dir / f"{stem}_factory_dfm.step"
        asm = cq.Assembly(name=stem)
        if use_rev_step:
            asm.add(cq.Shape(ocp_upper), name="Upper_Housing", color=cq.Color(0.20, 0.48, 0.82, 1.0))
            asm.add(cq.Shape(ocp_lower), name="Lower_Housing", color=cq.Color(0.84, 0.50, 0.18, 1.0))
        else:
            for pname, m_obj, rgba in [
                ("Upper_Housing", upper_mesh, (0.20, 0.48, 0.82, 1.0)),
                ("Lower_Housing", lower_mesh, (0.84, 0.50, 0.18, 1.0)),
            ]:
                sol = _mesh_to_ocp_solid(m_obj, max_tris=4600)
                if sol is not None:
                    asm.add(cq.Shape(sol), name=pname, color=cq.Color(*rgba))
        for cname, cm in comp_meshes:
            sol_c = _mesh_to_ocp_solid(cm, max_tris=900)
            if sol_c is not None:
                asm.add(cq.Shape(sol_c), name=f"Comp_{cname}", color=cq.Color(0.12, 0.72, 0.44, 0.85))
        for om_name, om_mesh in overmold_parts:
            sol_om = _mesh_to_ocp_solid(om_mesh, max_tris=900)
            if sol_om is not None:
                asm.add(cq.Shape(sol_om), name=om_name, color=cq.Color(0.22, 0.25, 0.32, 1.0))
        if len(asm.children) > 0:
            asm.export(str(step_path), exportType="STEP")
            files["step"] = str(step_path)

            sources = {"Upper_Housing": upper_mesh, "Lower_Housing": lower_mesh,
                       **{f"Comp_{n}": m for n, m in comp_meshes}, **dict(overmold_parts)}
            step_valid, step_solids, volumes = _step_readback(step_path, asm, sources)

    # Automated A3 2D Engineering Drawings (#6A)
    drawing_files: Dict[str, Dict[str, Any]] = {}
    if generate_drawings:
        dwg_dir = out_dir / "drawings_2d"
        dfm_summary_txt = {
            "parting_mode": parting.mode,
            "reveal_style": reveal_meta["style"] if reveal_meta["reveal_applied"] else "none",
            "lip_groove_applied": bool(lip_meta.get("lip_groove_applied", False)),
            "lip_height_mm": float(lip_meta.get("lip_height_mm", 1.2)),
            "lip_xy_clearance_mm": float(lip_meta.get("xy_clearance_mm", 0.15)),
            "lip_z_clearance_mm": float(lip_meta.get("z_clearance_mm", 0.25)),
            "clamping_tonnage_t": tonnage_meta.get("clamping_tonnage_t"),
            "snap_strain_pct": snap_meta.get("mechanics", {}).get("bending_strain_pct"),
        }

        d_up = generate_engineering_drawing(
            upper_mesh,
            out_prefix=dwg_dir / f"{stem}_Upper_Housing",
            part_name=f"{stem} - Upper Housing",
            part_number=f"{stem.upper()}-01",
            material=material,
            wall_mm=wall,
            draft_audit=draft_post_upper,
            ctq_features=boss_meta,
            ocp_shape=ocp_upper,
            dfm_summary=dfm_summary_txt,
            projection_angle=projection_angle,
        )
        d_lo = generate_engineering_drawing(
            lower_mesh,
            out_prefix=dwg_dir / f"{stem}_Lower_Housing",
            part_name=f"{stem} - Lower Housing",
            part_number=f"{stem.upper()}-02",
            material=material,
            wall_mm=wall,
            draft_audit=draft_post_lower,
            ctq_features={**boss_meta, **pack_feat_meta},
            ocp_shape=ocp_lower,
            dfm_summary=dfm_summary_txt,
            projection_angle=projection_angle,
        )
        drawing_files["upper_housing"] = d_up
        drawing_files["lower_housing"] = d_lo
        files["drawing_upper_pdf"] = d_up["pdf"]
        files["drawing_upper_dxf"] = d_up["dxf"]
        files["drawing_lower_pdf"] = d_lo["pdf"]
        files["drawing_lower_dxf"] = d_lo["dxf"]

    all_om_watertight = all(om.is_watertight for _, om in overmold_parts) if overmold_parts else True
    u_final_cnt = len(upper_man.decompose())
    l_final_cnt = len(lower_man.decompose())
    max_allowed_bodies = max(1, int(base_body_count) * 2)
    verification = {
        "all_watertight": bool(upper_mesh.is_watertight and lower_mesh.is_watertight and all_om_watertight),
        "all_single_component": bool(1 <= u_final_cnt <= max_allowed_bodies and 1 <= l_final_cnt <= max_allowed_bodies),
        "base_body_count": int(base_body_count),
        "upper_body_count": int(u_final_cnt),
        "lower_body_count": int(l_final_cnt),
        "max_collision_mm3": round(max_total_collision, 6),
        "collision_free": bool(max_total_collision < 0.05),
        "packaging_collision_free": bool(pack_audit.get("all_hard_collision_free", True)),
        "has_hollow_cavity": has_hollow_cavity,
        "overmold_pads": len(overmold_parts),
        "overmold_collision_free": bool(om_collision_mm3 < 0.05),
        "step_valid": step_valid,
        "step_solids": step_solids,
        "step_expected_solids": step_expected,
        "step_volume_comparison": volumes,
        "max_abs_step_volume_delta_pct": _max_volume_delta(volumes),
        "step_representation": ("revolved_profile_fit" if use_rev_step else "faceted_mesh_proxy") if export_step else None,
        "drawings_count": len(drawing_files),
    }

    inj_summary = {
        "ribs_lower": ribs_lower_meta,
        "ribs_upper": ribs_upper_meta,
        "ribs_total_added": int(ribs_lower_meta.get("ribs_added", 0)) + int(ribs_upper_meta.get("ribs_added", 0)),
        "rib_wall_ratio": ribs_lower_meta.get("rib_wall_ratio", min(0.55, material.max_rib_wall_ratio)),
        "bosses": boss_meta,
        "snaps": snap_meta,
        "packaging_features": pack_feat_meta,
    }
    parting_summary = {
        "split": split_meta,
        "lip_groove": lip_meta,
        "reveal": reveal_meta,
    }

    report = {
        "product": stem,
        "status": _REVIEW_ONLY,
        "analysis_scope": "injection_scenario",
        "ready_for_production": False,
        "ready_for_tooling": False,
        "version": __version__,
        "material": {
            "name": material.name,
            "display_name": material.display_name,
            "shrinkage_pct": material.shrinkage_pct,
            "cavity_pressure_mpa": material.cavity_pressure_mpa,
            "default_surface_finish": material.default_surface_finish,
            "allowable_strain_pct": material.allowable_strain_pct,
        },
        "wall_mm": round(wall, 3),
        "prehollow_normalization": prehollow_meta,
        "mold_tonnage": tonnage_meta,
        "draft_reconstruction": draft_rec_meta,
        "draft_pre": draft_pre.to_summary_dict(),
        "draft_post_upper": {**draft_post_upper.to_summary_dict(), "surface_split": surf_split_upper},
        "draft_post_lower": {**draft_post_lower.to_summary_dict(), "surface_split": surf_split_lower},
        "parting": parting_summary,
        "packaging_audit": pack_audit,
        "injection_dfm": inj_summary,
        "overmolding": overmold_meta,
        "parametric_cad": parametric_meta,
        "drawings_2d": drawing_files,
        "verification": verification,
    }

    if norm_ptype and norm_ptype not in ("auto", "generic"):
        report.update(product_type=norm_ptype, factory_mode="generic", semantic_fallback=True)
    qa_png = _render_factory_qa(
        skin_pre=base_mesh,
        draft_pre=draft_pre,
        upper_mesh=upper_mesh,
        lower_mesh=lower_mesh,
        draft_upper=draft_post_upper,
        parting=parting,
        comp_meshes=comp_meshes,
        report=report,
        out_png=out_dir / "factory_dfm_qa.png",
        overmold_parts=overmold_parts,
    )
    files["factory_dfm_qa_png"] = str(qa_png)

    rep_json = out_dir / "factory_dfm_report.json"
    rep_json.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    files["report_json"] = str(rep_json)

    md_lines = [
        f"# Factory DFM Engineering Report (`{stem}` — v{__version__})",
        "",
        _REVIEW_ONLY,
        "",
        "Injection scenario only. Confirm the material, process and design with the supplier.",
        "",
        f"- **Resin / Finish / Tolerance**: `{material.display_name}` | `{material.default_surface_finish}` | `{material.general_tolerance_std}` (Shrinkage `{material.shrinkage_pct}%`, Cavity `{material.cavity_pressure_mpa} MPa`)",
        f"- **Clamping Tonnage**: `{tonnage_meta.get('clamping_tonnage_t', 0.0):.2f} TON` (`Projected Area {tonnage_meta.get('projected_area_cm2', 0.0):.2f} cm²`, Pull Axis `{tonnage_meta.get('selected_axis')}`)",
        f"- **Nominal Wall Thickness**: `{wall:.2f} mm` (`{core_method}`) | **Cavities**: `{has_hollow_cavity}`",
        f"- **#1 Draft Audit**: Pre Zero-Draft `{draft_pre.zero_draft_pct:.1f}%` (UC `{draft_pre.undercut_pct:.1f}%`) -> Post Upper `{draft_post_upper.zero_draft_pct:.1f}%` (UC `{draft_post_upper.undercut_pct:.1f}%`, {len(draft_post_upper.sliders)} sliders/lifters) | Lower `{draft_post_lower.zero_draft_pct:.1f}%` (UC `{draft_post_lower.undercut_pct:.1f}%`, {len(draft_post_lower.sliders)} sliders/lifters)",
        f"- **#1 Surface Split (A-Surface vs B-Side)**: A-surface Zero-Draft Upper/Lower `{surf_split_upper['a_surface_zero_draft_pct']:.1f}%` / `{surf_split_lower['a_surface_zero_draft_pct']:.1f}%` | B-side Zero-Draft `{surf_split_upper['b_side_zero_draft_pct']:.1f}%` / `{surf_split_lower['b_side_zero_draft_pct']:.1f}%`",
        f"- **#2 Injection DFM**: Ribs `{inj_summary['ribs_total_added']}` (`t/wall={inj_summary['rib_wall_ratio']}`, coring `{ribs_lower_meta.get('intersection_coring_nodes', 0)}`), Bosses `{boss_meta.get('bosses_placed', 0)}`, Snap-Fits `{snap_meta.get('snaps_placed', 0)}` (free_beam=`{snap_meta.get('free_beam_verified', False)}`, strain `{snap_meta.get('mechanics', {}).get('bending_strain_pct', 0.0)}%`, SF `{snap_meta.get('mechanics', {}).get('safety_factor', 0.0)}`)",
        f"- **#3 Packaging**: Components `{pack_audit.get('component_count', 0)}`, Max Collision `{pack_audit.get('max_hard_collision_mm3', 0.0):.5f} mm³`, Standoffs `{pack_feat_meta.get('standoffs_built', 0)}`, Ports `{len(pack_feat_meta.get('ports_cut', []))}`",
        f"- **#5 Parting & Reveal**: Mode `{parting.mode}` (wave ΔZ `{2*parting.z_amplitude_mm:.2f} mm`), Lip-Groove `{lip_meta.get('lip_groove_applied')}`, Reveal `{reveal_meta.get('style', 'none')}`",
        (
            f"- **#5.5 2K Overmolding**: `{overmold_meta.get('elastomer')}` ({overmold_meta.get('shore_hardness')}), Recess `{overmold_meta.get('recess_depth_mm')} mm`, Pads `{overmold_meta.get('pads_count')}`, Pins `{overmold_meta.get('interlock_pins_added')}`, Mass `{overmold_meta.get('tpe_est_mass_g')} g`, Collision `{overmold_meta.get('max_tpe_collision_mm3', 0.0):.5f} mm³`"
            if overmold_meta.get("overmolding_applied")
            else f"- **#5.5 2K Overmolding**: `not enabled`"
        ),
        f"- **#6 CAD & 2D Drawings** Parametric concept `{parametric_meta.get('parametric_tier', 'skipped')}`, A3 Drawings (`{projection_angle}`, `{drawing_files.get('upper_housing', {}).get('projection_method', 'n/a')}`).",
        f"- **STEP** {_step_summary(verification)}",
    ]
    rep_md = out_dir / "factory_dfm_report.md"
    rep_md.write_text("\n".join(md_lines) + "\n", encoding="utf-8")
    files["report_md"] = str(rep_md)

    return FactoryDFMResult(
        upper_mesh=upper_mesh,
        lower_mesh=lower_mesh,
        skin_mesh=skin_mesh,
        draft_pre=draft_pre,
        draft_post_upper=draft_post_upper,
        draft_post_lower=draft_post_lower,
        parting_meta=parting_summary,
        packaging_audit=pack_audit,
        injection_meta=inj_summary,
        drawing_files=drawing_files,
        parametric_meta=parametric_meta,
        verification=verification,
        files=files,
        report=report,
    )
