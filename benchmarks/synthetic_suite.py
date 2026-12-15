"""Synthetic CAD ground-truth benchmark suite with realistic Tripo degradation simulator."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any, Dict, Tuple

import cadquery as cq
import numpy as np
from scipy.spatial import cKDTree
import trimesh

from tripo_prod.alignment import align_and_symmetrize
from tripo_prod.config import get_preset_config
from tripo_prod.pipeline import optimize_tripo_model
from tripo_prod.preprocess import from_manifold, to_manifold


def _export_cq_uniform_mesh(workplane: cq.Workplane, tmp_stl: Path, target_edge_mm: float) -> trimesh.Trimesh:
    cq.exporters.export(workplane, str(tmp_stl), tolerance=0.05, angularTolerance=0.10)
    raw = trimesh.load(str(tmp_stl), force="mesh")
    raw.merge_vertices()
    man = to_manifold(raw)
    if man is None:
        raise RuntimeError("CadQuery ground truth is not manifold")
    man = man.refine_to_length(target_edge_mm)
    mesh = from_manifold(man)
    mesh.apply_translation([0.0, 0.0, -float(mesh.bounds[0, 2])])
    return mesh


def _simulate_tripo_degradation(
    gt_mesh: trimesh.Trimesh,
    out_glb: Path,
    seed: int = 42,
    noise_mm: float = 0.22,
    asymmetry_mm: float = 0.65,
    yaw_deg: float = 14.0,
    tilt_deg: float = 3.2,
) -> trimesh.Trimesh:
    """Apply realistic Tripo-style artifacts: ripple noise, asymmetric warp, yaw/tilt, UV split, debris, Y-up GLB."""
    rng = np.random.default_rng(seed)
    m = gt_mesh.copy()

    # 1. Low-frequency wavy warp + asymmetric X drift + high-frequency orange-peel normal noise
    v = m.vertices.copy()
    vn = m.vertex_normals
    diag = float(np.linalg.norm(m.extents))
    wave = 0.18 * (np.sin(0.09 * v[:, 0]) * np.cos(0.11 * v[:, 1]) + 0.6 * np.sin(0.08 * v[:, 2]))
    asym = np.where(v[:, 0] > 0, asymmetry_mm * (0.5 + 0.5 * np.sin(0.05 * v[:, 2])), 0.0)
    hf_noise = rng.normal(0.0, noise_mm, size=len(v))
    v = v + (wave + hf_noise)[:, None] * vn
    v[:, 0] += asym
    m.vertices = v

    # Guard against accidental degenerate triangles after noise
    m.fix_normals()
    # Apply 1 pass slight edge softening (like Tripo SDF/VAE discretization)
    v_smooth = m.vertices.copy()
    edges = m.edges_unique
    if len(edges) > 0:
        acc = np.zeros_like(v_smooth)
        cnt = np.zeros(len(v_smooth), dtype=np.float64)
        np.add.at(acc, edges[:, 0], v_smooth[edges[:, 1]])
        np.add.at(acc, edges[:, 1], v_smooth[edges[:, 0]])
        np.add.at(cnt, edges[:, 0], 1.0)
        np.add.at(cnt, edges[:, 1], 1.0)
        nbr_avg = np.divide(acc, np.maximum(cnt[:, None], 1.0))
        m.vertices = 0.82 * v_smooth + 0.18 * nbr_avg
        m.fix_normals()

    # 2. Yaw + tilt + translation skew
    Rz = trimesh.transformations.rotation_matrix(np.radians(yaw_deg), [0.0, 0.0, 1.0])
    Rx = trimesh.transformations.rotation_matrix(np.radians(tilt_deg), [1.0, 0.0, 0.0])
    m.apply_transform(Rz @ Rx)
    m.apply_translation([8.0, -5.0, 4.0])

    # 3. Tiny floating debris island + UV vertex splitting + unit normalization + Z->Y glTF conversion
    debris = trimesh.creation.icosphere(subdivisions=1, radius=max(1.2, 0.008 * diag))
    debris.apply_translation([m.bounds[1, 0] + 0.06 * diag, 0.0, m.bounds[0, 2] + 0.2 * m.extents[2]])
    degraded_mm = trimesh.util.concatenate([m, debris])
    degraded_mm.unmerge_vertices()

    # Normalize into [-0.5, 0.5] and rotate Z-up -> Y-up (-90 deg around X) like Tripo GLB output
    out = degraded_mm.copy()
    max_e = float(np.max(out.extents))
    out.apply_translation(-0.5 * (out.bounds[0] + out.bounds[1]))
    out.apply_scale(1.0 / max_e)
    out.apply_transform(trimesh.transformations.rotation_matrix(-np.pi / 2.0, [1.0, 0.0, 0.0]))
    out_glb.parent.mkdir(parents=True, exist_ok=True)
    out.export(str(out_glb))
    return m


def _chamfer_to_gt(pred: trimesh.Trimesh, gt: trimesh.Trimesh) -> Tuple[float, float]:
    """Compute minimum shape-fidelity bidirectional surface Chamfer across valid 90-deg canonical Z rotations."""
    p_b = gt.copy()
    p_b.apply_translation([-0.5 * (p_b.bounds[0, 0] + p_b.bounds[1, 0]), -0.5 * (p_b.bounds[0, 1] + p_b.bounds[1, 1]), -p_b.bounds[0, 2]])
    pts_b, _ = trimesh.sample.sample_surface(p_b, 5000, seed=1)
    tree_b = cKDTree(pts_b)

    best_c, best_p95 = 1e9, 1e9
    for k in range(4):
        p_a = pred.copy()
        if k > 0:
            p_a.apply_transform(trimesh.transformations.rotation_matrix(k * np.pi / 2.0, [0.0, 0.0, 1.0]))
        p_a.apply_translation([-0.5 * (p_a.bounds[0, 0] + p_a.bounds[1, 0]), -0.5 * (p_a.bounds[0, 1] + p_a.bounds[1, 1]), -p_a.bounds[0, 2]])
        # Skip 90/270 deg if bounding box extents clearly mismatch GT XY aspect ratio
        if abs(p_a.extents[0] - p_b.extents[0]) + abs(p_a.extents[1] - p_b.extents[1]) > 0.25 * (p_b.extents[0] + p_b.extents[1]):
            continue
        pts_a, _ = trimesh.sample.sample_surface(p_a, 5000, seed=1)
        d1, _ = tree_b.query(pts_a, k=1)
        d2, _ = cKDTree(pts_a).query(pts_b, k=1)
        c = float(0.5 * (np.mean(d1) + np.mean(d2)))
        p95 = float(max(np.percentile(d1, 95), np.percentile(d2, 95)))
        if c < best_c:
            best_c, best_p95 = c, p95
    return best_c, best_p95


def build_synthetic_products(work_dir: Path) -> Dict[str, Dict[str, Any]]:
    """Build 3 exact CadQuery ground-truth industrial products."""
    work_dir.mkdir(parents=True, exist_ok=True)
    specs = {}

    # 1. Smart Speaker Dock (hard-surface: chamfered body + front speaker ring + top dial)
    speaker_ring = (
        cq.Workplane("XZ")
        .workplane(offset=-40.0)
        .center(0.0, 48.0)
        .cylinder(10.0, 20.0, centered=(True, True, False))
    )
    p1 = (
        cq.Workplane("XY")
        .box(110.0, 80.0, 95.0, centered=(True, True, False))
        .edges("|Z")
        .chamfer(8.0)
        .faces(">Z")
        .workplane()
        .cylinder(15.0, 26.0, centered=(True, True, False))
        .faces(">Z")
        .workplane()
        .cylinder(8.0, 14.0, centered=(True, True, False))
        .union(speaker_ring)
    )
    gt1 = _export_cq_uniform_mesh(p1, work_dir / "gt_speaker.stl", target_edge_mm=2.5)
    glb1 = work_dir / "smart_speaker_dock_tripo.glb"
    _simulate_tripo_degradation(gt1, glb1, seed=101, noise_mm=0.22, asymmetry_mm=0.65, yaw_deg=14.0, tilt_deg=3.0)
    specs["smart_speaker_dock"] = {
        "gt": gt1,
        "glb": glb1,
        "preset": "hard-surface",
        "overrides": {
            "target_height_mm": float(gt1.extents[2]),
            "exports": ("glb", "stl", "step"),
        },
    }

    # 2. Ergonomic Vessel (hybrid: smooth organic lofted body + flat circular base + precision cylinder neck)
    p2 = (
        cq.Workplane("XY")
        .circle(36.0)
        .workplane(offset=65.0)
        .circle(54.0)
        .workplane(offset=65.0)
        .circle(28.0)
        .loft(ruled=False)
        .faces(">Z")
        .workplane()
        .cylinder(30.0, 22.0, centered=(True, True, False))
    )
    gt2 = _export_cq_uniform_mesh(p2, work_dir / "gt_vessel.stl", target_edge_mm=3.0)
    glb2 = work_dir / "ergonomic_vessel_tripo.glb"
    _simulate_tripo_degradation(gt2, glb2, seed=202, noise_mm=0.26, asymmetry_mm=0.55, yaw_deg=22.0, tilt_deg=2.5)
    specs["ergonomic_vessel"] = {
        "gt": gt2,
        "glb": glb2,
        "preset": "hybrid",
        "overrides": {
            "target_height_mm": float(gt2.extents[2]),
            "shell_wall_mm": 3.0,
            "open_bottom": True,
            "exports": ("glb", "stl", "step"),
        },
    }

    # 3. Cantilever Stool (hybrid furniture: curved ergonomic seat + symmetric tubular legs)
    seat = (
        cq.Workplane("XY")
        .workplane(offset=410.0)
        .box(380.0, 320.0, 32.0, centered=(True, True, False))
        .edges("|Z")
        .fillet(28.0)
    )
    leg_r = 16.0
    leg_fl = cq.Workplane("XY").center(-130.0, -110.0).cylinder(420.0, leg_r, centered=(True, True, False))
    leg_fr = cq.Workplane("XY").center(130.0, -110.0).cylinder(420.0, leg_r, centered=(True, True, False))
    leg_bl = cq.Workplane("XY").center(-130.0, 110.0).cylinder(420.0, leg_r, centered=(True, True, False))
    leg_br = cq.Workplane("XY").center(130.0, 110.0).cylinder(420.0, leg_r, centered=(True, True, False))
    p3 = seat.union(leg_fl).union(leg_fr).union(leg_bl).union(leg_br)
    gt3 = _export_cq_uniform_mesh(p3, work_dir / "gt_stool.stl", target_edge_mm=7.0)
    glb3 = work_dir / "cantilever_stool_tripo.glb"
    _simulate_tripo_degradation(gt3, glb3, seed=303, noise_mm=0.45, asymmetry_mm=1.1, yaw_deg=-18.0, tilt_deg=2.0)
    specs["cantilever_stool"] = {
        "gt": gt3,
        "glb": glb3,
        "preset": "hybrid",
        "overrides": {
            "target_height_mm": float(gt3.extents[2]),
            "exports": ("glb", "stl", "step"),
        },
    }
    return specs


def run_synthetic_suite(out_root: Path) -> Dict[str, Any]:
    """Run all 3 synthetic benchmarks and assert quantitative optimization gates."""
    out_root.mkdir(parents=True, exist_ok=True)
    specs = build_synthetic_products(out_root / "_inputs")
    summary: Dict[str, Any] = {}

    for name, spec in specs.items():
        cfg = get_preset_config(spec["preset"], **spec["overrides"])
        res = optimize_tripo_model(spec["glb"], out_root / name, config=cfg, preset=spec["preset"])
        rep = res.report

        # Compare degraded (aligned to canonical frame) vs optimized render mesh against CAD Ground Truth
        from tripo_prod.preprocess import load_and_preprocess

        deg_work, _ = load_and_preprocess(spec["glb"], cfg)
        deg_aligned, _ = align_and_symmetrize(
            deg_work, get_preset_config(spec["preset"], symmetry="off", seat_ground=True)
        )
        gt_chamfer_before, gt_p95_before = _chamfer_to_gt(deg_aligned, spec["gt"])
        gt_chamfer_after, gt_p95_after = _chamfer_to_gt(res.mesh_render, spec["gt"])

        summary[name] = {
            "mode": rep["resolved_mode"],
            "time_s": round(rep["total_time_s"], 2),
            "watertight": rep["stage5_engineering"]["watertight"],
            "nni_before_deg": round(rep["stage3_denoising"]["nni_deg_rms_before"], 3),
            "nni_after_deg": round(rep["stage4_primitives"].get("final_nni_deg_rms", rep["stage3_denoising"]["nni_deg_rms_after"]), 3),
            "nni_reduction_pct": round(rep["stage4_primitives"].get("final_nni_reduction_pct", rep["stage3_denoising"]["nni_reduction_pct"]), 1),
            "sym_before_mm": round(rep["stage2_alignment"]["pre_sym_mean_dist_mm"], 3),
            "sym_after_mm": round(rep["stage2_alignment"]["post_sym_mean_dist_mm"], 4),
            "analytical_area_pct": round(rep["stage4_primitives"]["analytical_area_pct"], 1),
            "plane_rms_before_mm": round(rep["stage4_primitives"]["plane_rms_before_mm"], 4),
            "plane_rms_after_mm": round(rep["stage4_primitives"]["plane_rms_after_mm"], 4),
            "cyl_rms_before_mm": round(rep["stage4_primitives"]["cyl_rms_before_mm"], 4),
            "cyl_rms_after_mm": round(rep["stage4_primitives"]["cyl_rms_after_mm"], 4),
            "gt_chamfer_before_mm": round(gt_chamfer_before, 4),
            "gt_chamfer_after_mm": round(gt_chamfer_after, 4),
            "gt_p95_before_mm": round(gt_p95_before, 4),
            "gt_p95_after_mm": round(gt_p95_after, 4),
            "step_valid": rep["stage6_exports"].get("step_audit", {}).get("step_valid"),
            "cad_tier": rep["stage6_exports"].get("step_audit", {}).get("cad_tier"),
            "step_closed_solid": rep["stage6_exports"].get("step_audit", {}).get("is_closed_solid"),
            "step_faces": rep["stage6_exports"].get("step_audit", {}).get("total_faces"),
            "step_size_kb": round(rep["stage6_exports"].get("step_audit", {}).get("file_size_kb", 0.0), 1),
            "step_chamfer_mm": round(rep["stage6_exports"].get("step_audit", {}).get("roundtrip_chamfer_mm", 0.0), 4),
            "extents_mm": [round(x, 2) for x in rep["stage5_engineering"].get("extents_mm", [0, 0, 0])],
            "parts_count": rep["stage4_primitives"].get("parts", {}).get("n_parts", 1),
            "dfm_wall_median_mm": round(rep["stage5_engineering"]["dfm"].get("wall_median_mm", 0.0), 2),
            "standing_stable": rep["stage5_engineering"]["dfm"].get("standing_stable"),
            "qa_png": res.files.get("qa_png"),
        }

        # Enforce hard gates
        assert summary[name]["watertight"] is True, f"{name}: not watertight"
        assert summary[name]["nni_reduction_pct"] > 50.0, f"{name}: NNI drop too low ({summary[name]['nni_reduction_pct']}%)"
        assert summary[name]["sym_after_mm"] < 0.05, f"{name}: symmetry failed"
        assert gt_chamfer_after < gt_chamfer_before, f"{name}: GT chamfer did not improve ({gt_chamfer_after} >= {gt_chamfer_before})"
        assert summary[name]["step_valid"] is True, f"{name}: STEP invalid"
        assert summary[name]["step_chamfer_mm"] < 0.6, f"{name}: STEP chamfer too high ({summary[name]['step_chamfer_mm']})"
        assert summary[name]["standing_stable"] is True, f"{name}: standing_stable failed"
        if name == "ergonomic_vessel":
            assert summary[name]["cad_tier"] == "surface_of_revolution", f"vessel cad_tier={summary[name]['cad_tier']}"
            assert summary[name]["step_closed_solid"] is True
            assert (summary[name]["step_faces"] or 999) <= 15
            assert abs(summary[name]["extents_mm"][2] - 160.0) < 1.2, f"vessel height={summary[name]['extents_mm'][2]}"

    (out_root / "synthetic_summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(json.dumps(summary, indent=2))
    return summary


if __name__ == "__main__":
    run_synthetic_suite(Path("benchmark_out/synthetic"))
