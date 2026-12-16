"""End-to-end 7-stage Tripo production optimization pipeline orchestrator."""

from __future__ import annotations

from dataclasses import dataclass, field, replace
from pathlib import Path
import time
from typing import Any, Dict, List, Optional, Tuple

import numpy as np
import trimesh

from .alignment import align_and_symmetrize
from .config import OptimizationConfig, get_preset_config
from .denoising import denoise_hybrid
from .diagnostics import diagnose_mesh
from .engineering import condition_for_manufacturing
from .exporters import export_all_tracks
from .parts import map_native_part_labels, segment_semantic_parts
from .preprocess import _compute_scale_factor, load_and_preprocess
from .primitives import PrimitiveModel, fit_and_regularize_primitives
from .reporting import write_reports
from .tripo_v35_adapter import load_tripo_scene
from .visual_qa import generate_qa_comparison


@dataclass
class OptimizationResult:
    """Outputs and telemetry produced by optimize_tripo_model."""

    mesh_render: trimesh.Trimesh
    mesh_mfg: trimesh.Trimesh
    primitive_model: PrimitiveModel
    report: Dict[str, Any] = field(default_factory=dict)
    files: Dict[str, str] = field(default_factory=dict)


def optimize_tripo_model(
    input_path: str | Path,
    out_dir: str | Path,
    config: OptimizationConfig | None = None,
    preset: str = "auto",
) -> OptimizationResult:
    """Run Stages 0 -> 7 to turn a raw Tripo mesh into production-grade render/mfg/CAD assets."""
    t_start = time.perf_counter()
    cfg = config or get_preset_config(preset)
    in_p = Path(input_path)
    out_p = Path(out_dir)
    out_p.mkdir(parents=True, exist_ok=True)
    stem = in_p.stem
    timings: Dict[str, float] = {}

    # Stage 0: Tripo 3.5 source inspection + Raw diagnostics (sampled when >350k faces)
    t0 = time.perf_counter()
    native_parts, raw_loaded, source_info = load_tripo_scene(in_p, task_json=cfg.tripo_task_json)
    if source_info.source_profile == "tripo_p2_quad" and preset == "auto" and cfg.symmetry == "auto":
        cfg = replace(cfg, symmetry="off")
    stage0_raw = diagnose_mesh(
        raw_loaded,
        crease_angle_deg=cfg.crease_angle_deg,
        include_probes=True,
        max_diag_faces=350000,
    )
    timings["stage0_diag_s"] = time.perf_counter() - t0

    # Stage 1: Topological cleanup, UV weld, Z-up alignment, manifold check, mm scaling, working budget
    t0 = time.perf_counter()
    mesh_work, stage1_meta = load_and_preprocess(
        in_p, cfg, preloaded_scene=(native_parts, raw_loaded, source_info)
    )
    timings["stage1_preprocess_s"] = time.perf_counter() - t0

    # Resolve auto mode after welding/cleanup so probes are accurate
    if cfg.mode == "auto":
        post_weld_probe = diagnose_mesh(mesh_work, crease_angle_deg=cfg.crease_angle_deg, include_probes=True)
        resolved_mode = str(post_weld_probe.get("suggested_mode", "hybrid"))
    else:
        resolved_mode = cfg.mode

    # Stage 2: Leveling, bilateral symmetry search, ground seating, exact manifold symmetry
    t0 = time.perf_counter()
    mesh_aligned, stage2_meta = align_and_symmetrize(mesh_work, cfg, resolved_mode=resolved_mode)
    T_post_align_scale = np.eye(4, dtype=np.float64)
    # Re-apply exact requested target physical scale after leveling/seating so final mm matches spec
    post_scale, _ = _compute_scale_factor(mesh_aligned, cfg, source_info=source_info)
    if abs(post_scale - 1.0) > 1e-4 and (
        cfg.target_height_mm is not None
        or cfg.target_length_mm is not None
        or cfg.target_width_mm is not None
        or cfg.target_max_dim_mm is not None
    ):
        mesh_aligned.apply_scale(post_scale)
        z_sh_p = -float(mesh_aligned.bounds[0, 2])
        mesh_aligned.apply_translation([0.0, 0.0, z_sh_p])
        T_p = np.diag([post_scale, post_scale, post_scale, 1.0])
        T_p[2, 3] = z_sh_p
        T_post_align_scale = T_p
    raw_aligned_for_qa = mesh_aligned.copy()
    timings["stage2_alignment_s"] = time.perf_counter() - t0

    # Stage 3: Hybrid feature-preserving denoising & crease restoration (with Tripo P2 / H3.5 awareness)
    t0 = time.perf_counter()
    mesh_denoised, stage3_meta = denoise_hybrid(
        mesh_aligned,
        cfg,
        resolved_mode=resolved_mode,
        source_profile=source_info.source_profile,
    )
    timings["stage3_denoising_s"] = time.perf_counter() - t0

    # Stage 4: Primitive segmentation, GlobFit regularization, exact crease intersection
    t0 = time.perf_counter()
    mesh_render, prim_model, stage4_meta = fit_and_regularize_primitives(
        mesh_denoised,
        cfg,
        has_x_sym=bool(stage2_meta.get("symmetry_enforced")),
    )
    # Final post-smoothing dimension re-calibration if an explicit target dimension was requested
    T_final_scale = np.eye(4, dtype=np.float64)
    final_scale, _ = _compute_scale_factor(mesh_render, cfg, source_info=source_info)
    if abs(final_scale - 1.0) > 1e-4 and (
        cfg.target_height_mm is not None
        or cfg.target_length_mm is not None
        or cfg.target_width_mm is not None
        or cfg.target_max_dim_mm is not None
    ):
        mesh_render.apply_scale(final_scale)
        z_sh_f = -float(mesh_render.bounds[0, 2])
        mesh_render.apply_translation([0.0, 0.0, z_sh_f])
        T_f = np.diag([final_scale, final_scale, final_scale, 1.0])
        T_f[2, 3] = z_sh_f
        T_final_scale = T_f
        raw_aligned_for_qa.apply_scale(final_scale)
        raw_aligned_for_qa.apply_translation([0.0, 0.0, -float(raw_aligned_for_qa.bounds[0, 2])])

    # Compose exact raw -> canonical mm matrix & Blender glTF -> render meters matrix
    T_raw_to_work = np.asarray(stage1_meta.get("raw_to_work_matrix", np.eye(4)), dtype=np.float64)
    T_align = np.asarray(stage2_meta.get("align_matrix", np.eye(4)), dtype=np.float64)
    T_raw_to_render_mm = T_final_scale @ T_post_align_scale @ T_align @ T_raw_to_work
    S_m = np.diag([0.001, 0.001, 0.001, 1.0])
    # Blender import_scene.gltf natively applies +90 deg X rotation on GLB/glTF
    T_gltf_intrinsic = trimesh.transformations.rotation_matrix(np.pi / 2.0, [1.0, 0.0, 0.0])
    if in_p.suffix.lower() in {".glb", ".gltf"}:
        T_blender_src_to_render_m = S_m @ T_raw_to_render_mm @ np.linalg.inv(T_gltf_intrinsic)
    else:
        T_blender_src_to_render_m = S_m @ T_raw_to_render_mm

    nni_final = diagnose_mesh(mesh_render, crease_angle_deg=cfg.crease_angle_deg, include_probes=False)
    nni_b_val = max(float(stage3_meta.get("nni_deg_rms_before", 0.0)), 1e-9)
    final_nni_drop = float(100.0 * (nni_b_val - nni_final["nni_deg_rms"]) / nni_b_val)
    stage4_meta["final_nni_deg_rms"] = float(nni_final["nni_deg_rms"])
    stage4_meta["final_nni_reduction_pct"] = final_nni_drop

    canonical_native_parts: Optional[List[Tuple[str, trimesh.Trimesh]]] = None
    part_names: Optional[List[str]] = None
    if cfg.segment_parts:
        if source_info.is_native_multipart and cfg.use_native_parts and len(native_parts) >= 2:
            canonical_native_parts = []
            for sp in native_parts:
                pm_can = sp.mesh.copy()
                pm_can.apply_transform(T_raw_to_render_mm)
                canonical_native_parts.append((sp.name, pm_can))
            part_ids, parts_meta = map_native_part_labels(mesh_render, canonical_native_parts)
            part_names = [p["name"] for p in parts_meta.get("parts", [])]
        else:
            part_ids, parts_meta = segment_semantic_parts(
                mesh_render,
                prim_model,
                crease_angle_deg=cfg.crease_angle_deg,
            )
    else:
        part_ids = np.zeros(len(mesh_render.faces), dtype=np.int32)
        parts_meta = {"n_parts": 1, "parts": []}
    stage4_meta["parts"] = parts_meta
    timings["stage4_primitives_s"] = time.perf_counter() - t0

    # Stage 5: Manufacturing conditioning (manifold check, optional SDF hollow shell, DFM audit)
    t0 = time.perf_counter()
    mesh_mfg, stage5_meta = condition_for_manufacturing(mesh_render, cfg, work_dir=out_p)
    stage5_meta["extents_mm"] = [float(x) for x in mesh_mfg.extents]
    timings["stage5_engineering_s"] = time.perf_counter() - t0

    # Stage 6: Multi-track exports (STL, 3MF, GLB, OBJ, BLEND, Hybrid STEP)
    t0 = time.perf_counter()
    stage6_meta = export_all_tracks(
        mesh_render,
        mesh_mfg,
        prim_model,
        out_p,
        stem,
        cfg,
        part_ids=part_ids,
        part_names=part_names,
        source_glb_path=in_p,
        source_to_render_matrix_m=T_blender_src_to_render_m,
        source_info=source_info,
        canonical_parts=canonical_native_parts,
    )
    timings["stage6_exports_s"] = time.perf_counter() - t0

    # Stage 7: Visual QA sheet & quantitative reports
    t0 = time.perf_counter()
    summary_lines = [
        f"Input: {in_p.name} | Mode: {resolved_mode} | Scale: {[round(float(x), 1) for x in mesh_mfg.extents]} mm",
        (
            f"NNI: {stage3_meta['nni_deg_rms_before']:.2f} -> {stage3_meta['nni_deg_rms_after']:.2f} deg "
            f"(-{stage3_meta['nni_reduction_pct']:.1f}%) | Sym Err: {stage2_meta['pre_sym_mean_dist_mm']:.2f} -> "
            f"{stage2_meta['post_sym_mean_dist_mm']:.4f} mm"
        ),
        (
            f"Analytical Area: {stage4_meta['analytical_area_pct']:.1f}% | "
            f"Plane RMS: {stage4_meta['plane_rms_before_mm']:.3f} -> {stage4_meta['plane_rms_after_mm']:.4f} mm | "
            f"DFM Wall Min/Med: {stage5_meta['dfm'].get('wall_min_mm', 0):.2f}/{stage5_meta['dfm'].get('wall_median_mm', 0):.2f} mm"
        ),
    ]
    stage7_meta = generate_qa_comparison(
        raw_aligned_mesh=raw_aligned_for_qa,
        opt_render_mesh=mesh_render,
        opt_mfg_mesh=mesh_mfg,
        prim_model=prim_model,
        out_dir=out_p,
        config=cfg,
        summary_lines=summary_lines,
    )
    timings["stage7_visual_qa_s"] = time.perf_counter() - t0

    total_time_s = time.perf_counter() - t_start
    report: Dict[str, Any] = {
        "input_path": str(in_p),
        "preset": preset,
        "resolved_mode": resolved_mode,
        "config": cfg.to_dict(),
        "total_time_s": total_time_s,
        "timings": timings,
        "tripo_35": source_info.to_dict(),
        "stage0_raw": stage0_raw,
        "stage1_preprocess": stage1_meta,
        "stage2_alignment": stage2_meta,
        "stage3_denoising": stage3_meta,
        "stage4_primitives": stage4_meta,
        "stage5_engineering": stage5_meta,
        "stage6_exports": stage6_meta,
        "stage7_visual_qa": stage7_meta,
    }
    report_files = write_reports(report, out_p)

    all_files = {**stage6_meta.get("files", {}), **report_files}
    if stage7_meta.get("qa_comparison_png"):
        all_files["qa_png"] = str(stage7_meta["qa_comparison_png"])

    return OptimizationResult(
        mesh_render=mesh_render,
        mesh_mfg=mesh_mfg,
        primitive_model=prim_model,
        report=report,
        files=all_files,
    )
