"""v0.4 Factory DFM & Injection-Molding Production Benchmark Suite (4 scenarios)."""

from __future__ import annotations

import json
import os
from pathlib import Path
import subprocess
import sys
from typing import Any, Dict

import numpy as np
import trimesh

from tripo_prod.config import get_preset_config
from tripo_prod.factory_pipeline import run_factory_dfm_pipeline
from tripo_prod.packaging import auto_generate_packaging_spec
from tripo_prod.pipeline import optimize_tripo_model


def _make_curved_handheld_pod() -> trimesh.Trimesh:
    """Synthesize a smooth ergonomic handheld controller pod (~125 x 78 x 48 mm) with curved parting equator."""
    ico = trimesh.creation.icosphere(subdivisions=4, radius=1.0)
    v = np.asarray(ico.vertices, dtype=np.float64)
    ang = np.arctan2(v[:, 1], v[:, 0])
    wave_z = 5.0 * np.sin(2.0 * ang) + 2.5 * v[:, 0]
    x = v[:, 0] * 62.0 * (1.0 + 0.08 * v[:, 1])
    y = v[:, 1] * 38.0 + 6.0 * np.cos(0.8 * np.pi * v[:, 0])
    z = (v[:, 2] + 1.0) * 24.0 + wave_z * (1.0 - np.abs(v[:, 2]))
    z -= float(np.min(z))
    m = trimesh.Trimesh(vertices=np.column_stack([x, y, z]), faces=ico.faces.copy(), process=False)
    m.fix_normals()
    return m


def _load_or_build(stl_path: Path, glb_fallback: Path, preset: str, out_fallback: Path) -> trimesh.Trimesh:
    if stl_path.exists():
        return trimesh.load(str(stl_path), force="mesh")
    cfg = get_preset_config(preset)
    res = optimize_tripo_model(glb_fallback, out_fallback, config=cfg, preset=preset)
    return res.mesh_mfg


def run_factory_dfm_suite(out_root: Path) -> Dict[str, Any]:
    """Run all 4 Factory DFM scenarios validating #1 Draft/Sliders, #2 Ribs/Bosses/Snaps, #3 Packaging, #5 Parting, #6 Drawings/CAD."""
    out_root.mkdir(parents=True, exist_ok=True)
    summary: Dict[str, Any] = {}

    # 1. Smart Speaker Enclosure (PC+ABS, 2.2 mm, auto PCB/Battery/USB-C/Grille + Full DFM + 2D Drawings)
    m_spk = _load_or_build(
        Path("benchmark_out/synthetic/smart_speaker_dock/smart_speaker_dock_tripo_mfg.stl"),
        Path("benchmark_out/synthetic/_inputs/smart_speaker_dock_tripo.glb"),
        "hard-surface",
        out_root / "_cache_spk",
    )
    res_spk = run_factory_dfm_pipeline(
        m_spk,
        out_dir=out_root / "smart_speaker_enclosure",
        stem="smart_speaker_enclosure",
        material_name="PC_ABS",
        wall_mm=2.2,
        draft_deg=2.2,
        enforce_draft=True,
        parting_mode="silhouette",
        reveal_style="v_groove",
        auto_packaging=True,
        enable_ribs=True,
        enable_bosses=True,
        enable_snaps=True,
        generate_drawings=True,
        export_step=True,
        export_parametric=True,
    )
    summary["smart_speaker_enclosure"] = {
        "draft_pre_zero_pct": res_spk.report["draft_pre"]["zero_draft_pct"],
        "draft_post_upper_zero_pct": res_spk.report["draft_post_upper"]["zero_draft_pct"],
        "b_side_zero_draft_upper_pct": res_spk.report["draft_post_upper"]["surface_split"]["b_side_zero_draft_pct"],
        "b_side_zero_draft_lower_pct": res_spk.report["draft_post_lower"]["surface_split"]["b_side_zero_draft_pct"],
        "lip_groove_applied": res_spk.report["parting"]["lip_groove"].get("lip_groove_applied", False),
        "clamping_tonnage_t": res_spk.report["mold_tonnage"].get("clamping_tonnage_t"),
        "sliders_total": len(res_spk.draft_post_upper.sliders) + len(res_spk.draft_post_lower.sliders),
        "packaging_collision_mm3": res_spk.report["packaging_audit"]["max_hard_collision_mm3"],
        "bosses_placed": res_spk.report["injection_dfm"]["bosses"].get("bosses_placed", 0),
        "snaps_placed": res_spk.report["injection_dfm"]["snaps"].get("snaps_placed", 0),
        "parametric_tier": res_spk.parametric_meta.get("parametric_tier"),
        "verification": res_spk.verification,
        "qa_png": res_spk.files.get("factory_dfm_qa_png"),
    }
    assert res_spk.verification["all_watertight"]
    assert res_spk.verification["collision_free"]
    assert res_spk.verification["packaging_collision_free"]
    assert res_spk.verification["step_valid"]

    # 2. Organic Handheld Controller (ABS, curved non-planar parting + reveal + PCB/Battery/USB-C)
    m_pod = _make_curved_handheld_pod()
    res_pod = run_factory_dfm_pipeline(
        m_pod,
        out_dir=out_root / "organic_handheld_controller",
        stem="organic_handheld_controller",
        material_name="ABS",
        wall_mm=2.2,
        draft_deg=2.0,
        enforce_draft=True,
        parting_mode="silhouette",
        reveal_style="v_groove",
        auto_packaging=True,
        enable_ribs=True,
        enable_bosses=True,
        enable_snaps=True,
        generate_drawings=True,
        export_step=True,
        export_parametric=True,
    )
    summary["organic_handheld_controller"] = {
        "parting_wave_dz_mm": 2.0 * res_pod.report["parting"]["split"]["z_amplitude_mm"],
        "b_side_zero_draft_upper_pct": res_pod.report["draft_post_upper"]["surface_split"]["b_side_zero_draft_pct"],
        "lip_groove_applied": res_pod.report["parting"]["lip_groove"].get("lip_groove_applied", False),
        "clamping_tonnage_t": res_pod.report["mold_tonnage"].get("clamping_tonnage_t"),
        "sliders_total": len(res_pod.draft_post_upper.sliders) + len(res_pod.draft_post_lower.sliders),
        "reveal_applied": res_pod.report["parting"]["reveal"].get("reveal_applied"),
        "packaging_collision_mm3": res_pod.report["packaging_audit"]["max_hard_collision_mm3"],
        "bosses_placed": res_pod.report["injection_dfm"]["bosses"].get("bosses_placed", 0),
        "snaps_placed": res_pod.report["injection_dfm"]["snaps"].get("snaps_placed", 0),
        "verification": res_pod.verification,
        "qa_png": res_pod.files.get("factory_dfm_qa_png"),
    }
    assert res_pod.verification["all_watertight"]
    assert res_pod.verification["collision_free"]
    assert res_pod.verification["packaging_collision_free"]

    # 3. Ergonomic Vessel Injection (PP, 2.5 mm wall, Tier A Revolved Parametric Script Executed + OCP HLR 2D Drawing)
    ves_stl = Path("benchmark_out/synthetic/ergonomic_vessel/ergonomic_vessel_tripo_mfg.stl")
    if not ves_stl.exists():
        # Rebuild un-hollowed clean vessel surface for injection split
        cfg_v = get_preset_config("hybrid")
        res_v_tmp = optimize_tripo_model(Path("benchmark_out/synthetic/_inputs/ergonomic_vessel_tripo.glb"), out_root / "_cache_ves", config=cfg_v)
        m_ves = res_v_tmp.mesh_mfg
    else:
        cfg_v = get_preset_config("hybrid", qa_render=False, exports=("stl",))
        res_v_tmp = optimize_tripo_model(Path("benchmark_out/synthetic/_inputs/ergonomic_vessel_tripo.glb"), out_root / "_cache_ves", config=cfg_v)
        m_ves = res_v_tmp.mesh_mfg

    res_ves = run_factory_dfm_pipeline(
        m_ves,
        out_dir=out_root / "ergonomic_vessel_injection",
        stem="ergonomic_vessel_injection",
        material_name="PP",
        wall_mm=2.5,
        draft_deg=2.0,
        enforce_draft=False,
        parting_mode="planar",
        reveal_style="step_offset",
        auto_packaging=False,
        enable_ribs=False,
        enable_bosses=False,
        enable_snaps=False,
        generate_drawings=True,
        export_step=True,
        export_parametric=True,
    )
    script_v = Path(res_ves.files["parametric_script"])
    proc_v = subprocess.run([sys.executable, str(script_v)], capture_output=True, text=True, check=False)
    assert proc_v.returncode == 0, f"Vessel parametric CAD script failed: {proc_v.stderr}"
    summary["ergonomic_vessel_injection"] = {
        "parametric_tier": res_ves.parametric_meta.get("parametric_tier"),
        "parametric_script_ok": proc_v.returncode == 0,
        "lip_groove_applied": res_ves.report["parting"]["lip_groove"].get("lip_groove_applied", False),
        "clamping_tonnage_t": res_ves.report["mold_tonnage"].get("clamping_tonnage_t"),
        "drawing_projection_method": res_ves.drawing_files["upper_housing"].get("projection_method"),
        "verification": res_ves.verification,
        "qa_png": res_ves.files.get("factory_dfm_qa_png"),
    }
    assert res_ves.verification["all_watertight"]
    assert res_ves.verification["collision_free"]

    # 4. Real Tripo Organic Sculpture Sample (Draft/Undercut/Slider audit + Silhouette Parting + Reveal + 2D Drawings)
    cic_glb = Path(os.getenv("TRIPO_REAL_CICADA_GLB", "benchmarks/assets/jade_cicada_tripo.glb"))
    cic_stl = Path("benchmark_out/real/jade_cicada/tripo-original_mfg.stl")
    m_cic = None
    if cic_glb.exists():
        cfg_c = get_preset_config("organic", target_length_mm=200.0, working_faces=60000, use_blender=False, qa_render=False, exports=("stl",))
        m_cic = optimize_tripo_model(cic_glb, out_root / "_cache_cicada", config=cfg_c, preset="organic").mesh_mfg
    elif cic_stl.exists():
        m_cic = trimesh.load(str(cic_stl), force="mesh")
    if m_cic is not None:
        # Normalize cicada Z up and inspect DFM (enforce_draft=False preserves organic sculptural fidelity, reporting sliders)
        res_cic = run_factory_dfm_pipeline(
            m_cic,
            out_dir=out_root / "real_tripo_jade_cicada_dfm",
            stem="jade_cicada_dfm",
            material_name="ABS",
            wall_mm=2.2,
            enforce_draft=False,
            parting_mode="silhouette",
            reveal_style="v_groove",
            auto_packaging=False,
            enable_ribs=True,
            enable_bosses=False,
            enable_snaps=False,
            generate_drawings=True,
            export_step=True,
            export_parametric=True,
        )
        summary["real_tripo_jade_cicada_dfm"] = {
            "draft_pre_zero_pct": res_cic.report["draft_pre"]["zero_draft_pct"],
            "draft_pre_undercut_pct": res_cic.report["draft_pre"]["undercut_pct"],
            "lip_groove_applied": res_cic.report["parting"]["lip_groove"].get("lip_groove_applied", False),
            "clamping_tonnage_t": res_cic.report["mold_tonnage"].get("clamping_tonnage_t"),
            "sliders_upper": len(res_cic.draft_post_upper.sliders),
            "sliders_lower": len(res_cic.draft_post_lower.sliders),
            "verification": res_cic.verification,
            "qa_png": res_cic.files.get("factory_dfm_qa_png"),
        }
        assert res_cic.verification["all_watertight"]
        assert res_cic.verification["collision_free"]

    sum_p = out_root / "factory_dfm_summary.json"
    sum_p.write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8")
    return summary
