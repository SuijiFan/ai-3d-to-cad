"""Production 3D-printing & DFA multi-part assembly benchmark suite (5 scenarios)."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any, Dict

import trimesh

from tripo_prod.assembly import design_and_verify_assembly
from tripo_prod.config import get_preset_config
from tripo_prod.pipeline import optimize_tripo_model
from tripo_prod.print_optimizer import optimize_for_3d_printing


def _load_or_build(stl_path: Path, glb_fallback: Path, preset: str, out_fallback: Path, **overrides) -> trimesh.Trimesh:
    if stl_path.exists():
        return trimesh.load(str(stl_path), force="mesh")
    cfg = get_preset_config(preset, **overrides)
    res = optimize_tripo_model(glb_fallback, out_fallback, config=cfg, preset=preset)
    return res.mesh_mfg


def run_production_assembly_suite(out_root: Path) -> Dict[str, Any]:
    """Validate 3D-printing orientation, multi-part splitting, 4 joint types, STEP assembly & X1C slicing."""
    out_root.mkdir(parents=True, exist_ok=True)
    summary: Dict[str, Any] = {}

    # 1. Smart Speaker Dock -> Screw Boss + Dowel Cover Split + X1C Slicing
    m_spk = _load_or_build(
        Path("benchmark_out/synthetic/smart_speaker_dock/smart_speaker_dock_tripo_mfg.stl"),
        Path("benchmark_out/synthetic/_inputs/smart_speaker_dock_tripo.glb"),
        "hard-surface",
        out_root / "_cache_spk",
    )
    res_spk = design_and_verify_assembly(
        m_spk,
        out_dir=out_root / "smart_speaker_dock",
        stem="smart_speaker_dock",
        printer_name="bambu_x1c",
        material_name="PLA",
        strategy="functional",
        joint_type="screw_boss",
        run_slicer=True,
        export_step=True,
    )
    summary["smart_speaker_dock"] = {
        "parts_count": len(res_spk.parts),
        "joints": [j.joint_type for j in res_spk.joints],
        "verification": res_spk.bom["verification"],
        "slicer": res_spk.slicer_audit,
        "assembly_qa_png": res_spk.files.get("assembly_qa_png"),
        "step": res_spk.files.get("step"),
    }
    assert res_spk.verification.collision_free
    assert res_spk.verification.all_sweeps_pass
    assert res_spk.verification.step_valid
    assert res_spk.slicer_audit.get("slice_ok") is True
    assert res_spk.slicer_audit.get("outside_bed") is False

    # 2. Ergonomic Vessel (3 mm hollow) -> Stepped Rabbet Lip Joint + X1C Slicing
    m_ves = _load_or_build(
        Path("benchmark_out/synthetic/ergonomic_vessel/ergonomic_vessel_tripo_mfg.stl"),
        Path("benchmark_out/synthetic/_inputs/ergonomic_vessel_tripo.glb"),
        "hybrid",
        out_root / "_cache_ves",
        shell_wall_mm=3.0,
        open_bottom=True,
    )
    res_ves = design_and_verify_assembly(
        m_ves,
        out_dir=out_root / "ergonomic_vessel",
        stem="ergonomic_vessel",
        printer_name="bambu_x1c",
        material_name="PLA",
        strategy="functional",
        joint_type="auto",
        run_slicer=True,
        export_step=True,
    )
    summary["ergonomic_vessel"] = {
        "parts_count": len(res_ves.parts),
        "joints": [j.joint_type for j in res_ves.joints],
        "verification": res_ves.bom["verification"],
        "slicer": res_ves.slicer_audit,
        "assembly_qa_png": res_ves.files.get("assembly_qa_png"),
        "step": res_ves.files.get("step"),
    }
    assert res_ves.verification.collision_free
    assert res_ves.verification.all_sweeps_pass
    assert "rabbet_lip" in summary["ergonomic_vessel"]["joints"]
    assert res_ves.verification.step_valid
    assert res_ves.slicer_audit.get("slice_ok") is True

    # 3. Cantilever Stool -> Automatic Topological 4 Legs + 1 Seat + Dowel Joints (+ X1C 0.55x multi-plate slice)
    m_stl = _load_or_build(
        Path("benchmark_out/synthetic/cantilever_stool/cantilever_stool_tripo_mfg.stl"),
        Path("benchmark_out/synthetic/_inputs/cantilever_stool_tripo.glb"),
        "hybrid",
        out_root / "_cache_stool",
    )
    res_stool = design_and_verify_assembly(
        m_stl,
        out_dir=out_root / "cantilever_stool",
        stem="cantilever_stool",
        printer_name="bambu_x1c",
        material_name="PLA",
        strategy="functional",
        joint_type="dowel_keyed",
        max_parts=8,
        enforce_build_volume=False,
        run_slicer=False,
        export_step=True,
    )
    # Also validate full X1C printable scaled desktop model (55% = 242 mm tall -> 5 parts packed onto X1C)
    m_stool_desk = m_stl.copy()
    m_stool_desk.apply_scale(0.55)
    res_stool_x1c = design_and_verify_assembly(
        m_stool_desk,
        out_dir=out_root / "cantilever_stool_x1c_55pct",
        stem="cantilever_stool_55pct",
        printer_name="bambu_x1c",
        material_name="PLA",
        strategy="functional",
        joint_type="dowel_keyed",
        max_parts=8,
        enforce_build_volume=True,
        run_slicer=True,
        export_step=False,
    )
    summary["cantilever_stool"] = {
        "parts_count": len(res_stool.parts),
        "joints": [j.joint_type for j in res_stool.joints],
        "verification": res_stool.bom["verification"],
        "x1c_55pct_slicer": res_stool_x1c.slicer_audit,
        "assembly_qa_png": res_stool.files.get("assembly_qa_png"),
        "step": res_stool.files.get("step"),
    }
    assert len(res_stool.parts) == 5, f"Expected 5 parts (1 seat + 4 legs), got {len(res_stool.parts)}"
    assert res_stool.verification.collision_free
    assert res_stool.verification.all_sweeps_pass
    assert (res_stool.verification.step_solids or 0) == 5
    assert res_stool_x1c.slicer_audit.get("slice_ok") is True

    # 4. Real Tripo Jade Cicada (200 mm hollow) -> Print Orientation + DFM + X1C Slicing
    cicada_stl = Path("benchmark_out/real/jade_cicada/tripo-original_mfg.stl")
    if cicada_stl.exists():
        m_cic = trimesh.load(str(cicada_stl), force="mesh")
        rep_cic = optimize_for_3d_printing(
            m_cic,
            out_dir=out_root / "jade_cicada_print",
            stem="jade_cicada",
            printer_name="bambu_x1c",
            material_name="PLA",
            shell_wall_mm=None,  # already hollowed in real validation
            generate_coupon=True,
            run_slicer=True,
        )
        summary["jade_cicada_print"] = {
            "orientation": rep_cic["orientation"],
            "dfm": {k: rep_cic["dfm"][k] for k in ("wall_min_mm", "wall_median_mm", "overhang_area_pct", "standing_stable")},
            "slicer": rep_cic["slicer"],
        }
        assert rep_cic["orientation"]["fits_bed"] is True
        assert rep_cic["slicer"].get("slice_ok") is True
        assert rep_cic["slicer"].get("outside_bed") is False

    # 5. Real Tripo Nagi Chair (scaled H=260 mm > X1C 250 mm Z limit) -> Auto Build-Volume Split + Dowel + X1C Slice
    nagi_stl = Path("benchmark_out/real/nagi_chair/nagi_tripo_mfg.stl")
    if nagi_stl.exists():
        m_nagi = trimesh.load(str(nagi_stl), force="mesh")
        m_nagi.apply_scale(260.0 / max(float(m_nagi.extents[2]), 1e-6))
        m_nagi.apply_translation([0.0, 0.0, -float(m_nagi.bounds[0, 2])])
        res_nagi = design_and_verify_assembly(
            m_nagi,
            out_dir=out_root / "nagi_chair_260mm",
            stem="nagi_chair_260mm",
            printer_name="bambu_x1c",
            material_name="PLA",
            strategy="auto",
            joint_type="dowel_keyed",
            max_parts=8,
            enforce_build_volume=True,
            run_slicer=True,
            export_step=True,
        )
        summary["nagi_chair_260mm"] = {
            "parts_count": len(res_nagi.parts),
            "joints": [j.joint_type for j in res_nagi.joints],
            "verification": res_nagi.bom["verification"],
            "slicer": res_nagi.slicer_audit,
            "assembly_qa_png": res_nagi.files.get("assembly_qa_png"),
            "step": res_nagi.files.get("step"),
        }
        assert len(res_nagi.parts) >= 2
        assert res_nagi.verification.collision_free
        assert res_nagi.verification.all_sweeps_pass
        assert res_nagi.verification.all_fit_bed is True
        assert res_nagi.slicer_audit.get("slice_ok") is True
        assert res_nagi.slicer_audit.get("outside_bed") is False

    (out_root / "assembly_suite_summary.json").write_text(
        json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8"
    )
    print(json.dumps(summary, indent=2, ensure_ascii=False))
    return summary


if __name__ == "__main__":
    run_production_assembly_suite(Path("benchmark_out/assembly"))
