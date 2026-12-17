"""Real-World Multi-Archetype Stress Audit across Nano Banana -> Tripo & raw AI 3D meshes."""

from __future__ import annotations

import argparse
from dataclasses import asdict
import json
from pathlib import Path
import time
import traceback
from typing import Any, Dict, List, Optional

import numpy as np
import trimesh

from tripo_prod.assembly import design_and_verify_assembly
from tripo_prod.cad_exporter import _estimate_mesh_genus_and_sharp_ratio
from tripo_prod.config import get_preset_config
from tripo_prod.diagnostics import diagnose_mesh
from tripo_prod.factory_pipeline import run_factory_dfm_pipeline
from tripo_prod.pipeline import optimize_tripo_model
from tripo_prod.preprocess import load_and_preprocess, to_manifold
from tripo_prod.print_optimizer import optimize_for_3d_printing
from tripo_prod.tripo_v35_adapter import load_tripo_scene


DEFAULT_MODEL_SPECS: Dict[str, Dict[str, Any]] = {
    "01_cordless_ergo_drill": {
        "archetype": "Hybrid D-Handle Tool (Genus>=1 + Cylinders + TPE Grip)",
        "product_type": "power_tool",
        "target_height_mm": 215.0,
        "target_max_dim_mm": None,
        "preset": "hybrid",
        "gyroid": False,
        "overmold": True,
        "packaging": True,
        "slice_bambu": False,
    },
    "02_cantilever_gooseneck_lamp": {
        "archetype": "Slender Gooseneck Lamp (Cantilever + Bell Shade)",
        "product_type": "cantilever_lamp",
        "target_height_mm": 240.0,
        "target_max_dim_mm": None,
        "preset": "organic",
        "gyroid": True,
        "overmold": False,
        "packaging": False,
        "slice_bambu": False,
    },
    "03_class_a_aroma_diffuser": {
        "archetype": "Asymmetric Ceramic Diffuser (Fading S-Ridge + Top Port)",
        "product_type": "bottle_diffuser",
        "target_height_mm": 155.0,
        "target_max_dim_mm": None,
        "preset": "organic",
        "gyroid": True,
        "overmold": False,
        "packaging": True,
        "slice_bambu": True,
    },
    "04_real_shared_helmet": {
        "archetype": "Thin Concave Safety Helmet Shell",
        "product_type": "safety_helmet",
        "target_height_mm": None,
        "target_max_dim_mm": 225.0,
        "preset": "organic",
        "gyroid": False,
        "overmold": False,
        "packaging": False,
        "slice_bambu": False,
    },
    "05_real_docking_station": {
        "archetype": "Twin-Column Docking Kiosk (Hard-Surface + Loop Bracket)",
        "product_type": "docking_station",
        "target_height_mm": 230.0,
        "target_max_dim_mm": None,
        "preset": "hard-surface",
        "gyroid": False,
        "overmold": False,
        "packaging": True,
        "slice_bambu": False,
    },
    "06_real_jade_frog": {
        "archetype": "Organic Animal Sculpture (Deep Limb Creases)",
        "product_type": "figurine",
        "target_height_mm": None,
        "target_max_dim_mm": 180.0,
        "preset": "organic",
        "gyroid": True,
        "overmold": False,
        "packaging": False,
        "slice_bambu": False,
    },
    "07_real_floating_baby": {
        "archetype": "Disconnected Multi-Island Sculpture",
        "product_type": "figurine",
        "target_height_mm": None,
        "target_max_dim_mm": 200.0,
        "preset": "organic",
        "gyroid": False,
        "overmold": False,
        "packaging": False,
        "slice_bambu": False,
    },
    "08_real_cat_tumbler": {
        "archetype": "Consumer Interactive Toy (Round Tumbler + Ear Features)",
        "product_type": "toy_tumbler",
        "target_height_mm": 150.0,
        "target_max_dim_mm": None,
        "preset": "organic",
        "gyroid": True,
        "overmold": False,
        "packaging": True,
        "slice_bambu": True,
    },
    "09_over_ear_headphones": {
        "archetype": "Wearable Headband Arch + Twin Earcups",
        "product_type": "over_ear_headphones",
        "target_height_mm": None,
        "target_max_dim_mm": 195.0,
        "preset": "hybrid",
        "gyroid": False,
        "overmold": False,
        "packaging": False,
        "slice_bambu": False,
    },
    "10_desktop_dac_controller": {
        "archetype": "Sloped Hard-Surface DAC + Oblique Knob",
        "product_type": "desktop_enclosure",
        "target_height_mm": None,
        "target_max_dim_mm": 165.0,
        "preset": "hard-surface",
        "gyroid": False,
        "overmold": False,
        "packaging": True,
        "slice_bambu": False,
    },
    "11_finned_espresso_maker": {
        "archetype": "Pleated Fin Countertop Espresso Appliance",
        "product_type": "espresso_machine",
        "target_height_mm": 235.0,
        "target_max_dim_mm": None,
        "preset": "hybrid",
        "gyroid": False,
        "overmold": False,
        "packaging": True,
        "slice_bambu": False,
    },
    "12_hollow_ring_hair_dryer": {
        "archetype": "Orthogonal Through-Bore Ring Hair Dryer",
        "product_type": "hair_dryer",
        "target_height_mm": 225.0,
        "target_max_dim_mm": None,
        "preset": "hybrid",
        "gyroid": False,
        "overmold": True,
        "packaging": True,
        "slice_bambu": False,
    },
    "13_handheld_gaming_console": {
        "archetype": "Wide Dual-Grip Handheld Console (235 mm)",
        "product_type": "handheld_console",
        "target_height_mm": None,
        "target_max_dim_mm": 235.0,
        "preset": "hybrid",
        "gyroid": False,
        "overmold": True,
        "packaging": True,
        "slice_bambu": False,
    },
    "14_perforated_lattice_lamp": {
        "archetype": "High-Genus Voronoi Perforated Ceramic Lamp",
        "product_type": "perforated_lamp",
        "target_height_mm": 185.0,
        "target_max_dim_mm": None,
        "preset": "organic",
        "gyroid": False,
        "overmold": False,
        "packaging": False,
        "slice_bambu": True,
    },
    "15_gooseneck_electric_kettle": {
        "archetype": "Gooseneck Spout + Closed D-Handle Kettle",
        "product_type": "electric_kettle",
        "target_height_mm": 195.0,
        "target_max_dim_mm": None,
        "preset": "hybrid",
        "gyroid": False,
        "overmold": False,
        "packaging": False,
        "slice_bambu": False,
    },
    "16_tws_charging_case_open": {
        "archetype": "Compact 72 mm Twin-Well TWS Cradle",
        "product_type": "tws_cradle",
        "target_height_mm": None,
        "target_max_dim_mm": 72.0,
        "preset": "hybrid",
        "gyroid": False,
        "overmold": False,
        "packaging": True,
        "slice_bambu": True,
    },
}


def _safe_float(val: Any, default: float = 0.0) -> float:
    try:
        return float(val)
    except Exception:
        return default


def run_stress_audit(
    in_dir: Path,
    out_dir: Path,
    summary_path: Path,
    max_models: Optional[int] = None,
    start_idx: int = 0,
    end_idx: Optional[int] = None,
) -> Dict[str, Any]:
    """Run all 4 downstream tracks on every GLB in `in_dir` and capture rich quantitative telemetry."""
    out_dir.mkdir(parents=True, exist_ok=True)
    summary_path.parent.mkdir(parents=True, exist_ok=True)

    glbs = sorted(in_dir.glob("*.glb"))
    if start_idx > 0 or end_idx is not None:
        glbs = glbs[int(start_idx) : (int(end_idx) if end_idx is not None else None)]
    if max_models is not None and max_models > 0:
        glbs = glbs[: int(max_models)]

    results: Dict[str, Any] = {"models": {}, "corpus_count": len(glbs)}

    for glb_path in glbs:
        stem = glb_path.stem
        spec = DEFAULT_MODEL_SPECS.get(
            stem,
            {
                "archetype": "General Real Mesh",
                "target_height_mm": 180.0,
                "target_max_dim_mm": None,
                "preset": "auto",
                "gyroid": False,
                "overmold": False,
                "packaging": False,
                "slice_bambu": False,
            },
        )
        m_out = out_dir / stem
        m_out.mkdir(parents=True, exist_ok=True)
        print(f"\n[STRESS] >>> {stem} ({spec['archetype']})", flush=True)

        rec: Dict[str, Any] = {"file": glb_path.name, "archetype": spec["archetype"], "spec": spec}

        # 0. Raw Inspection
        try:
            task_json = glb_path.with_suffix(".task.json")
            native_parts, raw_mesh, src_info = load_tripo_scene(
                glb_path, task_json=str(task_json) if task_json.exists() else None
            )
            raw_diag = diagnose_mesh(raw_mesh, crease_angle_deg=32.0, include_probes=True, max_diag_faces=350000)
            genus_raw, sharp_raw = _estimate_mesh_genus_and_sharp_ratio(raw_mesh, sharp_deg=32.0)
            rec["raw"] = {
                "faces": int(raw_diag["n_faces"]),
                "vertices": int(raw_diag["n_verts"]),
                "watertight": bool(raw_diag["is_watertight"]),
                "n_components": int(raw_diag["n_components"]),
                "genus": int(genus_raw),
                "sharp_ratio": round(float(sharp_raw), 4),
                "extents_raw": [round(float(x), 3) for x in raw_mesh.extents],
                "suggested_mode": str(raw_diag.get("suggested_mode", "")),
                "tripo_profile": str(src_info.source_profile),
                "native_parts": len(native_parts),
            }
        except Exception as exc:
            rec["raw"] = {"error": f"{type(exc).__name__}: {exc}", "traceback": traceback.format_exc()}

        # Track A: optimize_tripo_model (auto mode check + STEP + alignment)
        canonical_mesh: Optional[trimesh.Trimesh] = None
        prim_model = None
        try:
            t0 = time.perf_counter()
            cfg_opt = get_preset_config(
                "auto",
                target_height_mm=spec["target_height_mm"],
                target_max_dim_mm=spec["target_max_dim_mm"],
                exports=("glb", "stl", "step"),
                qa_render=False,
                cad_use_nurbs=True,
                micro_detail_strength=0.45 if spec["preset"] == "organic" else 0.0,
            )
            res_a = optimize_tripo_model(glb_path, m_out / "track_a_optimize", config=cfg_opt, preset="auto")
            dt_a = time.perf_counter() - t0
            rep = res_a.report
            canonical_mesh = res_a.mesh_mfg.copy()
            prim_model = res_a.primitive_model
            s2 = rep.get("stage2_alignment", {})
            s3 = rep.get("stage3_denoising", {})
            s4 = rep.get("stage4_primitives", {})
            s5 = rep.get("stage5_engineering", {})
            s6 = rep.get("stage6_exports", {})
            sa = s6.get("step_audit") or {}
            dfm = s5.get("dfm", {})
            rec["track_a_optimize"] = {
                "ok": True,
                "time_s": round(dt_a, 2),
                "resolved_mode": rep.get("resolved_mode"),
                "working_faces": int(rep.get("stage1_preprocess", {}).get("working_faces", 0)),
                "watertight_mfg": bool(s5.get("watertight", False)),
                "extents_mm": [round(_safe_float(x), 2) for x in s5.get("extents_mm", [])],
                "symmetry_enforced": bool(s2.get("symmetry_enforced", False)),
                "sym_skip_reason": s2.get("skip_reason") or s2.get("manifold_symmetry", {}).get("reason"),
                "pre_sym_dist_mm": round(_safe_float(s2.get("pre_sym_mean_dist_mm")), 3),
                "post_sym_dist_mm": round(_safe_float(s2.get("post_sym_mean_dist_mm")), 4),
                "nni_before_deg": round(_safe_float(s3.get("nni_deg_rms_before")), 3),
                "nni_after_deg": round(_safe_float(s3.get("nni_deg_rms_after")), 3),
                "nni_reduction_pct": round(_safe_float(s3.get("nni_reduction_pct")), 2),
                "fading_ridge_protected": int(s3.get("fading_ridge_protected_vertices", 0)),
                "analytical_area_pct": round(_safe_float(s4.get("analytical_area_pct")), 2),
                "patch_counts": s4.get("patch_counts", {}),
                "standing_stable": dfm.get("standing_stable"),
                "base_contact_area_mm2": round(_safe_float(dfm.get("base_contact_area_mm2")), 2),
                "stability_margin_mm": round(_safe_float(dfm.get("stability_margin_mm")), 2),
                "overhang_area_pct": round(_safe_float(dfm.get("overhang_area_pct")), 2),
                "step_valid": sa.get("step_valid"),
                "cad_tier": sa.get("cad_tier"),
                "is_closed_solid": sa.get("is_closed_solid"),
                "nurbs_continuity": sa.get("nurbs_continuity"),
                "nurbs_quad_stats": sa.get("nurbs_quad_stats"),
                "chamfer_mean_mm": sa.get("roundtrip_chamfer_mm", sa.get("chamfer_mean_mm")),
                "chamfer_p95_mm": sa.get("roundtrip_p95_mm", sa.get("chamfer_p95_mm")),
            }
            print(
                f"  [Track A] {dt_a:.1f}s mode={rep.get('resolved_mode')} sym={s2.get('symmetry_enforced')} "
                f"analyt={s4.get('analytical_area_pct', 0):.1f}% tier={sa.get('cad_tier')} "
                f"step_ok={sa.get('step_valid')} closed={sa.get('is_closed_solid')}",
                flush=True,
            )
        except Exception as exc:
            rec["track_a_optimize"] = {"ok": False, "error": f"{type(exc).__name__}: {exc}", "traceback": traceback.format_exc()}
            print(f"  [Track A] FAILED: {exc}", flush=True)

        # Fallback canonical mesh if Track A failed
        if canonical_mesh is None:
            try:
                cfg_fb = get_preset_config(
                    spec["preset"],
                    target_height_mm=spec["target_height_mm"],
                    target_max_dim_mm=spec["target_max_dim_mm"],
                )
                canonical_mesh, _ = load_and_preprocess(glb_path, cfg_fb)
            except Exception:
                canonical_mesh = None

        if canonical_mesh is None:
            results["models"][stem] = rec
            continue

        # Work on a <=180k face manifold working mesh for downstream Tracks B/C/D stress checks if raw was huge
        work_mfg = canonical_mesh.copy()

        # Track B: 3D Printing + Adaptive Wall / Gyroid
        try:
            t0 = time.perf_counter()
            pr_rep = optimize_for_3d_printing(
                work_mfg,
                out_dir=m_out / "track_b_print",
                stem=stem,
                printer_name="bambu_a1_mini",
                material_name="PLA",
                shell_wall_mm=2.6,
                open_bottom=not spec["gyroid"],
                adaptive_wall=spec["gyroid"],
                infill_lattice="gyroid" if spec["gyroid"] else "none",
                gyroid_period_mm=16.0,
                gyroid_wall_mm=1.6,
                generate_coupon=False,
                run_slicer=bool(spec["slice_bambu"]),
                prim_model=prim_model,
            )
            dt_b = time.perf_counter() - t0
            pr_stl = trimesh.load(pr_rep["stl_path"], force="mesh")
            pm = to_manifold(pr_stl)
            p_comps = len([c for c in pm.decompose() if c.volume() > 1.0]) if pm is not None else -1
            ori = pr_rep.get("orientation", {})
            st = pr_rep.get("structural_mechanics", {})
            df = pr_rep.get("dfm", {})
            sh = pr_rep.get("shell", {})
            sl = pr_rep.get("slicer", {})
            wt_flag = bool(pr_stl.is_watertight or (pm is not None and pm.volume() > 1.0))
            v_orig = max(float(work_mfg.volume), 1e-6)
            if sh.get("material_saved_pct") is not None:
                v_saved = float(sh.get("material_saved_pct", 0.0))
            elif pm is not None:
                v_saved = 100.0 * (v_orig - float(pm.volume())) / v_orig
            elif pr_stl.is_watertight:
                v_saved = 100.0 * (v_orig - float(pr_stl.volume)) / v_orig
            else:
                v_saved = 0.0
            rec["track_b_print"] = {
                "ok": True,
                "time_s": round(dt_b, 2),
                "fits_bed": bool(ori.get("fits_bed", False)),
                "before_overhang_pct": round(_safe_float(ori.get("before_overhang_pct")), 2),
                "after_overhang_pct": round(_safe_float(ori.get("after_overhang_pct")), 2),
                "support_reduction_pct": round(_safe_float(ori.get("support_volume_reduction_pct")), 2),
                "slenderness_z": st.get("slenderness_z"),
                "min_neck_diameter_mm": st.get("min_neck_diameter_mm"),
                "recommended_wall_loops": st.get("recommended_wall_loops"),
                "z_delamination_risk": st.get("z_delamination_risk"),
                "shelled": bool(sh.get("shelled", False)),
                "gyroid_active": bool(sh.get("gyroid_active", False)),
                "wall_range_mm": [sh.get("wall_min_target_mm"), sh.get("wall_max_target_mm")],
                "watertight": wt_flag,
                "connected_components": int(p_comps),
                "volume_saved_pct": round(v_saved, 2),
                "standing_stable": df.get("standing_stable"),
                "base_contact_area_mm2": round(_safe_float(df.get("base_contact_area_mm2")), 2),
                "slice_ok": bool(sl.get("slice_ok", False)),
                "slice_reason": sl.get("reason"),
            }
            print(
                f"  [Track B] {dt_b:.1f}s fits={ori.get('fits_bed')} wt={wt_flag} comps={p_comps} "
                f"gyroid={sh.get('gyroid_active')} vol_saved={v_saved:.1f}% slice={sl.get('slice_ok')}",
                flush=True,
            )
        except Exception as exc:
            rec["track_b_print"] = {"ok": False, "error": f"{type(exc).__name__}: {exc}", "traceback": traceback.format_exc()}
            print(f"  [Track B] FAILED: {exc}", flush=True)

        # Track C: DFA Assembly (functional + curved_valley seam cutting)
        try:
            t0 = time.perf_counter()
            res_c = design_and_verify_assembly(
                work_mfg,
                out_dir=m_out / "track_c_assembly",
                stem=stem,
                printer_name="bambu_a1_mini",
                material_name="PLA",
                strategy="functional",
                joint_type="auto",
                seam_mode="auto",
                run_slicer=False,
                export_step=True,
                generate_coupon=False,
                prim_model=prim_model,
                product_type=spec.get("product_type"),
            )
            dt_c = time.perf_counter() - t0
            vc = res_c.verification
            jtypes = [j.joint_type for j in res_c.joints]
            rec["track_c_assembly"] = {
                "ok": True,
                "time_s": round(dt_c, 2),
                "parts_count": len(res_c.parts),
                "joints_count": len(res_c.joints),
                "joint_types": jtypes,
                "all_watertight": bool(vc.all_watertight),
                "all_single_component": bool(vc.all_single_component),
                "max_collision_mm3": float(vc.max_collision_mm3),
                "collision_free": bool(vc.collision_free),
                "all_sweeps_pass": bool(vc.all_sweeps_pass),
                "all_fit_bed": bool(vc.all_fit_bed),
                "deadlock_free": bool(vc.deadlock_free_sequence),
                "step_valid": vc.step_valid,
                "step_solids": vc.step_solids,
                "notes": vc.notes,
            }
            print(
                f"  [Track C] {dt_c:.1f}s parts={len(res_c.parts)} joints={jtypes} "
                f"coll={vc.max_collision_mm3:.4f} step={vc.step_valid}",
                flush=True,
            )
        except Exception as exc:
            rec["track_c_assembly"] = {"ok": False, "error": f"{type(exc).__name__}: {exc}", "traceback": traceback.format_exc()}
            print(f"  [Track C] FAILED: {exc}", flush=True)

        # Track D: Factory DFM Injection + 2K Overmolding + Drawings
        try:
            t0 = time.perf_counter()
            res_d = run_factory_dfm_pipeline(
                work_mfg,
                out_dir=m_out / "track_d_factory",
                stem=stem,
                material_name="PC_ABS",
                wall_mm=2.2,
                enforce_draft=True,
                parting_mode="silhouette",
                add_lip_groove=True,
                auto_packaging=bool(spec["packaging"]),
                enable_ribs=True,
                enable_bosses=True,
                enable_snaps=True,
                enable_overmold=bool(spec["overmold"]),
                overmold_depth_mm=0.9,
                overmold_material="TPE_65A",
                generate_drawings=True,
                export_step=True,
                export_parametric=True,
                prim_model=prim_model,
                pull_axis="auto",
                product_type=spec.get("product_type"),
            )
            dt_d = time.perf_counter() - t0
            rd = res_d.report
            vd = res_d.verification
            inj = rd.get("injection_dfm", {})
            om = rd.get("overmolding", {})
            lip = rd.get("parting", {}).get("lip_groove", {})
            step_file = res_d.files.get("step")
            step_bytes = Path(step_file).stat().st_size if step_file and Path(step_file).exists() else 0
            rec["track_d_factory"] = {
                "ok": True,
                "time_s": round(dt_d, 2),
                "selected_axis": rd.get("mold_tonnage", {}).get("selected_axis"),
                "world_pull_axis": rd.get("mold_tonnage", {}).get("world_pull_axis"),
                "clamping_tonnage_t": rd.get("mold_tonnage", {}).get("clamping_tonnage_t"),
                "core_method": rd.get("draft_reconstruction", {}).get("core_method"),
                "sliders_total": len(rd.get("draft_post_upper", {}).get("sliders", [])) + len(rd.get("draft_post_lower", {}).get("sliders", [])),
                "multi_bridge_preserved": rd.get("draft_reconstruction", {}).get("multi_bridge_preserved"),
                "pre_zero_draft_pct": rd.get("draft_pre", {}).get("zero_draft_pct"),
                "a_surf_zero_u_l": [
                    rd.get("draft_post_upper", {}).get("surface_split", {}).get("a_surface_zero_draft_pct"),
                    rd.get("draft_post_lower", {}).get("surface_split", {}).get("a_surface_zero_draft_pct"),
                ],
                "b_side_zero_u_l": [
                    rd.get("draft_post_upper", {}).get("surface_split", {}).get("b_side_zero_draft_pct"),
                    rd.get("draft_post_lower", {}).get("surface_split", {}).get("b_side_zero_draft_pct"),
                ],
                "parting_mode_used": rd.get("parting", {}).get("split", {}).get("parting_mode"),
                "lip_groove_applied": lip.get("lip_groove_applied"),
                "lip_groove_reason": lip.get("reason"),
                "inner_shutoff_loops": lip.get("inner_shutoff_loops_applied", 0),
                "ribs_added": inj.get("ribs_total_added"),
                "bosses_placed": inj.get("bosses", {}).get("bosses_placed"),
                "snaps_placed": inj.get("snaps", {}).get("snaps_placed"),
                "snap_free_beam": inj.get("snaps", {}).get("free_beam_verified"),
                "overmolding_applied": om.get("overmolding_applied"),
                "overmold_pads": om.get("pads_count", 0),
                "overmold_pins": om.get("interlock_pins_added", 0),
                "overmold_reason": om.get("reason"),
                "packaging_collision_free": vd.get("packaging_collision_free"),
                "all_watertight": vd.get("all_watertight"),
                "all_single_component": vd.get("all_single_component"),
                "max_collision_mm3": vd.get("max_collision_mm3"),
                "step_valid": vd.get("step_valid"),
                "step_solids": vd.get("step_solids"),
                "step_bytes": int(step_bytes),
                "drawings_count": vd.get("drawings_count"),
            }
            print(
                f"  [Track D] {dt_d:.1f}s axis={rec['track_d_factory']['selected_axis']} "
                f"core={rec['track_d_factory']['core_method']} lip={lip.get('lip_groove_applied')} "
                f"ribs={inj.get('ribs_total_added')} boss={inj.get('bosses', {}).get('bosses_placed')} "
                f"snap={inj.get('snaps', {}).get('snaps_placed')} om={om.get('overmolding_applied')} "
                f"step={vd.get('step_valid')}",
                flush=True,
            )
        except Exception as exc:
            rec["track_d_factory"] = {"ok": False, "error": f"{type(exc).__name__}: {exc}", "traceback": traceback.format_exc()}
            print(f"  [Track D] FAILED: {exc}", flush=True)

        results["models"][stem] = rec
        summary_path.write_text(json.dumps(results, indent=2, ensure_ascii=False), encoding="utf-8")

    summary_path.write_text(json.dumps(results, indent=2, ensure_ascii=False), encoding="utf-8")
    return results


def main() -> int:
    parser = argparse.ArgumentParser(description="Run real-world multi-archetype stress audit across all 4 tracks.")
    parser.add_argument("--in-dir", type=Path, default=Path("benchmark_out/real_stress_v09/tripo_inputs"))
    parser.add_argument("--out-dir", type=Path, default=Path("benchmark_out/real_stress_v09/stress_runs_v09"))
    parser.add_argument("--summary", type=Path, default=Path("benchmark_out/real_stress_v09/stress_audit_v09_after.json"))
    parser.add_argument("--max-models", type=int, default=None)
    parser.add_argument("--start-idx", type=int, default=0)
    parser.add_argument("--end-idx", type=int, default=None)
    args = parser.parse_args()
    run_stress_audit(
        args.in_dir,
        args.out_dir,
        args.summary,
        max_models=args.max_models,
        start_idx=args.start_idx,
        end_idx=args.end_idx,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
