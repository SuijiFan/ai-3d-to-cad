"""Product-Semantic Production BOM & Tooling Benchmark Suite across 16 Real Models (v1.2)."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import time
import traceback
from typing import Any, Dict, List, Optional, Tuple

import fast_simplification
import numpy as np
import trimesh

from tripo_prod import __version__
from tripo_prod.assembly import design_and_verify_assembly
from tripo_prod.factory_pipeline import run_factory_dfm_pipeline
from benchmarks.real_world_stress_suite import DEFAULT_MODEL_SPECS


MODEL_MAP: List[Tuple[str, str, str]] = [
    ("01_cordless_ergo_drill", "benchmark_out/real_stress_v09/stress_runs_v09", "power_tool"),
    ("02_cantilever_gooseneck_lamp", "benchmark_out/real_stress_v09/stress_runs_v09", "cantilever_lamp"),
    ("03_class_a_aroma_diffuser", "benchmark_out/real_stress_v11/wave1_spotcheck", "bottle_diffuser"),
    ("04_real_shared_helmet", "benchmark_out/real_stress_v09/stress_runs_v09", "safety_helmet"),
    ("05_real_docking_station", "benchmark_out/real_stress_v09/stress_runs_v09", "docking_station"),
    ("06_real_jade_frog", "benchmark_out/real_stress_v09/stress_runs_v09", "figurine"),
    ("07_real_floating_baby", "benchmark_out/real_stress_v09/stress_runs_v09", "figurine"),
    ("08_real_cat_tumbler", "benchmark_out/real_stress_v11/wave1_spotcheck", "toy_tumbler"),
    ("09_over_ear_headphones", "benchmark_out/real_stress_v11/stress_runs_v11_after", "over_ear_headphones"),
    ("10_desktop_dac_controller", "benchmark_out/real_stress_v11/stress_runs_v11_after", "desktop_enclosure"),
    ("11_finned_espresso_maker", "benchmark_out/real_stress_v11/stress_runs_v11_after", "espresso_machine"),
    ("12_hollow_ring_hair_dryer", "benchmark_out/real_stress_v11/stress_runs_v11_after", "hair_dryer"),
    ("13_handheld_gaming_console", "benchmark_out/real_stress_v11/stress_runs_v11_after", "handheld_console"),
    ("14_perforated_lattice_lamp", "benchmark_out/real_stress_v11/stress_runs_v11_after", "perforated_lamp"),
    ("15_gooseneck_electric_kettle", "benchmark_out/real_stress_v11/stress_runs_v11_after", "electric_kettle"),
    ("16_tws_charging_case_open", "benchmark_out/real_stress_v11/stress_runs_v11_after", "tws_cradle"),
]


def _load_canonical_mfg(stl_path: Path, max_faces: int = 180000) -> trimesh.Trimesh:
    m = trimesh.load(stl_path, force="mesh")
    if len(m.faces) > max_faces:
        pts, tri = fast_simplification.simplify(
            np.asarray(m.vertices, dtype=np.float32),
            np.asarray(m.faces, dtype=np.int32),
            target_count=max_faces,
        )
        m = trimesh.Trimesh(vertices=pts, faces=tri, process=True)
        m.fix_normals()
    return m


def _passes(rec: Dict[str, Any]) -> bool:
    """A successful command or a generic fallback is not a verified product split."""
    tc, td = rec["track_c"], rec["track_d"]
    names = tc.get("part_names", [])
    return bool(
        tc.get("ok") and td.get("ok")
        and tc.get("assembly_mode") in ("product_semantic_bom", "product_semantic_single_part")
        and not tc.get("semantic_fallback")
        and tc.get("split_volume_delta_mm3") is not None
        and tc.get("step_valid") and tc.get("step_solids") == tc.get("parts_count") == len(names) == len(set(names)) > 0
        and sorted(names) == sorted(p["name"] for p in td.get("production_parts_summary", []))
        and tc.get("collision_free") and tc.get("deadlock_free") and tc.get("all_sweeps_pass")
        and all(t.get("all_watertight") and t.get("all_single_component") for t in (tc, td))
        and td.get("step_valid") and td.get("step_solids", 0) > 0 and td.get("drawings_count", 0) > 0
        and td.get("factory_mode") in ("enclosure_groups", "solid_part_mold_analysis")
        and (td.get("factory_mode") != "enclosure_groups" or td.get("collision_free"))
        and td.get("packaging_collision_free") is not False
        and td.get("overmold_collision_free") is not False
    )


def _run_assembly(work_mfg: trimesh.Trimesh, m_out: Path, stem: str, ptype: str) -> Dict[str, Any]:
    t0 = time.perf_counter()
    res_c = design_and_verify_assembly(
        work_mfg,
        out_dir=m_out / "track_c_assembly",
        stem=stem,
        printer_name="bambu_x1c",
        material_name="PLA",
        strategy="auto",
        joint_type="auto",
        seam_mode="auto",
        run_slicer=False,
        export_step=True,
        generate_coupon=False,
        product_type=ptype,
        split_intent="production",
    )
    dt_c = time.perf_counter() - t0
    vc = res_c.verification
    bom = res_c.bom
    return {
        "ok": True,
        "time_s": round(dt_c, 2),
        "assembly_mode": bom.get("assembly_mode"),
        "part_names": [p["role"] for p in bom.get("parts", [])],
        "processes": bom.get("processes", {}),
        "parts_count": int(bom.get("parts_count", 0)),
        "joints_count": int(bom.get("joints_count", 0)),
        "all_watertight": bool(vc.all_watertight),
        "all_single_component": bool(vc.all_single_component),
        "all_sweeps_pass": bool(vc.all_sweeps_pass),
        "split_volume_delta_mm3": bom.get("split_volume_delta_mm3"),
        "collision_free": bool(vc.collision_free),
        "max_collision_mm3": float(vc.max_collision_mm3),
        "deadlock_free": bool(vc.deadlock_free_sequence),
        "step_valid": vc.step_valid,
        "step_solids": int(vc.step_solids or 0),
        "fits_bed": {p["role"]: bool(p.get("fits_bed", False)) for p in bom.get("parts", [])},
        "recommended_printer": bom.get("recommended_printer"),
        "semantic_fallback": bool(bom.get("semantic_fallback", False)),
        "semantic_notes": bom.get("semantic_notes", []),
    }


def run_suite(
    out_dir: Path,
    start_idx: int = 0,
    end_idx: Optional[int] = None,
) -> Dict[str, Any]:
    out_dir.mkdir(parents=True, exist_ok=True)
    hi = end_idx if end_idx is not None else len(MODEL_MAP)
    if not 0 <= start_idx < hi <= len(MODEL_MAP):
        raise ValueError("Expected a nonempty slice within MODEL_MAP")
    slice_specs = MODEL_MAP[start_idx:hi]
    records: List[Dict[str, Any]] = []

    for stem, root_str, ptype in slice_specs:
        stl_path = Path(root_str) / stem / "track_a_optimize" / f"{stem}_mfg.stl"
        m_out = out_dir / stem
        m_out.mkdir(parents=True, exist_ok=True)
        spec = DEFAULT_MODEL_SPECS.get(stem, {})
        print(f"=== [{stem}] product_type={ptype} ===", flush=True)
        work_mfg = _load_canonical_mfg(stl_path)

        rec: Dict[str, Any] = {
            "stem": stem,
            "product_type": ptype,
            "source_stl": str(stl_path),
        }

        # Track C: Product-Semantic Production BOM Split
        try:
            tc = _run_assembly(work_mfg, m_out, stem, ptype)
            rec["track_c"] = tc
            print(
                f"  [Track C] {tc['time_s']:.1f}s parts={tc['parts_count']} "
                f"col={tc['collision_free']} dbg={tc['deadlock_free']} "
                f"step_solids={tc['step_solids']} rec_printer={tc['recommended_printer']}",
                flush=True,
            )
        except Exception as exc:
            rec["track_c"] = {"ok": False, "error": f"{type(exc).__name__}: {exc}", "traceback": traceback.format_exc()}
            print(f"  [Track C] FAILED: {exc}", flush=True)

        # Track D: Product-Semantic Factory DFM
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
                auto_packaging=bool(spec.get("packaging", False)),
                enable_ribs=True,
                enable_bosses=True,
                enable_snaps=True,
                enable_overmold=bool(spec.get("overmold", False)),
                overmold_depth_mm=0.9,
                overmold_material="TPE_65A",
                generate_drawings=True,
                export_step=True,
                export_parametric=True,
                pull_axis="auto",
                product_type=ptype,
            )
            dt_d = time.perf_counter() - t0
            rd = res_d.report
            vd = res_d.verification
            rec["track_d"] = {
                "ok": True,
                "time_s": round(dt_d, 2),
                "factory_mode": rd.get("factory_mode"),
                "enclosure_groups": rd.get("enclosure_groups", []),
                "production_parts_summary": [
                    {
                        "name": pr.get("name"),
                        "routing_mode": pr.get("routing_mode"),
                        "process": pr.get("process"),
                        "pull_axis": pr.get("pull_axis"),
                        "undercut_pct": pr.get("undercut_pct"),
                        "slider_count": pr.get("slider_count"),
                        "tonnage_t": pr.get("tonnage_t"),
                    }
                    for pr in rd.get("production_parts", [])
                ],
                "step_valid": vd.get("step_valid"),
                "step_solids": int(vd.get("step_solids", 0)),
                "drawings_count": int(vd.get("drawings_count", 0)),
                "all_watertight": bool(vd.get("all_watertight", False)),
                "all_single_component": bool(vd.get("all_single_component")),
                "collision_free": vd.get("collision_free"),
                "packaging_collision_free": vd.get("packaging_collision_free"),
                "overmold_collision_free": vd.get("overmold_collision_free"),
            }
            print(
                f"  [Track D] {dt_d:.1f}s mode={rec['track_d']['factory_mode']} "
                f"groups={len(rec['track_d']['enclosure_groups'])} "
                f"step_valid={vd.get('step_valid')} solids={vd.get('step_solids')} dwg={vd.get('drawings_count')}",
                flush=True,
            )
        except Exception as exc:
            rec["track_d"] = {"ok": False, "error": f"{type(exc).__name__}: {exc}", "traceback": traceback.format_exc()}
            print(f"  [Track D] FAILED: {exc}", flush=True)

        rec["gates_pass"] = _passes(rec)
        records.append(rec)

    payload = {
        "version": __version__,
        "start_idx": start_idx,
        "end_idx": hi,
        "models_count": len(records),
        "all_gates_pass": all(r["gates_pass"] for r in records),
        "models": records,
    }
    if start_idx == 0 and hi >= len(MODEL_MAP):
        out_json = out_dir / "production_split_audit_v12.json"
    else:
        out_json = out_dir / f"shard_{start_idx}_{hi}.json"
    out_json.write_text(json.dumps(payload, indent=2, ensure_ascii=False), encoding="utf-8")
    return payload


def merge_shards(out_dir: Path) -> Dict[str, Any]:
    """Merge per-shard JSON files into `production_split_audit_v12.json` in canonical model order."""
    by_stem: Dict[str, Dict[str, Any]] = {}
    for p in sorted(out_dir.glob("shard_*.json"), key=lambda path: path.stat().st_mtime_ns):
        data = json.loads(p.read_text(encoding="utf-8"))
        for rec in data.get("models", []):
            rec["gates_pass"] = _passes(rec)
            by_stem[rec["stem"]] = rec
    ordered = [by_stem[s] for s, _, _ in MODEL_MAP if s in by_stem]
    merged = {
        "version": __version__,
        "models_count": len(ordered),
        "all_gates_pass": len(ordered) == len(MODEL_MAP) and all(r.get("gates_pass", False) for r in ordered),
        "models": ordered,
    }
    out_json = out_dir / "production_split_audit_v12.json"
    out_json.write_text(json.dumps(merged, indent=2, ensure_ascii=False), encoding="utf-8")
    return merged


def main() -> int:
    parser = argparse.ArgumentParser(description="Run v1.2 Product-Semantic Track C + D benchmark suite.")
    parser.add_argument("--out-dir", type=Path, default=Path("benchmark_out/production_split_v12"))
    parser.add_argument("--start-idx", type=int, default=0)
    parser.add_argument("--end-idx", type=int, default=None)
    parser.add_argument("--merge", action="store_true", help="Merge shard_*.json into production_split_audit_v12.json")
    args = parser.parse_args()

    if args.merge:
        merged = merge_shards(args.out_dir)
        print(json.dumps({"models_count": merged["models_count"], "all_gates_pass": merged["all_gates_pass"]}, indent=2))
        return 0 if merged["all_gates_pass"] else 1

    res = run_suite(args.out_dir, start_idx=args.start_idx, end_idx=args.end_idx)
    print(json.dumps({"models_count": res["models_count"], "all_gates_pass": res["all_gates_pass"]}, indent=2))
    return 0 if res["all_gates_pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
