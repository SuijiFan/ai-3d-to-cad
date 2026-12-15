"""Real Tripo GLB end-to-end validation runner."""

from __future__ import annotations

import json
import os
from pathlib import Path
from typing import Any, Dict

from tripo_prod.config import get_preset_config
from tripo_prod.pipeline import optimize_tripo_model


def run_real_validation(out_root: Path) -> Dict[str, Any]:
    out_root.mkdir(parents=True, exist_ok=True)
    summary: Dict[str, Any] = {}

    jobs = [
        {
            "name": "nagi_chair",
            "input": Path(os.getenv("TRIPO_REAL_NAGI_GLB", "benchmarks/assets/nagi_tripo.glb")),
            "preset": "hybrid",
            "overrides": {
                "target_height_mm": 780.0,
                "symmetry": "auto",
                "exports": ("glb", "stl", "step", "blend"),
            },
        },
        {
            "name": "jade_cicada",
            "input": Path(os.getenv("TRIPO_REAL_CICADA_GLB", "benchmarks/assets/jade_cicada_tripo.glb")),
            "preset": "organic",
            "overrides": {
                "target_length_mm": 200.0,
                "shell_wall_mm": 3.0,
                "open_bottom": True,
                "exports": ("glb", "stl", "blend"),
            },
        },
    ]

    for job in jobs:
        if not job["input"].exists():
            summary[job["name"]] = {"skipped": f"missing {job['input']}"}
            continue
        cfg = get_preset_config(job["preset"], **job["overrides"])
        res = optimize_tripo_model(job["input"], out_root / job["name"], config=cfg, preset=job["preset"])
        rep = res.report
        summary[job["name"]] = {
            "time_s": round(rep["total_time_s"], 2),
            "resolved_mode": rep["resolved_mode"],
            "raw_faces": rep["stage0_raw"]["n_faces"],
            "working_faces": rep["stage1_preprocess"]["working_faces"],
            "watertight": rep["stage5_engineering"]["watertight"],
            "extents_mm": [round(x, 2) for x in rep["stage5_engineering"]["extents_mm"]],
            "raw_nni_deg": round(rep["stage0_raw"]["nni_deg_rms"], 3),
            "nni_before_deg": round(rep["stage3_denoising"]["nni_deg_rms_before"], 3),
            "nni_after_deg": round(rep["stage3_denoising"]["nni_deg_rms_after"], 3),
            "nni_reduction_pct": round(rep["stage3_denoising"]["nni_reduction_pct"], 1),
            "sym_before_mm": round(rep["stage2_alignment"]["pre_sym_mean_dist_mm"], 3),
            "sym_after_mm": round(rep["stage2_alignment"]["post_sym_mean_dist_mm"], 4),
            "sym_enforced": rep["stage2_alignment"]["symmetry_enforced"],
            "analytical_area_pct": round(rep["stage4_primitives"]["analytical_area_pct"], 1),
            "parts_count": rep["stage4_primitives"].get("parts", {}).get("n_parts", 1),
            "shell": rep["stage5_engineering"]["shell"],
            "dfm": rep["stage5_engineering"]["dfm"],
            "step_audit": rep["stage6_exports"].get("step_audit"),
            "files": res.files,
        }

    (out_root / "real_summary.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps(summary, indent=2, ensure_ascii=False))
    return summary


if __name__ == "__main__":
    run_real_validation(Path("benchmark_out/real"))
