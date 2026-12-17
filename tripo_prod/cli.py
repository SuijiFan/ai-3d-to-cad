"""CLI entry point for tripo_prod."""

from __future__ import annotations

import argparse
from dataclasses import replace
import json
from pathlib import Path
import sys
from typing import List, Optional, Tuple

import numpy as np
import trimesh

from . import __version__
from .alignment import align_and_symmetrize
from .assembly import design_and_verify_assembly
from .blender_backend import run_blender_workbench_4views
from .config import PRESETS, get_preset_config
from .denoising import denoise_hybrid, denoise_parts_seam_locked
from .diagnostics import diagnose_mesh
from .engineering import condition_for_manufacturing
from .factory_pipeline import run_factory_dfm_pipeline
from .mold_profiles import INJECTION_MATERIALS
from .packaging import load_packaging_spec
from .pipeline import optimize_tripo_model
from .preprocess import _compute_scale_factor, load_and_preprocess, load_and_preprocess_parts
from .primitives import PrimitiveModel, fit_and_regularize_primitives
from .print_optimizer import optimize_for_3d_printing
from .print_profiles import MATERIAL_PROFILES, PRINTER_PROFILES
from .product_split import PRODUCT_TYPES
from .tripo_v35_adapter import (
    TRIPO_V35_RECIPES,
    load_tripo_scene,
    run_tripo_v35_generate,
    run_tripo_v35_post,
    run_tripo_v35_task_op,
)


THEN_CHOICES = ["none", "diagnose", "preview", "optimize", "print-opt", "assemble", "factory-dfm"]


def _add_then_chain_args(p: argparse.ArgumentParser) -> None:
    p.add_argument("--then", choices=THEN_CHOICES, default="none")
    p.add_argument("--then-out", type=Path, default=None, help="Output directory when --then triggers downstream pipeline")
    p.add_argument("--then-preset", choices=sorted(PRESETS), default=None, help="Preset forwarded to downstream --then command")
    p.add_argument("--then-target-height-mm", type=float, default=None, help="Target height (mm) forwarded to --then command")
    p.add_argument("--then-printer", choices=sorted(PRINTER_PROFILES), default=None, help="Printer profile forwarded to --then print-opt/assemble")
    p.add_argument("--then-material", default=None, help="Material profile forwarded to --then print-opt/assemble/factory-dfm")


def _run_then_chain(
    args: argparse.Namespace,
    asset_path_str: Optional[str],
    task_json_path: Optional[Path] = None,
) -> Optional[int]:
    then_cmd = getattr(args, "then", "none")
    if then_cmd == "none" or getattr(args, "dry_run", False) or not asset_path_str:
        return None
    asset_p = Path(asset_path_str)
    if not asset_p.is_file():
        return None
    then_out = getattr(args, "then_out", None) or (asset_p.parent / f"{asset_p.stem}_{then_cmd.replace('-', '_')}")
    sub_argv: List[str] = [then_cmd, str(asset_p)]
    if then_cmd != "diagnose":
        sub_argv.extend(["-o", str(then_out)])
    if task_json_path and Path(task_json_path).is_file() and then_cmd != "preview":
        sub_argv.extend(["--tripo-task-json", str(task_json_path)])
    if getattr(args, "then_preset", None) and then_cmd in ("optimize", "print-opt", "assemble", "factory-dfm"):
        sub_argv.extend(["--preset", str(args.then_preset)])
    if getattr(args, "then_target_height_mm", None) is not None and then_cmd in ("optimize", "print-opt", "assemble", "factory-dfm"):
        sub_argv.extend(["--target-height-mm", str(args.then_target_height_mm)])
    if getattr(args, "then_printer", None) and then_cmd in ("print-opt", "assemble"):
        sub_argv.extend(["--printer", str(args.then_printer)])
    if getattr(args, "then_material", None) and then_cmd in ("print-opt", "assemble", "factory-dfm"):
        sub_argv.extend(["--material", str(args.then_material)])
    return main(sub_argv)


def _prepare_clean_mesh_and_parts(
    args: argparse.Namespace,
    allow_native_parts: bool = False,
) -> Tuple[trimesh.Trimesh, PrimitiveModel, Optional[List[Tuple[str, trimesh.Trimesh]]]]:
    """Run Stages 0-4 cleanly so raw Tripo GLB (including H3.5/P2/multipart) or STL enters print-opt / assemble / factory-dfm ready."""
    tj = getattr(args, "tripo_task_json", None)
    cfg = get_preset_config(
        getattr(args, "preset", "auto"),
        target_height_mm=getattr(args, "target_height_mm", None),
        target_length_mm=getattr(args, "target_length_mm", None),
        target_width_mm=getattr(args, "target_width_mm", None),
        target_max_dim_mm=getattr(args, "target_max_dim_mm", None),
        input_units=getattr(args, "input_units", None),
        working_faces=getattr(args, "working_faces", None),
        printer=getattr(args, "printer", "bambu_x1c"),
        material=getattr(args, "material", "PLA"),
        shell_wall_mm=getattr(args, "shell_wall_mm", None),
        open_bottom=getattr(args, "open_bottom", False),
        tripo_task_json=str(tj) if tj else None,
        use_native_parts=not bool(getattr(args, "ignore_native_parts", False)),
    )
    sig_parts, combined_raw, src_info = load_tripo_scene(args.input, task_json=cfg.tripo_task_json)
    if (
        src_info.source_profile == "tripo_p2_quad"
        and getattr(args, "preset", "auto") == "auto"
        and cfg.symmetry == "auto"
    ):
        cfg = replace(cfg, symmetry="off")
    native_canon: Optional[List[Tuple[str, trimesh.Trimesh]]] = None
    want_native = (
        allow_native_parts
        and cfg.use_native_parts
        and src_info.is_native_multipart
        and len(sig_parts) >= 2
        and getattr(args, "strategy", "auto") in ("auto", "native_parts")
    )
    preserve = getattr(args, "product_type", None) == "auto" and getattr(args, "strategy", "auto") in ("auto", "native_parts")
    if want_native:
        cleaned_parts, m_work, _ = load_and_preprocess_parts(
            args.input, cfg, preloaded_scene=(sig_parts, combined_raw, src_info), preserve_solids=preserve,
        )
    else:
        cleaned_parts = []
        m_work, _ = load_and_preprocess(
            args.input, cfg, preloaded_scene=(sig_parts, combined_raw, src_info), preserve_solids=preserve,
        )

    diag0 = diagnose_mesh(
        m_work,
        crease_angle_deg=cfg.crease_angle_deg,
        include_probes=True,
        max_diag_faces=350000,
    )
    mode = cfg.mode if cfg.mode != "auto" else diag0.get("suggested_mode", "hybrid")
    m_align, align_meta = align_and_symmetrize(m_work, cfg)
    T_align = np.asarray(align_meta.get("align_matrix", np.eye(4)), dtype=np.float64)

    post_scale, _ = _compute_scale_factor(m_align, cfg, source_info=src_info)
    if abs(post_scale - 1.0) > 1e-4 and (
        cfg.target_height_mm is not None
        or cfg.target_length_mm is not None
        or cfg.target_width_mm is not None
        or cfg.target_max_dim_mm is not None
    ):
        m_align.apply_scale(post_scale)
        dz = -float(m_align.bounds[0, 2])
        m_align.apply_translation([0.0, 0.0, dz])
        T_p = np.diag([post_scale, post_scale, post_scale, 1.0])
        T_p[2, 3] = dz
        T_align = T_p @ T_align

    if want_native and cleaned_parts:
        native_canon = []
        for pname, pm in cleaned_parts:
            pmc = pm.copy()
            pmc.apply_transform(T_align)
            native_canon.append((pname, pmc))
        if len(native_canon) >= 2:
            native_canon, _ = denoise_parts_seam_locked(
                native_canon,
                cfg,
                resolved_mode=mode,
                source_profile=src_info.source_profile,
            )

    m_den, _ = denoise_hybrid(
        m_align,
        cfg,
        resolved_mode=mode,
        source_profile=src_info.source_profile,
    )
    if cfg.enable_primitives and mode in ("hard-surface", "hybrid"):
        m_reg, prim_model, _ = fit_and_regularize_primitives(
            m_den, cfg, has_x_sym=bool(align_meta.get("symmetry_enforced"))
        )
    else:
        m_reg = m_den
        prim_model = PrimitiveModel(face_patch_ids=np.full(len(m_reg.faces), -1, dtype=np.int64), patches={})
    return m_reg, prim_model, native_canon


def _prepare_clean_mesh(args: argparse.Namespace) -> tuple[trimesh.Trimesh, object]:
    """Run Stages 0-4 so raw Tripo GLB or clean STL enters print-opt / assemble aligned and denoised."""
    m_reg, prim_model, _ = _prepare_clean_mesh_and_parts(args, allow_native_parts=False)
    return m_reg, prim_model


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="ai-3d-to-cad",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        description=(
            "Convert AI 3D meshes (Tripo 3.5, Hunyuan3D, Meshy, Trellis, GLB/STL) into STEP CAD, "
            "multi-part 3D prints, Bambu G-code & injection-molding DFM drawings\n"
            "AI 3D 模型转 STEP 实体 CAD、3D打印自动拆件切片与工厂注塑 DFM 工程图引擎（兼容 ai-3d-to-cad / tripo-prod 命令）"
        ),
        epilog=(
            "Examples / 示例 (commands `ai-3d-to-cad` and `tripo-prod` are aliases / 双命令等效):\n"
            "  ai-3d-to-cad diagnose model.glb --tripo-task-json tripo-task.json\n"
            "  ai-3d-to-cad optimize model.glb -o out/opt --preset tripo-h35 --preserve-textures auto\n"
            "  ai-3d-to-cad print-opt model.glb -o out/print --printer bambu_x1c --material PLA\n"
            "  ai-3d-to-cad split model.stl parts.glb -o out/split --max-parts 8\n"
            "  ai-3d-to-cad assemble parts.glb -o out/asm --strategy native_parts --joint-type dowel_keyed\n"
            "  ai-3d-to-cad factory-dfm shell.glb -o out/dfm --material PC_ABS --wall-mm 2.2 --auto-packaging\n"
            "\n"
            "Docs / 文档: https://github.com/SuijiFan/ai-3d-to-cad"
        ),
    )
    parser.add_argument("--version", action="version", version=f"%(prog)s {__version__}")
    sub = parser.add_subparsers(dest="command", required=True)

    # diagnose
    p_diag = sub.add_parser("diagnose", help="Inspect raw mesh topology, Tripo 3.5 metadata, noise, planarity, and symmetry")
    p_diag.add_argument("input", type=Path, help="Input mesh (.glb/.gltf/.3mf/.obj/.stl)")
    p_diag.add_argument("--crease-angle", type=float, default=28.0)
    p_diag.add_argument("--tripo-task-json", type=Path, default=None, help="Optional Tripo v3 task ledger JSON")

    # optimize
    p_opt = sub.add_parser("optimize", help="Run full 7-stage optimization pipeline on a Tripo 3D model")
    p_opt.add_argument("input", type=Path, help="Input mesh (.glb/.gltf/.3mf/.obj/.stl)")
    p_opt.add_argument("-o", "--out", type=Path, required=True, help="Output directory")
    p_opt.add_argument("--preset", choices=sorted(PRESETS), default="auto")
    p_opt.add_argument("--mode", choices=["auto", "hard-surface", "hybrid", "organic"], default=None)
    p_opt.add_argument("--up-axis", choices=["auto", "y", "z"], default=None)
    p_opt.add_argument("--input-units", choices=["auto", "meters", "mm"], default=None, help="Explicit or auto Tripo auto_size units")
    p_opt.add_argument("--tripo-task-json", type=Path, default=None, help="Optional Tripo v3 task ledger JSON")
    p_opt.add_argument("--preserve-textures", choices=["auto", "bake", "off"], default=None, help="Bake source GLB textures (e.g. --delight PBR) onto optimized mesh")
    p_opt.add_argument("--texture-bake-res", type=int, default=None, help="Baked PBR image resolution (default: 2048)")
    p_opt.add_argument("--ignore-native-parts", action="store_true", help="Treat multi-part Tripo H3.5 GLB as unified single mesh")
    p_opt.add_argument("--target-height-mm", type=float, default=None)
    p_opt.add_argument("--target-length-mm", type=float, default=None)
    p_opt.add_argument("--target-width-mm", type=float, default=None)
    p_opt.add_argument("--target-max-dim-mm", type=float, default=None)
    p_opt.add_argument("--working-faces", type=int, default=None, help="Target working faces (0=auto-cap H3.5 >650k to 600k, -1=keep raw)")
    p_opt.add_argument("--symmetry", choices=["auto", "force", "off"], default=None)
    p_opt.add_argument("--shell-wall-mm", type=float, default=None)
    p_opt.add_argument("--open-bottom", action="store_true", default=None)
    p_opt.add_argument("--drain-hole-mm", type=float, default=None)
    p_opt.add_argument("--snap-nominal-mm", type=float, default=None)
    p_opt.add_argument("--nurbs-continuity", choices=["g2_subd", "c0_pn"], default=None, help="CAD Tier-C NURBS continuity (default: g2_subd Catmull-Clark SubD Bezier)")
    p_opt.add_argument("--micro-detail", type=float, default=None, help="Dual-band organic micro-detail strength [0..1] (0=clean)")
    p_opt.add_argument("--adaptive-wall", action="store_true", help="Organic medial-radius adaptive variable wall thickness")
    p_opt.add_argument("--infill-lattice", choices=["none", "gyroid"], default=None, help="Organic internal self-supporting TPMS Gyroid lattice")
    p_opt.add_argument("--gyroid-period-mm", type=float, default=None, help="Gyroid TPMS unit cell period in mm (default: 16.0)")
    p_opt.add_argument("--gyroid-wall-mm", type=float, default=None, help="Gyroid TPMS strut/sheet thickness in mm (default: 1.4)")
    p_opt.add_argument("--exports", type=str, default=None, help="Comma-separated: glb,stl,3mf,obj,blend,step")
    p_opt.add_argument("--quad-remesh", type=int, default=None, help="Optional Quadriflow face target for GLB/BLEND")
    p_opt.add_argument("--render-max-faces", type=int, default=None, help="Max render faces in Blender GLB/BLEND (0/-1=full working mesh, default: 150000)")
    p_opt.add_argument("--no-blender", action="store_true", help="Disable Blender backend (use pure Python)")
    p_opt.add_argument("--no-qa-render", action="store_true", help="Skip Blender Clay/Zebra QA rendering")

    # split
    p_split = sub.add_parser("split", help="Auto-split one or more models into STL parts and a colored GLB without joints")
    p_split.add_argument("inputs", type=Path, nargs="+", help="Input models (.glb/.gltf/.3mf/.obj/.stl)")
    p_split.add_argument("-o", "--out", type=Path, required=True)
    p_split.add_argument("--target-parts", type=int, help="Request a part count, preserving existing solids")
    p_split.add_argument("--max-parts", type=int, default=8, help="Budget for inferred splits (default 8)")
    p_split.add_argument("--input-units", choices=["auto", "meters", "mm"], default="auto")
    p_split.add_argument("--target-max-dim-mm", type=float)
    p_split.add_argument("--working-faces", type=int, default=0, help="Working face budget (0=auto, -1=keep raw)")

    # print-opt
    p_pr = sub.add_parser("print-opt", help="Optimize orientation, hollow/drain, DFM & slice in Bambu Studio")
    p_pr.add_argument("input", type=Path, help="Input mesh (.glb/.gltf/.3mf/.obj/.stl)")
    p_pr.add_argument("-o", "--out", type=Path, required=True, help="Output directory")
    p_pr.add_argument("--preset", choices=sorted(PRESETS), default="auto")
    p_pr.add_argument("--tripo-task-json", type=Path, default=None, help="Optional Tripo v3 task ledger JSON")
    p_pr.add_argument("--input-units", choices=["auto", "meters", "mm"], default=None, help="Explicit or auto Tripo auto_size units")
    p_pr.add_argument("--printer", choices=sorted(PRINTER_PROFILES), default="bambu_x1c")
    p_pr.add_argument("--material", choices=sorted(MATERIAL_PROFILES), default="PLA")
    p_pr.add_argument("--target-height-mm", type=float, default=None)
    p_pr.add_argument("--target-length-mm", type=float, default=None)
    p_pr.add_argument("--target-width-mm", type=float, default=None)
    p_pr.add_argument("--target-max-dim-mm", type=float, default=None)
    p_pr.add_argument("--working-faces", type=int, default=None, help="Target working faces (0=auto-cap H3.5 >650k to 600k, -1=keep raw)")
    p_pr.add_argument("--shell-wall-mm", type=float, default=None)
    p_pr.add_argument("--open-bottom", action="store_true", default=False)
    p_pr.add_argument("--drain-hole-mm", type=float, default=None)
    p_pr.add_argument("--layer-height-mm", type=float, default=None)
    p_pr.add_argument("--infill-pct", type=int, default=None)
    p_pr.add_argument("--wall-loops", type=int, default=None, help="Perimeter shell loops (auto-boosted for slender Z necks when omitted)")
    p_pr.add_argument("--adaptive-wall", action="store_true", help="Medial-radius adaptive variable wall thickness (organic SDF)")
    p_pr.add_argument("--infill-lattice", choices=["none", "gyroid"], default="none", help="Optional connected internal TPMS Gyroid lattice")
    p_pr.add_argument("--gyroid-period-mm", type=float, default=16.0, help="Gyroid TPMS unit cell period in mm")
    p_pr.add_argument("--gyroid-wall-mm", type=float, default=1.4, help="Gyroid TPMS sheet thickness in mm")
    p_pr.add_argument("--no-coupon", action="store_true")
    p_pr.add_argument("--no-slice", action="store_true")

    # assemble
    p_asm = sub.add_parser("assemble", help="Decompose into printable interlocking parts with joints, STEP & Bambu G-code")
    p_asm.add_argument("input", type=Path, help="Input mesh (.glb/.gltf/.3mf/.obj/.stl)")
    p_asm.add_argument("-o", "--out", type=Path, required=True, help="Output directory")
    p_asm.add_argument("--preset", choices=sorted(PRESETS), default="auto")
    p_asm.add_argument("--tripo-task-json", type=Path, default=None, help="Optional Tripo v3 task ledger JSON")
    p_asm.add_argument("--input-units", choices=["auto", "meters", "mm"], default=None, help="Explicit or auto Tripo auto_size units")
    p_asm.add_argument("--printer", choices=sorted(PRINTER_PROFILES), default="bambu_x1c")
    p_asm.add_argument("--material", choices=sorted(MATERIAL_PROFILES), default="PLA")
    p_asm.add_argument("--strategy", choices=["auto", "native_parts", "functional", "build_volume"], default="auto")
    p_asm.add_argument("--ignore-native-parts", action="store_true", help="Ignore native GLB parts and force geometric splitting")
    p_asm.add_argument("--joint-type", choices=["auto", "dowel_keyed", "dovetail", "rabbet_lip", "screw_boss"], default="auto")
    p_asm.add_argument("--max-parts", type=int, default=8)
    p_asm.add_argument("--target-parts", type=int, help="Requested auto part count before optional print-bed cuts")
    p_asm.add_argument("--target-height-mm", type=float, default=None)
    p_asm.add_argument("--target-length-mm", type=float, default=None)
    p_asm.add_argument("--target-width-mm", type=float, default=None)
    p_asm.add_argument("--target-max-dim-mm", type=float, default=None)
    p_asm.add_argument("--working-faces", type=int, default=None, help="Target working faces (0=auto-cap H3.5 >650k to 600k, -1=keep raw)")
    p_asm.add_argument("--shell-wall-mm", type=float, default=None)
    p_asm.add_argument("--open-bottom", action="store_true", default=False)
    p_asm.add_argument("--no-build-volume-split", action="store_true")
    p_asm.add_argument("--seam-mode", choices=["planar", "curved_valley", "auto"], default="auto", help="Organic 3D curved seam mode vs planar")
    ptype_choices = ["auto", "generic", *[pt for pt in PRODUCT_TYPES if pt != "generic"]]
    p_asm.add_argument("--product-type", choices=ptype_choices, default="auto", help="Auto preserves parts and detects structural seams. Generic uses the legacy geometric planner.")
    p_asm.add_argument("--split-intent", choices=["production", "print"], default="production", help="Semantic production BOM (default) vs print-bed forced splitting")
    p_asm.add_argument("--no-step", action="store_true")
    p_asm.add_argument("--no-slice", action="store_true")

    # factory-dfm
    p_fd = sub.add_parser("factory-dfm", help="Run v0.5+ Factory DFM, injection-enclosure, packaging & 2D drawing engine")
    p_fd.add_argument("input", type=Path, help="Input mesh (.glb/.gltf/.3mf/.obj/.stl)")
    p_fd.add_argument("-o", "--out", type=Path, required=True, help="Output directory")
    p_fd.add_argument("--preset", choices=sorted(PRESETS), default="auto")
    p_fd.add_argument("--tripo-task-json", type=Path, default=None, help="Optional Tripo v3 task ledger JSON")
    p_fd.add_argument("--input-units", choices=["auto", "meters", "mm"], default=None, help="Explicit or auto Tripo auto_size units")
    p_fd.add_argument("--material", choices=sorted(INJECTION_MATERIALS), default="PC_ABS")
    p_fd.add_argument("--wall-mm", type=float, default=None)
    p_fd.add_argument("--draft-deg", type=float, default=None)
    p_fd.add_argument("--pull-axis", choices=["z", "x", "y", "auto"], default="z")
    p_fd.add_argument("--projection", choices=["third_angle", "first_angle"], default="third_angle")
    p_fd.add_argument("--parting-mode", choices=["silhouette", "planar", "crease"], default="silhouette")
    p_fd.add_argument("--reveal", choices=["v_groove", "u_groove", "step_offset", "none"], default="v_groove")
    p_fd.add_argument("--reveal-width-mm", type=float, default=0.5)
    p_fd.add_argument("--reveal-depth-mm", type=float, default=0.5)
    p_fd.add_argument("--packaging", type=Path, default=None, help="JSON PackagingSpec file")
    p_fd.add_argument("--auto-packaging", action="store_true", help="Auto-place PCB, battery, USB-C & grille")
    p_fd.add_argument("--target-height-mm", type=float, default=None)
    p_fd.add_argument("--target-length-mm", type=float, default=None)
    p_fd.add_argument("--target-width-mm", type=float, default=None)
    p_fd.add_argument("--target-max-dim-mm", type=float, default=None)
    p_fd.add_argument("--working-faces", type=int, default=None, help="Target working faces (0=auto-cap H3.5 >650k to 600k, -1=keep raw)")
    p_fd.add_argument("--no-draft-reconstruct", action="store_true")
    p_fd.add_argument("--no-lip-groove", action="store_true")
    p_fd.add_argument("--no-ribs", action="store_true")
    p_fd.add_argument("--no-bosses", action="store_true")
    p_fd.add_argument("--no-snaps", action="store_true")
    p_fd.add_argument("--overmold-grip", action="store_true", help="Synthesize 2K soft-touch TPE/TPU overmold grip pads & blind interlocks")
    p_fd.add_argument("--overmold-depth-mm", type=float, default=0.9, help="2K overmold elastomer pocket recess depth in mm")
    p_fd.add_argument("--overmold-material", choices=["TPE_65A", "TPU_85A", "TPV_70A"], default="TPE_65A", help="2K elastomer grade")
    p_fd.add_argument("--product-type", choices=ptype_choices, default="generic", help="Auto analyzes inferred parts separately. Generic retains the enclosure workflow.")
    p_fd.add_argument("--no-drawings", action="store_true")
    p_fd.add_argument("--no-step", action="store_true")
    p_fd.add_argument("--no-parametric", action="store_true")

    # generate (Tripo 3.5 headless v3 bridge)
    p_gen = sub.add_parser("generate", help="Invoke shared Tripo 3.5 (H3.5 / P2 / Texture v3.5) CLI and optionally chain optimization")
    p_gen.add_argument("--mode", choices=["balance", "text", "image", "multiview"], required=True)
    p_gen.add_argument("--recipe", choices=sorted(TRIPO_V35_RECIPES), default=None, help="Preset H3.5/P2 recipe")
    p_gen.add_argument("--prompt", default=None)
    p_gen.add_argument("--negative-prompt", default=None)
    p_gen.add_argument("--image", default=None)
    p_gen.add_argument("--front", default=None)
    p_gen.add_argument("--left", default=None)
    p_gen.add_argument("--back", default=None)
    p_gen.add_argument("--right", default=None)
    p_gen.add_argument("--model", default=None, help="Tripo v3 model ID (default: v3.5-20261108)")
    p_gen.add_argument("--face-limit", type=int, default=None)
    p_gen.add_argument("--geometry-quality", choices=["standard", "detailed"], default=None)
    p_gen.add_argument("--upscale", action=argparse.BooleanOptionalAction, default=None)
    p_gen.add_argument("--delight", action=argparse.BooleanOptionalAction, default=None)
    p_gen.add_argument("--texture", action=argparse.BooleanOptionalAction, default=None)
    p_gen.add_argument("--pbr", action=argparse.BooleanOptionalAction, default=None)
    p_gen.add_argument("--texture-quality", choices=["fast", "standard", "detailed", "extreme"], default=None)
    p_gen.add_argument("--texture-version", default=None)
    p_gen.add_argument("--texture-alignment", choices=["original_image", "geometry"], default=None)
    p_gen.add_argument("--enable-image-autofix", action=argparse.BooleanOptionalAction, default=None)
    p_gen.add_argument("--orientation", choices=["default", "align_image"], default=None)
    p_gen.add_argument("--export-orientation", default=None)
    p_gen.add_argument("--model-seed", type=int, default=None)
    p_gen.add_argument("--texture-seed", type=int, default=None)
    p_gen.add_argument("--image-seed", type=int, default=None)
    p_gen.add_argument("--generate-parts", action="store_true", default=False)
    p_gen.add_argument("--quad", action="store_true", default=False)
    p_gen.add_argument("--auto-size", action=argparse.BooleanOptionalAction, default=None)
    p_gen.add_argument("--task-json", type=Path, default=None)
    p_gen.add_argument("--force-new", action="store_true", default=False)
    p_gen.add_argument("--download-all", action="store_true", default=False)
    p_gen.add_argument("-o", "--out", type=Path, default=None, help="Output .glb path")
    p_gen.add_argument("--cli-path", type=Path, default=None, help="Override path to tripo_v35.py")
    p_gen.add_argument("--dry-run", action="store_true", default=False)
    _add_then_chain_args(p_gen)

    # cloud-post (Tripo v3 /mesh/* & /models/* cloud post-processing)
    p_cp = sub.add_parser("cloud-post", help="Invoke Tripo v3 cloud post-processing (segment, complete, decimate, texture, convert)")
    p_cp.add_argument("post_op", choices=["segment", "complete", "decimate", "texture", "convert"])
    p_cp.add_argument("--task-id", required=True, help="Original Tripo v3 model task_id")
    p_cp.add_argument("--part-names", default=None, help="Comma-separated part names for complete")
    p_cp.add_argument("--face-limit", type=int, default=None)
    p_cp.add_argument("--quad", action="store_true", default=False)
    p_cp.add_argument("--texture-quality", choices=["fast", "standard", "detailed", "extreme"], default=None)
    p_cp.add_argument("--texture-version", default=None)
    p_cp.add_argument("--delight", action=argparse.BooleanOptionalAction, default=None)
    p_cp.add_argument("--pbr", action=argparse.BooleanOptionalAction, default=None)
    p_cp.add_argument("--texture-alignment", choices=["original_image", "geometry"], default=None)
    p_cp.add_argument("--texture-seed", type=int, default=None)
    p_cp.add_argument("--prompt", default=None)
    p_cp.add_argument("--image", default=None)
    p_cp.add_argument("--format", dest="convert_format", choices=["GLTF", "USDZ", "FBX", "OBJ", "STL", "3MF"], default=None)
    p_cp.add_argument("--force-symmetry", action="store_true", default=False)
    p_cp.add_argument("--flatten-bottom", action="store_true", default=False)
    p_cp.add_argument("--pivot-to-center-bottom", action="store_true", default=False)
    p_cp.add_argument("--pack-uv", action="store_true", default=False)
    p_cp.add_argument("--export-vertex-colors", action="store_true", default=False)
    p_cp.add_argument("--texture-size", type=int, default=None)
    p_cp.add_argument("--texture-format", default=None)
    p_cp.add_argument("--export-orientation", default=None)
    p_cp.add_argument("-o", "--out", type=Path, default=None, help="Output file path")
    p_cp.add_argument("--out-dir", type=Path, default=None)
    p_cp.add_argument("--download-all", action="store_true", default=False)
    p_cp.add_argument("--cli-path", type=Path, default=None, help="Override path to tripo_v35.py")
    p_cp.add_argument("--dry-run", action="store_true", default=False)
    _add_then_chain_args(p_cp)

    # task (Tripo v3 task status / wait / download)
    p_task = sub.add_parser("task", help="Query status, wait for completion, or download outputs for a Tripo v3 task_id")
    p_task.add_argument("task_op", choices=["status", "wait", "download"])
    p_task.add_argument("task_id", help="Tripo v3 task_id")
    p_task.add_argument("-o", "--out", type=Path, default=None, help="Output file path (download only)")
    p_task.add_argument("--out-dir", type=Path, default=None, help="Output directory (download only)")
    p_task.add_argument("--download-all", action="store_true", default=False)
    p_task.add_argument("--timeout", type=float, default=900.0)
    p_task.add_argument("--cli-path", type=Path, default=None, help="Override path to tripo_v35.py")
    _add_then_chain_args(p_task)

    # preview (headless Blender 5.3 4-view Workbench clay + cavity contact sheet)
    p_prev = sub.add_parser("preview", help="Render 4-view Blender 5.3 Workbench Clay+Cavity contact sheet for heavy GLB/STL assets")
    p_prev.add_argument("input", type=Path, help="Input mesh (.glb/.gltf/.stl/.obj/.3mf)")
    p_prev.add_argument("-o", "--out", type=Path, required=True, help="Output directory for 4 views + contact sheet")
    p_prev.add_argument("--width", type=int, default=1280)
    p_prev.add_argument("--height", type=int, default=960)
    p_prev.add_argument("--blender-exe", type=str, default=None)

    # benchmark
    p_bench = sub.add_parser("benchmark", help="Run synthetic, real, assembly, factory DFM, high-complexity, organic, or real-stress benchmarks")
    p_bench.add_argument(
        "--suite",
        choices=["synthetic", "real", "assembly", "factory", "high-complexity", "organic", "real-stress", "all"],
        default="synthetic",
    )
    p_bench.add_argument("--in-dir", type=Path, default=None, help="Optional input GLB directory for --suite real-stress")
    p_bench.add_argument("--out", type=Path, default=Path("benchmark_out"))
    return parser


def main(argv: Optional[List[str]] = None) -> int:
    parser = _build_parser()
    args = parser.parse_args(argv)

    if args.command == "split":
        from .split_export import split_batch

        if args.max_parts < 1 or (args.target_parts is not None and not 1 <= args.target_parts <= args.max_parts):
            parser.error("Part counts must satisfy 1 <= --target-parts <= --max-parts")
        if args.target_max_dim_mm is not None and not 0 < args.target_max_dim_mm < float("inf"):
            parser.error("--target-max-dim-mm must be positive and finite")
        if args.working_faces < -1:
            parser.error("--working-faces must be -1, 0 or a positive integer")
        cfg = get_preset_config(
            input_units=args.input_units, target_max_dim_mm=args.target_max_dim_mm, working_faces=args.working_faces
        )
        report = split_batch(args.inputs, args.out, cfg, args.max_parts, args.target_parts)
        print(json.dumps(report, indent=2, ensure_ascii=False))
        return int(report["failed"] > 0)

    if args.command == "diagnose":
        _, combined, src_info = load_tripo_scene(args.input, task_json=args.tripo_task_json)
        rep = diagnose_mesh(
            combined,
            crease_angle_deg=args.crease_angle,
            include_probes=True,
            max_diag_faces=350000,
        )
        rep["tripo_35"] = src_info.to_dict()
        if src_info.is_native_multipart:
            rep["recommended_command"] = f"tripo-prod assemble \"{args.input}\" -o out/asm --strategy native_parts"
        elif src_info.source_profile == "tripo_p2_quad":
            rep["recommended_command"] = f"tripo-prod optimize \"{args.input}\" -o out/opt --preset tripo-p2-quad"
        elif src_info.raw_total_faces > 650000:
            rep["recommended_command"] = f"tripo-prod optimize \"{args.input}\" -o out/opt --preset tripo-h35"
        else:
            rep["recommended_command"] = f"tripo-prod optimize \"{args.input}\" -o out/opt --preset {rep.get('suggested_mode', 'auto')}"
        print(json.dumps(rep, indent=2, ensure_ascii=False))
        return 0

    if args.command == "optimize":
        overrides = {
            "mode": args.mode,
            "up_axis": args.up_axis,
            "input_units": args.input_units,
            "tripo_task_json": str(args.tripo_task_json) if args.tripo_task_json else None,
            "preserve_textures": args.preserve_textures,
            "texture_bake_res": args.texture_bake_res,
            "target_height_mm": args.target_height_mm,
            "target_length_mm": args.target_length_mm,
            "target_width_mm": args.target_width_mm,
            "target_max_dim_mm": args.target_max_dim_mm,
            "working_faces": args.working_faces,
            "symmetry": args.symmetry,
            "shell_wall_mm": args.shell_wall_mm,
            "open_bottom": args.open_bottom,
            "drain_hole_mm": args.drain_hole_mm,
            "snap_nominal_mm": args.snap_nominal_mm,
            "quad_remesh_faces": args.quad_remesh,
            "render_max_faces": args.render_max_faces,
        }
        if args.ignore_native_parts:
            overrides["use_native_parts"] = False
        if args.nurbs_continuity is not None:
            overrides["cad_nurbs_continuity"] = args.nurbs_continuity
        if args.micro_detail is not None:
            overrides["micro_detail_strength"] = args.micro_detail
        if args.adaptive_wall:
            overrides["adaptive_wall"] = True
        if args.infill_lattice is not None:
            overrides["infill_lattice"] = args.infill_lattice
        if args.gyroid_period_mm is not None:
            overrides["gyroid_period_mm"] = args.gyroid_period_mm
        if args.gyroid_wall_mm is not None:
            overrides["gyroid_wall_mm"] = args.gyroid_wall_mm
        if args.exports:
            overrides["exports"] = tuple(x.strip() for x in args.exports.split(",") if x.strip())
        if args.no_blender:
            overrides["use_blender"] = False
        if args.no_qa_render:
            overrides["qa_render"] = False

        cfg = get_preset_config(args.preset, **overrides)
        res = optimize_tripo_model(args.input, args.out, config=cfg, preset=args.preset)
        print(f"Done in {res.report['total_time_s']:.2f}s | Mode={res.report['resolved_mode']} | Profile={res.report['tripo_35']['source_profile']}")
        for k, v in res.files.items():
            print(f"  {k}: {v}")
        return 0

    if args.command == "print-opt":
        m_clean, prim_model = _prepare_clean_mesh(args)
        rep = optimize_for_3d_printing(
            m_clean,
            out_dir=args.out,
            stem=args.input.stem,
            printer_name=args.printer,
            material_name=args.material,
            shell_wall_mm=args.shell_wall_mm,
            open_bottom=args.open_bottom,
            drain_hole_mm=args.drain_hole_mm,
            layer_height_mm=args.layer_height_mm,
            infill_pct=args.infill_pct,
            wall_loops=args.wall_loops,
            generate_coupon=not args.no_coupon,
            run_slicer=not args.no_slice,
            prim_model=prim_model,
            adaptive_wall=args.adaptive_wall,
            infill_lattice=args.infill_lattice,
            gyroid_period_mm=args.gyroid_period_mm,
            gyroid_wall_mm=args.gyroid_wall_mm,
        )
        print(json.dumps(rep, indent=2, ensure_ascii=False))
        return 0

    if args.command == "assemble":
        if args.max_parts < 1:
            parser.error("--max-parts must be positive")
        if args.target_parts is not None and (
            args.product_type != "auto" or args.strategy != "auto" or not 1 <= args.target_parts <= args.max_parts
        ):
            parser.error("--target-parts requires auto strategy and product type, between 1 and --max-parts")
        m_clean, prim_model, native_canon = _prepare_clean_mesh_and_parts(
            args, allow_native_parts=args.product_type in ("auto", "generic")
        )
        if not native_canon and args.shell_wall_mm and args.shell_wall_mm > 0:
            cfg_s = get_preset_config(
                args.preset,
                shell_wall_mm=args.shell_wall_mm,
                open_bottom=args.open_bottom,
            )
            m_clean, _ = condition_for_manufacturing(m_clean, cfg_s, work_dir=args.out)
        res = design_and_verify_assembly(
            m_clean,
            out_dir=args.out,
            stem=args.input.stem,
            printer_name=args.printer,
            material_name=args.material,
            strategy=args.strategy,
            joint_type=args.joint_type,
            max_parts=args.max_parts,
            enforce_build_volume=not args.no_build_volume_split,
            prim_model=prim_model,
            run_slicer=not args.no_slice,
            export_step=not args.no_step,
            native_parts=native_canon,
            seam_mode=args.seam_mode,
            product_type=args.product_type,
            split_intent=args.split_intent,
            target_parts=args.target_parts,
        )
        print(json.dumps(res.bom, indent=2, ensure_ascii=False))
        return int((res.bom.get("auto_plan") or {}).get("target_met") is False)

    if args.command == "factory-dfm":
        m_clean, prim_model, native_canon = _prepare_clean_mesh_and_parts(
            args, allow_native_parts=args.product_type == "auto"
        )
        spec = load_packaging_spec(args.packaging) if args.packaging else None
        res = run_factory_dfm_pipeline(
            m_clean,
            out_dir=args.out,
            stem=args.input.stem,
            material_name=args.material,
            wall_mm=args.wall_mm,
            draft_deg=args.draft_deg,
            enforce_draft=not args.no_draft_reconstruct,
            parting_mode=args.parting_mode,
            reveal_style=args.reveal,
            reveal_width_mm=args.reveal_width_mm,
            reveal_depth_mm=args.reveal_depth_mm,
            add_lip_groove=not args.no_lip_groove,
            packaging_spec=spec,
            auto_packaging=bool(args.auto_packaging),
            enable_ribs=not args.no_ribs,
            enable_bosses=not args.no_bosses,
            enable_snaps=not args.no_snaps,
            generate_drawings=not args.no_drawings,
            export_step=not args.no_step,
            export_parametric=not args.no_parametric,
            prim_model=prim_model,
            pull_axis=args.pull_axis,
            projection_angle=args.projection,
            enable_overmold=args.overmold_grip,
            overmold_depth_mm=args.overmold_depth_mm,
            overmold_material=args.overmold_material,
            product_type=args.product_type if args.product_type != "generic" else None,
            native_parts=native_canon,
        )
        print(json.dumps(res.report, indent=2, ensure_ascii=False))
        return 0

    if args.command == "generate":
        gen_out = run_tripo_v35_generate(
            args.mode,
            recipe=args.recipe,
            prompt=args.prompt,
            negative_prompt=args.negative_prompt,
            image=args.image,
            front=args.front,
            left=args.left,
            back=args.back,
            right=args.right,
            model=args.model,
            face_limit=args.face_limit,
            geometry_quality=args.geometry_quality,
            upscale=args.upscale,
            delight=args.delight,
            texture=args.texture,
            pbr=args.pbr,
            texture_quality=args.texture_quality,
            texture_version=args.texture_version,
            texture_alignment=args.texture_alignment,
            enable_image_autofix=args.enable_image_autofix,
            orientation=args.orientation,
            export_orientation=args.export_orientation,
            model_seed=args.model_seed,
            texture_seed=args.texture_seed,
            image_seed=args.image_seed,
            generate_parts=True if args.generate_parts else None,
            quad=True if args.quad else None,
            auto_size=args.auto_size,
            task_json=args.task_json,
            force_new=args.force_new,
            out_glb=args.out,
            download_all=args.download_all,
            dry_run=args.dry_run,
            cli_path=args.cli_path,
        )
        if gen_out["returncode"] != 0:
            if gen_out.get("stderr"):
                print(gen_out["stderr"], file=sys.stderr)
            print(json.dumps(gen_out["result"], indent=2, ensure_ascii=False))
            return int(gen_out["returncode"])

        glb_str = gen_out.get("result", {}).get("glb_path")
        tj_eff = args.task_json or (args.out.with_suffix(".task.json") if args.out else None)
        rc_sub = _run_then_chain(args, glb_str, task_json_path=tj_eff)
        if rc_sub is not None:
            return rc_sub

        print(json.dumps(gen_out["result"], indent=2, ensure_ascii=False))
        return 0

    if args.command == "cloud-post":
        post_out = run_tripo_v35_post(
            args.post_op,
            task_id=args.task_id,
            part_names=args.part_names,
            face_limit=args.face_limit,
            quad=args.quad,
            texture_quality=args.texture_quality,
            texture_version=args.texture_version,
            delight=args.delight,
            pbr=args.pbr,
            texture_alignment=args.texture_alignment,
            texture_seed=args.texture_seed,
            prompt=args.prompt,
            image=args.image,
            convert_format=args.convert_format,
            force_symmetry=args.force_symmetry,
            flatten_bottom=args.flatten_bottom,
            pivot_to_center_bottom=args.pivot_to_center_bottom,
            pack_uv=args.pack_uv,
            export_vertex_colors=args.export_vertex_colors,
            texture_size=args.texture_size,
            texture_format=args.texture_format,
            export_orientation=args.export_orientation,
            out_file=args.out,
            out_dir=args.out_dir,
            download_all=args.download_all,
            dry_run=args.dry_run,
            cli_path=args.cli_path,
        )
        if post_out["returncode"] != 0:
            if post_out.get("stderr"):
                print(post_out["stderr"], file=sys.stderr)
            print(json.dumps(post_out["result"], indent=2, ensure_ascii=False))
            return int(post_out["returncode"])

        res_cp = post_out.get("result", {})
        glb_str = res_cp.get("glb_path")
        tj_cp = res_cp.get("task_json")
        rc_sub = _run_then_chain(args, glb_str, task_json_path=Path(tj_cp) if tj_cp else None)
        if rc_sub is not None:
            return rc_sub

        print(json.dumps(post_out["result"], indent=2, ensure_ascii=False))
        return 0

    if args.command == "task":
        task_out = run_tripo_v35_task_op(
            args.task_op,
            args.task_id,
            out_file=args.out,
            out_dir=args.out_dir,
            download_all=args.download_all,
            timeout_s=int(args.timeout),
            cli_path=args.cli_path,
        )
        if task_out["returncode"] != 0:
            if task_out.get("stderr"):
                print(task_out["stderr"], file=sys.stderr)
            print(json.dumps(task_out["result"], indent=2, ensure_ascii=False))
            return int(task_out["returncode"])

        res_t = task_out.get("result", {})
        glb_str = res_t.get("glb_path")
        tj_t = res_t.get("task_json")
        rc_sub = _run_then_chain(args, glb_str, task_json_path=Path(tj_t) if tj_t else None)
        if rc_sub is not None:
            return rc_sub

        print(json.dumps(task_out["result"], indent=2, ensure_ascii=False))
        return 0

    if args.command == "preview":
        cfg_p = get_preset_config("auto")
        exe = args.blender_exe or cfg_p.blender_exe
        res = run_blender_workbench_4views(
            exe,
            args.input,
            args.out,
            width=args.width,
            height=args.height,
        )
        print(json.dumps(res, indent=2, ensure_ascii=False))
        return 0

    if args.command == "benchmark":
        if args.suite in ("synthetic", "all"):
            from benchmarks.synthetic_suite import run_synthetic_suite

            run_synthetic_suite(args.out / "synthetic")
        if args.suite in ("real", "all"):
            from benchmarks.real_tripo_validation import run_real_validation

            run_real_validation(args.out / "real")
        if args.suite in ("assembly", "all"):
            from benchmarks.production_assembly_suite import run_production_assembly_suite

            run_production_assembly_suite(args.out / "assembly")
        if args.suite in ("factory", "all"):
            from benchmarks.factory_dfm_suite import run_factory_dfm_suite

            run_factory_dfm_suite(args.out / "factory_dfm")
        if args.suite in ("high-complexity", "all"):
            from benchmarks.high_complexity_suite import run_high_complexity_suite

            run_high_complexity_suite(args.out / "high_complexity")
        if args.suite in ("organic", "all"):
            from benchmarks.organic_surface_suite import run_organic_surface_suite

            run_organic_surface_suite(args.out / "organic")
        if args.suite == "real-stress":
            from benchmarks.real_world_stress_suite import run_stress_audit

            in_d = args.in_dir or (args.out / "real_stress_v09" / "tripo_inputs")
            out_d = args.out / "real_stress_v09" / "stress_runs_v09"
            run_stress_audit(in_d, out_d, args.out / "real_stress_v09" / "stress_audit_v09_after.json")
        return 0

    return 1


if __name__ == "__main__":
    sys.exit(main())
