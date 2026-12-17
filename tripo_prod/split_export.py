"""Export split solids in their original relative positions, without joints."""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import trimesh

from .assembly import PART_PALETTE_RGBA, _export_production_stl
from .config import OptimizationConfig
from .preprocess import load_and_preprocess, load_and_preprocess_parts
from .product_split import ProductionSplitResult, segment_production_parts
from .tripo_v35_adapter import load_tripo_scene


def export_split(result: ProductionSplitResult, out_dir: Path) -> dict:
    """Write millimetre STLs, a metre-scale Y-up glTF scene and a portable manifest."""
    if result.fallback or not result.parts:
        raise ValueError(" ".join(result.notes) or "No valid split solids")
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    if (out_dir / "split.json").exists() or (out_dir / "assembled.glb").exists() or any(out_dir.glob("component_*.stl")):
        raise FileExistsError(f"Split outputs already exist in {out_dir}")

    scene = trimesh.Scene()
    to_glb = trimesh.transformations.rotation_matrix(-np.pi / 2, [1, 0, 0])
    to_glb[:3, :3] *= 0.001
    parts = []
    for index, part in enumerate(result.parts):
        filename = f"component_{index + 1:02d}.stl"
        _export_production_stl(part.mesh, out_dir / filename)
        display = part.mesh.copy().apply_transform(to_glb)
        color = PART_PALETTE_RGBA[index % len(PART_PALETTE_RGBA)]
        display.visual.face_colors = np.rint(np.asarray(color) * 255).astype(np.uint8)
        scene.add_geometry(display, node_name=part.name, geom_name=part.name)
        parts.append({"name": part.name, "stl": filename, "volume_mm3": float(part.mesh.volume)})
    scene.export(out_dir / "assembled.glb")
    report = {
        "product_type": result.product_type,
        "fallback": result.fallback,
        "parts_count": len(parts),
        "parts": parts,
        "assembled_glb": "assembled.glb",
        "auto_plan": result.auto_plan,
        "volume_delta_mm3": result.volume_delta_mm3,
        "notes": result.notes,
    }
    (out_dir / "split.json").write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    return report


def _split_file(path: Path, config: OptimizationConfig, max_parts: int, target_parts: int | None) -> ProductionSplitResult:
    if not path.is_file():
        raise FileNotFoundError(f"Input file not found: {path}")
    scene = load_tripo_scene(path)
    native = None
    if scene[2].is_native_multipart:
        native, mesh, meta = load_and_preprocess_parts(path, config, preloaded_scene=scene, preserve_solids=True)
        # Auto consumes the node meshes, not the auxiliary union.
        meta["working_faces"] = sum(len(part.faces) for _, part in native)
    else:
        mesh, meta = load_and_preprocess(path, config, preloaded_scene=scene, preserve_solids=True)
    result = segment_production_parts(mesh, "auto", max_parts=max_parts, native_parts=native, target_parts=target_parts)
    if result.auto_plan is not None:
        result.auto_plan["preprocess"] = {
            key: meta[key] for key in ("raw_faces", "working_faces", "scale_factor", "scale_reason",
                                       "debris_components_removed", "used_voxel_fallback")
        }
    return result


def split_batch(
    inputs: list[Path], out_dir: Path, config: OptimizationConfig, max_parts: int, target_parts: int | None
) -> dict:
    """Process files independently and avoid reusing an earlier model's directory."""
    out_dir.mkdir(parents=True, exist_ok=True)
    files = []
    for path in inputs:
        folder = out_dir / path.stem
        suffix = 1
        while folder.exists():
            suffix += 1
            folder = out_dir / f"{path.stem}_{suffix}"
        record = {"input": str(path), "out_dir": str(folder), "ok": False}
        try:
            info = export_split(_split_file(path, config, max_parts, target_parts), folder)
            record.update(parts_count=info["parts_count"], source=info["auto_plan"]["source"])
            if info["auto_plan"].get("target_met", True):
                record["ok"] = True
            else:
                record["error"] = f"Requested {target_parts} parts, preserved {info['parts_count']}"
        except Exception as exc:
            record["error"] = f"{type(exc).__name__}: {exc}"
        files.append(record)

    succeeded = sum(f["ok"] for f in files)
    report = {"succeeded": succeeded, "failed": len(files) - succeeded, "files": files}
    (out_dir / "batch_report.json").write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    return report
