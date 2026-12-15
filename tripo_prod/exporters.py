"""Stage 6B: Multi-track exporters for STL, 3MF, GLB, OBJ, BLEND, and hybrid STEP."""

from __future__ import annotations

from pathlib import Path
from typing import Any, Dict, List, Optional

import numpy as np
import trimesh

from .blender_backend import run_blender_render_export
from .cad_exporter import export_hybrid_step
from .config import OptimizationConfig
from .primitives import PrimitiveModel
from .tripo_v35_adapter import TripoSourceInfo


def export_all_tracks(
    mesh_render: trimesh.Trimesh,
    mesh_mfg: trimesh.Trimesh,
    prim_model: PrimitiveModel,
    out_dir: Path,
    stem: str,
    config: OptimizationConfig,
    part_ids: Optional[np.ndarray] = None,
    part_names: Optional[List[str]] = None,
    source_glb_path: Optional[Path] = None,
    source_to_render_matrix_m: Optional[Any] = None,
    source_info: Optional[TripoSourceInfo] = None,
    canonical_parts: Optional[List[tuple[str, trimesh.Trimesh]]] = None,
) -> Dict[str, Any]:
    """Export requested production deliverables to out_dir and record file paths + audit results."""
    out_dir.mkdir(parents=True, exist_ok=True)
    requested = {e.lower().strip() for e in config.exports}
    results: Dict[str, Any] = {"files": {}}

    # 1. Manufacturing STL (mm, watertight, Z-up seated on z=0)
    if "stl" in requested:
        stl_path = out_dir / f"{stem}_mfg.stl"
        mesh_mfg.export(str(stl_path))
        results["files"]["stl"] = str(stl_path)

    # 2. Manufacturing 3MF (mm, named multi-object scene when native parts exist & unshelled)
    if "3mf" in requested:
        tmf_path = out_dir / f"{stem}_mfg.3mf"
        exported_scene_3mf = False
        if (
            canonical_parts
            and len(canonical_parts) >= 2
            and not (config.shell_wall_mm and config.shell_wall_mm > 0)
        ):
            try:
                sc_3mf = trimesh.Scene()
                for pname, pm in canonical_parts:
                    if len(pm.faces) > 0:
                        sc_3mf.add_geometry(pm, node_name=pname, geom_name=pname)
                sc_3mf.export(str(tmf_path), file_type="3mf")
                exported_scene_3mf = tmf_path.exists()
            except Exception:
                exported_scene_3mf = False
        if not exported_scene_3mf:
            mesh_mfg.export(str(tmf_path), file_type="3mf")
        results["files"]["3mf"] = str(tmf_path)

    # 3. OBJ export
    if "obj" in requested:
        obj_path = out_dir / f"{stem}_render.obj"
        mesh_render.export(str(obj_path))
        results["files"]["obj"] = str(obj_path)

    # 4. Render-grade GLB & BLEND (via Blender for WeightedNormal + Smart UV + optional PBR Bake / Quadriflow)
    want_glb = "glb" in requested
    want_blend = "blend" in requested
    if want_glb or want_blend:
        glb_path = out_dir / f"{stem}_render.glb" if want_glb else None
        blend_path = out_dir / f"{stem}_render.blend" if want_blend else None

        should_bake = False
        if source_glb_path is not None and source_glb_path.suffix.lower() in {".glb", ".gltf"}:
            if config.preserve_textures == "bake":
                should_bake = True
            elif config.preserve_textures == "auto" and source_info is not None:
                should_bake = bool((source_info.has_pbr_textures or source_info.has_vertex_colors) and not source_info.is_native_multipart)

        if config.use_blender and Path(config.blender_exe).exists():
            tmp_stl = out_dir / "_tmp_render_in.stl"
            tmp_part_npz = out_dir / "_tmp_parts.npz"
            mesh_render.export(str(tmp_stl))
            part_arg = None
            if (
                part_ids is not None
                and len(part_ids) == len(mesh_render.faces)
                and len(part_ids) > 0
                and int(np.max(part_ids)) >= 1
            ):
                np.savez(
                    tmp_part_npz,
                    centroids_m=(mesh_render.triangles_center * 0.001).astype(np.float32),
                    part_ids=part_ids.astype(np.int32),
                    n_parts=np.array(int(np.max(part_ids)) + 1, dtype=np.int32),
                )
                part_arg = tmp_part_npz
            try:
                bstats = run_blender_render_export(
                    blender_exe=config.blender_exe,
                    in_stl_mm=tmp_stl,
                    out_blend=blend_path,
                    out_glb=glb_path,
                    crease_angle_deg=config.crease_angle_deg,
                    quad_remesh_faces=config.quad_remesh_faces,
                    render_max_faces=config.render_max_faces,
                    source_profile=source_info.source_profile if source_info is not None else None,
                    part_npz=part_arg,
                    part_names=part_names,
                    source_glb_path=source_glb_path if should_bake else None,
                    source_to_render_matrix_m=source_to_render_matrix_m if should_bake else None,
                    preserve_textures=should_bake,
                    texture_bake_res=config.texture_bake_res,
                )
                results["render_export_meta"] = bstats
            finally:
                for tmp in (tmp_stl, tmp_part_npz):
                    try:
                        tmp.unlink()
                    except OSError:
                        pass
        elif want_glb:
            # Fallback direct glTF export in meters (glTF spec is meters)
            m_meters = mesh_render.copy()
            m_meters.apply_scale(0.001)
            m_meters.export(str(glb_path))
            results["render_export_meta"] = {"backend": "trimesh_glb"}

        if glb_path and glb_path.exists():
            results["files"]["glb"] = str(glb_path)
        if blend_path and blend_path.exists():
            results["files"]["blend"] = str(blend_path)

    # 5. Reverse-Engineered Hybrid CAD STEP (via OpenCascade OCP)
    if "step" in requested:
        step_path = out_dir / f"{stem}_cad.step"
        step_meta = export_hybrid_step(mesh_render, prim_model, step_path, config)
        results["step_audit"] = step_meta
        if step_path.exists():
            results["files"]["step"] = str(step_path)

    return results
