"""Tripo 3.5 (H3.5 / Texture v3.5 / P2) source inspector, scene-graph loader & CLI bridge."""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess
import sys
from typing import Any, Dict, List, Optional, Tuple

import numpy as np
import trimesh

def resolve_default_tripo_v35_cli() -> Path:
    """Resolve the bundled or external headless Tripo v3 CLI path cleanly."""
    env_p = os.getenv("TRIPO_V35_CLI", "").strip()
    if env_p:
        return Path(env_p)
    bundled = Path(__file__).resolve().with_name("tripo_v35.py")
    if bundled.is_file():
        return bundled
    return Path.home() / ".gemini" / "config" / "skills" / "tripo-3d" / "scripts" / "tripo_v35.py"


DEFAULT_TRIPO_V35_CLI = resolve_default_tripo_v35_cli()
H35_MODEL = "v3.5-20261108"
P2_MODEL = "P2-20260801"
H31_MODEL = "v3.1-20260211"
TEXTURE_V35 = "v3.5-20260815"
KEY_REDACT_RE = re.compile(r"tsk_[A-Za-z0-9_\-]+")


def redact_secrets(text: str) -> str:
    """Redact any Tripo API key tokens before logging or returning output."""
    return KEY_REDACT_RE.sub("[REDACTED_KEY]", text or "")


def _sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as fh:
        for chunk in iter(lambda: fh.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()

TRIPO_V35_RECIPES: Dict[str, Dict[str, Any]] = {
    "portfolio": {
        "model": H35_MODEL,
        "geometry_quality": "standard",
        "face_limit": 400000,
        "texture": True,
        "pbr": True,
        "delight": True,
        "upscale": True,
        "generate_parts": False,
        "quad": False,
    },
    "engineering": {
        "model": H35_MODEL,
        "geometry_quality": "detailed",
        "face_limit": 800000,
        "texture": False,
        "pbr": False,
        "delight": False,
        "upscale": True,
        "generate_parts": False,
        "quad": False,
    },
    "sculpture": {
        "model": H35_MODEL,
        "geometry_quality": "detailed",
        "face_limit": 2500000,
        "texture": False,
        "pbr": False,
        "delight": False,
        "upscale": True,
        "generate_parts": False,
        "quad": False,
    },
    "parts": {
        "model": H35_MODEL,
        "geometry_quality": "detailed",
        "face_limit": 800000,
        "texture": False,
        "pbr": False,
        "delight": False,
        "upscale": True,
        "generate_parts": True,
        "quad": False,
    },
    "quad": {
        "model": P2_MODEL,
        "geometry_quality": None,
        "face_limit": 20000,
        "texture": True,
        "pbr": True,
        "delight": None,
        "upscale": False,
        "generate_parts": False,
        "quad": True,
    },
}


@dataclass
class NativeScenePart:
    """Single geometry node extracted cleanly from a GLB / glTF / 3MF / OBJ scene."""

    part_index: int
    name: str
    mesh: trimesh.Trimesh
    raw_faces: int
    has_uv: bool = False
    has_pbr_texture: bool = False
    texture_maps: List[str] = field(default_factory=list)
    material_name: str = ""


@dataclass
class TripoSourceInfo:
    """Normalized provenance & geometry metadata for Tripo 3.5 and generic input meshes."""

    input_path: str
    file_format: str
    task_json_path: Optional[str] = None
    task_id: Optional[str] = None
    model_version: Optional[str] = None
    texture_version: Optional[str] = None
    geometry_quality: Optional[str] = None
    face_limit: Optional[int] = None
    delight: Optional[bool] = None
    generate_parts_param: bool = False
    quad_param: bool = False
    auto_size_param: bool = False
    upscale_param: bool = False
    files_expire_at: Optional[str] = None
    cloud_asset_expired: Optional[bool] = None
    raw_total_faces: int = 0
    raw_total_verts: int = 0
    native_part_count: int = 1
    native_part_names: List[str] = field(default_factory=list)
    is_native_multipart: bool = False
    has_uv: bool = False
    has_pbr_textures: bool = False
    texture_maps: List[str] = field(default_factory=list)
    has_vertex_colors: bool = False
    detected_quad_topology: bool = False
    source_profile: str = "generic_mesh"
    warnings: List[str] = field(default_factory=list)

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


def sanitize_part_name(raw_name: str, fallback_idx: int, used_names: Optional[set] = None) -> str:
    """Normalize arbitrary GLB node names into safe ASCII identifiers for STEP/STL export."""
    cleaned = re.sub(r"[^A-Za-z0-9_]+", "_", (raw_name or "").strip()).strip("_")
    if not cleaned:
        cleaned = f"Part_{fallback_idx:02d}"
    if cleaned[0].isdigit():
        cleaned = f"P_{cleaned}"
    cleaned = cleaned[:48]
    if used_names is None:
        return cleaned
    cand = cleaned
    suffix = 2
    while cand in used_names:
        tail = f"_{suffix}"
        cand = f"{cleaned[: max(1, 48 - len(tail))]}{tail}"
        suffix += 1
    used_names.add(cand)
    return cand


def _parse_expire_timestamp(val: Any) -> Tuple[Optional[str], Optional[bool]]:
    if val is None or val == "":
        return None, None
    now = datetime.now(timezone.utc)
    if isinstance(val, (int, float)):
        dt = datetime.fromtimestamp(float(val), tz=timezone.utc)
        return dt.isoformat(), bool(dt <= now)
    s = str(val).strip()
    if not s:
        return None, None
    try:
        iso = s[:-1] + "+00:00" if s.endswith("Z") else s
        dt = datetime.fromisoformat(iso)
        if dt.tzinfo is None:
            dt = dt.replace(tzinfo=timezone.utc)
        return s, bool(dt <= now)
    except Exception:
        return s, None


def discover_task_json(input_path: Path, explicit_path: Optional[Path] = None) -> Optional[Path]:
    """Locate an explicit or sibling Tripo task ledger JSON matching ``input_path``."""
    in_p = Path(input_path)
    if explicit_path is not None:
        exp = Path(explicit_path)
        if not exp.is_file():
            raise FileNotFoundError(f"Tripo task JSON not found: {exp}")
        return exp

    direct_candidates = [
        in_p.with_suffix(".task.json"),
        in_p.parent / f"{in_p.stem}.task.json",
        in_p.parent / f"{in_p.stem}_task.json",
    ]
    for cand in direct_candidates:
        if cand.is_file():
            return cand

    shared = in_p.parent / "tripo-task.json"
    if shared.is_file():
        try:
            data = json.loads(shared.read_text(encoding="utf-8"))
        except Exception:
            data = None
        if isinstance(data, dict):
            expected_sha = str(data.get("glb_sha256") or "").strip().lower()
            if expected_sha and in_p.is_file() and in_p.stat().st_size <= 250 * 1024 * 1024:
                try:
                    if _sha256_file(in_p).lower() == expected_sha:
                        return shared
                except Exception:
                    pass
            glb_raw = str(data.get("glb_path") or "").strip()
            if glb_raw:
                if Path(glb_raw).name.lower() == in_p.name.lower():
                    return shared
            else:
                siblings = [
                    p
                    for p in in_p.parent.iterdir()
                    if p.is_file() and p.suffix.lower() in {".glb", ".gltf", ".3mf", ".obj", ".stl"}
                ]
                if len(siblings) == 1 and siblings[0].resolve() == in_p.resolve():
                    return shared
    return None


def _inspect_visual_attributes(mesh: trimesh.Trimesh) -> Tuple[bool, bool, List[str], bool, str]:
    """Inspect UVs, PBR textures, material name, and vertex colors on a trimesh."""
    has_uv = False
    has_pbr = False
    tex_maps: List[str] = []
    has_vcol = False
    mat_name = ""

    vis = getattr(mesh, "visual", None)
    if vis is None:
        return has_uv, has_pbr, tex_maps, has_vcol, mat_name

    kind = getattr(vis, "kind", None)
    if kind == "vertex":
        vcols = getattr(vis, "vertex_colors", None)
        if vcols is not None and len(vcols) > 0:
            has_vcol = True

    uv = getattr(vis, "uv", None)
    if uv is not None and len(uv) > 0:
        has_uv = True

    mat = getattr(vis, "material", None)
    if mat is not None:
        mat_name = str(getattr(mat, "name", "") or "")
        for attr, label in (
            ("baseColorTexture", "baseColor"),
            ("metallicRoughnessTexture", "metallicRoughness"),
            ("normalTexture", "normal"),
            ("emissiveTexture", "emissive"),
            ("occlusionTexture", "occlusion"),
            ("image", "diffuse"),
        ):
            val = getattr(mat, attr, None)
            if val is not None:
                has_pbr = True
                if label not in tex_maps:
                    tex_maps.append(label)

    return has_uv, has_pbr, tex_maps, has_vcol, mat_name


def _detect_quad_derived_topology(mesh: trimesh.Trimesh, file_format: str) -> bool:
    """Detect clean P2 triangulated-quad topology without false-positiving on subdivided CAD boxes."""
    if file_format not in {".glb", ".gltf", ".obj"}:
        return False
    n_faces = len(mesh.faces)
    if n_faces < 300 or n_faces > 45000:
        return False

    try:
        m_w = mesh.copy()
        m_w.merge_vertices(merge_tex=True, merge_norm=True)
        m_w.update_faces(m_w.nondegenerate_faces())
        m_w.update_faces(m_w.unique_faces())
        m_w.remove_unreferenced_vertices()
        adj = np.asarray(m_w.face_adjacency, dtype=np.int64)
        nf_w = len(m_w.faces)
        if nf_w < 300 or len(adj) < 100:
            return False
        fn = np.asarray(m_w.face_normals, dtype=np.float64)
        dots = np.clip(np.einsum("ij,ij->i", fn[adj[:, 0]], fn[adj[:, 1]]), -1.0, 1.0)
        angles_deg = np.degrees(np.arccos(dots))

        bent_ratio = float(np.mean(angles_deg >= 3.0))
        if bent_ratio < 0.30:
            return False

        cop = adj[angles_deg < 1.5]
        if len(cop) == 0:
            return False
        cop_deg = np.bincount(np.concatenate([cop[:, 0], cop[:, 1]]), minlength=nf_w)
        exact_1_ratio = float(np.mean(cop_deg == 1))
        return exact_1_ratio >= 0.65
    except Exception:
        return False


def _geometry_for_concat(part_mesh: trimesh.Trimesh) -> trimesh.Trimesh:
    """Return a geometry copy stripped of mismatched visuals if concatenating heterogeneous parts."""
    return trimesh.Trimesh(
        vertices=np.asarray(part_mesh.vertices, dtype=np.float64),
        faces=np.asarray(part_mesh.faces, dtype=np.int64),
        process=False,
    )


def _concat_parts_cleanly(meshes: List[trimesh.Trimesh]) -> trimesh.Trimesh:
    if len(meshes) == 1:
        return meshes[0].copy()
    stripped = [_geometry_for_concat(m) for m in meshes]
    return trimesh.util.concatenate(stripped)


def load_tripo_scene(
    input_path: str | Path,
    task_json: Optional[str | Path] = None,
) -> Tuple[List[NativeScenePart], trimesh.Trimesh, TripoSourceInfo]:
    """Load GLB/glTF/3MF/OBJ/STL preserving scene-graph node transforms, native parts, PBR visuals & task ledger."""
    path = Path(input_path)
    suffix = path.suffix.lower()
    explicit_tj = Path(task_json) if task_json else None
    tj_path = discover_task_json(path, explicit_path=explicit_tj)

    warnings: List[str] = []
    loaded = trimesh.load(str(path), process=False)

    raw_parts: List[Tuple[str, trimesh.Trimesh]] = []
    if isinstance(loaded, trimesh.Scene):
        for node_name in loaded.graph.nodes_geometry:
            mat, geom_name = loaded.graph[node_name]
            geom = loaded.geometry.get(geom_name)
            if not isinstance(geom, trimesh.Trimesh) or len(geom.faces) == 0 or len(geom.vertices) == 0:
                continue
            part_m = geom.copy()
            if mat is not None and not np.allclose(mat, np.eye(4), atol=1e-9):
                part_m.apply_transform(np.asarray(mat, dtype=np.float64))
            label = str(node_name or geom_name or f"Part_{len(raw_parts):02d}")
            raw_parts.append((label, part_m))
        if not raw_parts:
            for g_name, geom in loaded.geometry.items():
                if isinstance(geom, trimesh.Trimesh) and len(geom.faces) > 0:
                    raw_parts.append((str(g_name), geom.copy()))
        if not raw_parts:
            raise ValueError(f"No triangle meshes found in scene: {path}")
    elif isinstance(loaded, trimesh.Trimesh):
        if len(loaded.faces) == 0 or len(loaded.vertices) == 0:
            raise ValueError(f"Empty triangle mesh loaded from: {path}")
        raw_parts.append((path.stem, loaded.copy()))
    else:
        raise TypeError(f"Unsupported loaded geometry type {type(loaded)} from {path}")

    total_faces = sum(int(len(m.faces)) for _, m in raw_parts)
    total_verts = sum(int(len(m.vertices)) for _, m in raw_parts)
    min_sig_faces = max(12, int(0.003 * max(total_faces, 1)))

    all_meshes = [m for _, m in raw_parts]
    combined = _concat_parts_cleanly(all_meshes)

    used_names: set = set()
    sig_parts: List[NativeScenePart] = []
    all_scene_parts: List[NativeScenePart] = []
    all_tex_maps: List[str] = []
    any_uv = False
    any_pbr = False
    any_vcol = False

    for idx, (raw_name, part_m) in enumerate(raw_parts):
        has_uv, has_pbr, tex_maps, has_vcol, mat_name = _inspect_visual_attributes(part_m)
        any_uv = any_uv or has_uv
        any_pbr = any_pbr or has_pbr
        any_vcol = any_vcol or has_vcol
        for tm in tex_maps:
            if tm not in all_tex_maps:
                all_tex_maps.append(tm)
        sname = sanitize_part_name(raw_name, len(all_scene_parts), used_names=used_names)
        np_obj = NativeScenePart(
            part_index=len(all_scene_parts),
            name=sname,
            mesh=part_m,
            raw_faces=int(len(part_m.faces)),
            has_uv=has_uv,
            has_pbr_texture=has_pbr,
            texture_maps=tex_maps,
            material_name=mat_name,
        )
        all_scene_parts.append(np_obj)
        if np_obj.raw_faces >= min_sig_faces:
            sig_parts.append(np_obj)
        elif np_obj.raw_faces >= 4:
            # A named primitive can have very few triangles next to a dense
            # sculpt. Weld a disposable copy so UV seams don't hide solids.
            probe = _geometry_for_concat(part_m)
            probe.merge_vertices()
            if probe.is_volume:
                sig_parts.append(np_obj)

    if not sig_parts:
        largest_idx = max(range(len(all_scene_parts)), key=lambda i: all_scene_parts[i].raw_faces)
        sig_parts = [all_scene_parts[largest_idx]]

    for i, sp in enumerate(sig_parts):
        sp.part_index = i

    is_native_multipart = len(sig_parts) >= 2

    # Parse Tripo task ledger JSON metadata when present
    task_id: Optional[str] = None
    model_version: Optional[str] = None
    texture_version: Optional[str] = None
    geometry_quality: Optional[str] = None
    face_limit: Optional[int] = None
    delight: Optional[bool] = None
    generate_parts_param = False
    quad_param = False
    auto_size_param = False
    upscale_param = False
    endpoint_str = ""
    expire_str: Optional[str] = None
    cloud_expired: Optional[bool] = None

    if tj_path is not None:
        try:
            tdata = json.loads(tj_path.read_text(encoding="utf-8"))
        except Exception as exc:
            tdata = None
            warnings.append(f"Failed to parse Tripo task JSON {tj_path}: {exc}")
        if isinstance(tdata, dict):
            task_id = str(tdata["task_id"]) if tdata.get("task_id") else None
            endpoint_str = str(tdata.get("endpoint") or "")
            params = tdata.get("parameters") if isinstance(tdata.get("parameters"), dict) else {}
            mv = params.get("model") or tdata.get("model_version") or tdata.get("model")
            model_version = str(mv) if mv else None
            tv = params.get("texture_version") or tdata.get("texture_version")
            texture_version = str(tv) if tv else None
            gq = params.get("geometry_quality") or tdata.get("geometry_quality")
            geometry_quality = str(gq) if gq else None
            fl = params.get("face_limit") if params.get("face_limit") is not None else tdata.get("face_limit")
            if fl is not None:
                try:
                    face_limit = int(fl)
                except Exception:
                    pass
            if "delight" in params:
                delight = bool(params["delight"])
            elif "delight" in tdata:
                delight = bool(tdata["delight"])
            generate_parts_param = bool(params.get("generate_parts") or tdata.get("generate_parts"))
            quad_param = bool(params.get("quad") or tdata.get("quad"))
            auto_size_param = bool(params.get("auto_size") or tdata.get("auto_size"))
            upscale_param = bool(params.get("upscale") or tdata.get("upscale"))

            expire_str, cloud_expired = _parse_expire_timestamp(tdata.get("files_expire_at"))
            if cloud_expired is True or tdata.get("files_expired") is True:
                cloud_expired = True
                warnings.append(
                    f"Tripo cloud URLs for task {task_id or 'unknown'} have expired (7-day retention); local files only."
                )

    detected_quad = _detect_quad_derived_topology(combined, suffix)

    # Profile classification in exact priority order
    mv_low = (model_version or "").lower()
    if (model_version and model_version.upper().startswith("P2")) or quad_param or detected_quad:
        source_profile = "tripo_p2_quad"
    elif generate_parts_param or endpoint_str == "/mesh/segment" or is_native_multipart:
        source_profile = "tripo_h35_parts"
    elif total_faces > 1_000_000 or geometry_quality == "detailed":
        source_profile = "tripo_h35_detailed"
    elif mv_low.startswith("v3.5") or total_faces >= 180_000:
        source_profile = "tripo_h35_standard"
    else:
        source_profile = "generic_mesh"

    info = TripoSourceInfo(
        input_path=str(path),
        file_format=suffix,
        task_json_path=str(tj_path) if tj_path else None,
        task_id=task_id,
        model_version=model_version,
        texture_version=texture_version,
        geometry_quality=geometry_quality,
        face_limit=face_limit,
        delight=delight,
        generate_parts_param=generate_parts_param,
        quad_param=quad_param,
        auto_size_param=auto_size_param,
        upscale_param=upscale_param,
        files_expire_at=expire_str,
        cloud_asset_expired=cloud_expired,
        raw_total_faces=total_faces,
        raw_total_verts=total_verts,
        native_part_count=len(sig_parts),
        native_part_names=[p.name for p in sig_parts],
        is_native_multipart=is_native_multipart,
        has_uv=any_uv,
        has_pbr_textures=any_pbr,
        texture_maps=all_tex_maps,
        has_vertex_colors=any_vcol,
        detected_quad_topology=detected_quad,
        source_profile=source_profile,
        warnings=warnings,
    )
    return sig_parts, combined, info


def resolve_tripo_v35_cli_path() -> Path:
    """Locate the shared cross-AI Tripo v3 / H3.5 CLI script."""
    env_cli = (os.getenv("TRIPO_V35_CLI") or "").strip()
    if env_cli and Path(env_cli).is_file():
        return Path(env_cli)
    if DEFAULT_TRIPO_V35_CLI.is_file():
        return DEFAULT_TRIPO_V35_CLI
    raise FileNotFoundError(
        f"Tripo 3.5 CLI script not found at {DEFAULT_TRIPO_V35_CLI} (set TRIPO_V35_CLI to override)."
    )


def _run_v35_subprocess(cmd: List[str], timeout_s: int = 960) -> Dict[str, Any]:
    proc = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout_s)
    safe_out = redact_secrets(proc.stdout)
    safe_err = redact_secrets(proc.stderr)
    parsed: Dict[str, Any] = {}
    if safe_out.strip():
        try:
            parsed = json.loads(safe_out)
        except json.JSONDecodeError:
            parsed = {"raw_stdout": safe_out.strip()}
    return {
        "returncode": int(proc.returncode),
        "result": parsed,
        "stderr": safe_err.strip(),
    }


def run_tripo_v35_generate(
    mode: str,
    *,
    recipe: Optional[str] = None,
    prompt: Optional[str] = None,
    negative_prompt: Optional[str] = None,
    image: Optional[str] = None,
    front: Optional[str] = None,
    left: Optional[str] = None,
    back: Optional[str] = None,
    right: Optional[str] = None,
    model: Optional[str] = None,
    face_limit: Optional[int] = None,
    geometry_quality: Optional[str] = None,
    upscale: Optional[bool] = None,
    delight: Optional[bool] = None,
    texture: Optional[bool] = None,
    pbr: Optional[bool] = None,
    texture_quality: Optional[str] = None,
    texture_version: Optional[str] = None,
    texture_alignment: Optional[str] = None,
    enable_image_autofix: Optional[bool] = None,
    orientation: Optional[str] = None,
    export_orientation: Optional[str] = None,
    model_seed: Optional[int] = None,
    texture_seed: Optional[int] = None,
    image_seed: Optional[int] = None,
    generate_parts: Optional[bool] = None,
    quad: Optional[bool] = None,
    auto_size: Optional[bool] = None,
    task_json: Optional[Path] = None,
    force_new: bool = False,
    out_glb: Optional[Path] = None,
    download_all: bool = False,
    dry_run: bool = False,
    wait: bool = True,
    cli_path: Optional[Path] = None,
    timeout_s: int = 960,
) -> Dict[str, Any]:
    """Invoke ``tripo_v35.py`` in a subprocess without printing or persisting API credentials."""
    script = Path(cli_path) if cli_path else resolve_tripo_v35_cli_path()
    cmd: List[str] = [sys.executable, str(script)]

    m_norm = mode.strip().lower()
    if m_norm == "balance":
        cmd.append("balance")
    else:
        r_cfg: Dict[str, Any] = {}
        if recipe:
            if recipe not in TRIPO_V35_RECIPES:
                raise ValueError(f"Unknown Tripo recipe '{recipe}'. Valid: {sorted(TRIPO_V35_RECIPES)}")
            r_cfg = dict(TRIPO_V35_RECIPES[recipe])

        eff_model = model if model is not None else r_cfg.get("model", H35_MODEL)
        eff_face_limit = face_limit if face_limit is not None else r_cfg.get("face_limit")
        eff_geo_q = geometry_quality if geometry_quality is not None else r_cfg.get("geometry_quality")
        eff_upscale = upscale if upscale is not None else r_cfg.get("upscale")
        eff_delight = delight if delight is not None else r_cfg.get("delight")
        eff_texture = texture if texture is not None else r_cfg.get("texture")
        eff_pbr = pbr if pbr is not None else r_cfg.get("pbr")
        eff_parts = generate_parts if generate_parts is not None else bool(r_cfg.get("generate_parts", False))
        eff_quad = quad if quad is not None else bool(r_cfg.get("quad", False))

        if m_norm == "text":
            cmd.append("text")
            if not (prompt or "").strip():
                raise ValueError("--prompt is required when --mode text")
            cmd.extend(["--prompt", prompt.strip()])
            if negative_prompt:
                cmd.extend(["--negative-prompt", str(negative_prompt)])
            if image_seed is not None:
                cmd.extend(["--image-seed", str(int(image_seed))])
        elif m_norm == "image":
            cmd.append("image")
            if not (image or "").strip():
                raise ValueError("--image is required when --mode image")
            cmd.extend(["--image", image.strip()])
        elif m_norm == "multiview":
            cmd.append("multiview")
            if not (front or "").strip():
                raise ValueError("--front is required when --mode multiview")
            cmd.extend(["--front", front.strip()])
            if left:
                cmd.extend(["--left", left.strip()])
            if back:
                cmd.extend(["--back", back.strip()])
            if right:
                cmd.extend(["--right", right.strip()])
        else:
            raise ValueError(f"Unsupported Tripo generation mode '{mode}'")

        cmd.extend(["--model", str(eff_model)])
        if eff_face_limit is not None:
            cmd.extend(["--face-limit", str(int(eff_face_limit))])
        if eff_geo_q:
            cmd.extend(["--geometry-quality", str(eff_geo_q)])

        # Guard: text endpoint does not accept --upscale, and non-H3.5 models reject --upscale
        if m_norm != "text" and str(eff_model).lower().startswith("v3.5"):
            if eff_upscale is True:
                cmd.append("--upscale")
            elif eff_upscale is False:
                cmd.append("--no-upscale")

        if eff_parts:
            cmd.append("--generate-parts")
        else:
            if eff_texture is True:
                cmd.append("--texture")
            elif eff_texture is False:
                cmd.append("--no-texture")
            if eff_pbr is True:
                cmd.append("--pbr")
            elif eff_pbr is False:
                cmd.append("--no-pbr")
            if eff_delight is True and eff_texture is not False:
                cmd.append("--delight")
            elif eff_delight is False and eff_texture is not False:
                cmd.append("--no-delight")
            if texture_quality:
                cmd.extend(["--texture-quality", str(texture_quality)])
            if texture_version:
                cmd.extend(["--texture-version", str(texture_version)])

        if m_norm in ("image", "multiview"):
            if texture_alignment:
                cmd.extend(["--texture-alignment", str(texture_alignment)])
            if enable_image_autofix is True:
                cmd.append("--enable-image-autofix")
            elif enable_image_autofix is False:
                cmd.append("--no-enable-image-autofix")
            if orientation:
                cmd.extend(["--orientation", str(orientation)])

        if export_orientation:
            cmd.extend(["--export-orientation", str(export_orientation)])
        if model_seed is not None:
            cmd.extend(["--model-seed", str(int(model_seed))])
        if texture_seed is not None:
            cmd.extend(["--texture-seed", str(int(texture_seed))])
        if eff_quad:
            cmd.append("--quad")
        if auto_size is True:
            cmd.append("--auto-size")
        elif auto_size is False:
            cmd.append("--no-auto-size")

        eff_task_json = task_json
        if eff_task_json is None and out_glb is not None and not dry_run:
            eff_task_json = Path(out_glb).with_suffix(".task.json")
        if eff_task_json is not None:
            cmd.extend(["--task-json", str(eff_task_json)])
        if force_new:
            cmd.append("--force-new")
        if out_glb is not None:
            cmd.extend(["--out", str(out_glb)])
        elif wait and not dry_run:
            cmd.append("--wait")
        if download_all:
            cmd.append("--download-all")
        if dry_run:
            cmd.append("--dry-run")

    return _run_v35_subprocess(cmd, timeout_s=timeout_s)


def run_tripo_v35_post(
    post_op: str,
    *,
    task_id: str,
    part_names: Optional[str] = None,
    face_limit: Optional[int] = None,
    quad: bool = False,
    texture_quality: Optional[str] = None,
    texture_version: Optional[str] = None,
    delight: Optional[bool] = None,
    pbr: Optional[bool] = None,
    texture_alignment: Optional[str] = None,
    texture_seed: Optional[int] = None,
    prompt: Optional[str] = None,
    image: Optional[str] = None,
    convert_format: Optional[str] = None,
    force_symmetry: bool = False,
    flatten_bottom: bool = False,
    pivot_to_center_bottom: bool = False,
    pack_uv: bool = False,
    export_vertex_colors: bool = False,
    texture_size: Optional[int] = None,
    texture_format: Optional[str] = None,
    export_orientation: Optional[str] = None,
    out_file: Optional[Path] = None,
    out_dir: Optional[Path] = None,
    download_all: bool = False,
    wait: bool = True,
    dry_run: bool = False,
    cli_path: Optional[Path] = None,
    timeout_s: int = 960,
) -> Dict[str, Any]:
    """Invoke ``tripo_v35.py post <segment|complete|decimate|texture|convert>`` cleanly."""
    op = post_op.strip().lower()
    if op not in {"segment", "complete", "decimate", "texture", "convert"}:
        raise ValueError(f"Unsupported Tripo post operation: {post_op!r}")
    script = Path(cli_path) if cli_path else resolve_tripo_v35_cli_path()
    cmd: List[str] = [sys.executable, str(script), "post", op, "--task-id", str(task_id)]

    if op == "complete" and part_names:
        cmd.extend(["--part-names", str(part_names)])
    if op in ("decimate", "convert"):
        if face_limit is not None:
            cmd.extend(["--face-limit", str(int(face_limit))])
        if quad:
            cmd.append("--quad")
    if op == "texture":
        if texture_quality:
            cmd.extend(["--texture-quality", str(texture_quality)])
        if texture_version:
            cmd.extend(["--texture-version", str(texture_version)])
        if delight is True:
            cmd.append("--delight")
        elif delight is False:
            cmd.append("--no-delight")
        if pbr is True:
            cmd.append("--pbr")
        elif pbr is False:
            cmd.append("--no-pbr")
        if texture_alignment:
            cmd.extend(["--texture-alignment", str(texture_alignment)])
        if texture_seed is not None:
            cmd.extend(["--texture-seed", str(int(texture_seed))])
        if prompt:
            cmd.extend(["--prompt", str(prompt)])
        if image:
            cmd.extend(["--image", str(image)])
    if op == "convert":
        if not convert_format:
            raise ValueError("--format is required for 'convert'")
        cmd.extend(["--format", str(convert_format).upper()])
        if force_symmetry:
            cmd.append("--force-symmetry")
        if flatten_bottom:
            cmd.append("--flatten-bottom")
        if pivot_to_center_bottom:
            cmd.append("--pivot-to-center-bottom")
        if pack_uv:
            cmd.append("--pack-uv")
        if export_vertex_colors:
            cmd.append("--export-vertex-colors")
        if texture_size is not None:
            cmd.extend(["--texture-size", str(int(texture_size))])
        if texture_format:
            cmd.extend(["--texture-format", str(texture_format)])
        if export_orientation:
            cmd.extend(["--export-orientation", str(export_orientation)])

    if out_file is not None:
        cmd.extend(["--out", str(out_file)])
    if out_dir is not None:
        cmd.extend(["--out-dir", str(out_dir)])
    if download_all:
        cmd.append("--download-all")
    if (wait or out_file is not None or out_dir is not None) and not dry_run:
        cmd.append("--wait")
    if dry_run:
        cmd.append("--dry-run")

    out = _run_v35_subprocess(cmd, timeout_s=timeout_s)
    if not dry_run and out.get("returncode") == 0:
        res = out.get("result")
        if isinstance(res, dict):
            dl_str = res.get("glb_path")
            if isinstance(dl_str, str) and dl_str.strip():
                dl_p = Path(dl_str)
                tj_side = dl_p.with_suffix(".task.json")
                if dl_p.is_file() and not tj_side.exists():
                    params_meta = {
                        k: v
                        for k, v in {
                            "delight": delight,
                            "pbr": pbr,
                            "quad": quad,
                            "face_limit": face_limit,
                            "format": convert_format,
                            "texture_version": texture_version,
                            "generate_parts": True if op == "segment" else None,
                        }.items()
                        if v is not None and v is not False
                    }
                    sidecar = {
                        "task_id": res.get("task_id") or task_id,
                        "original_model_task_id": task_id,
                        "endpoint": f"/mesh/{op}" if op in ("segment", "complete", "decimate") else f"/models/{op}",
                        "parameters": params_meta,
                        "glb_path": str(dl_p.resolve()),
                        "glb_sha256": res.get("glb_sha256"),
                    }
                    tj_side.write_text(json.dumps(sidecar, indent=2, ensure_ascii=False), encoding="utf-8")
                    res["task_json"] = str(tj_side)
    return out


def run_tripo_v35_task_op(
    op: str,
    task_id: str,
    *,
    out_file: Optional[Path] = None,
    out_dir: Optional[Path] = None,
    download_all: bool = False,
    timeout_s: int = 900,
    cli_path: Optional[Path] = None,
) -> Dict[str, Any]:
    """Invoke ``tripo_v35.py <status|wait|download> <task_id>`` cleanly."""
    op_n = op.strip().lower()
    if op_n not in {"status", "wait", "download"}:
        raise ValueError(f"Unsupported Tripo task op: {op!r}")
    script = Path(cli_path) if cli_path else resolve_tripo_v35_cli_path()
    cmd: List[str] = [sys.executable, str(script), op_n, str(task_id)]
    if op_n == "download":
        if out_file is not None:
            cmd.extend(["--out", str(out_file)])
        if out_dir is not None:
            cmd.extend(["--out-dir", str(out_dir)])
        if download_all:
            cmd.append("--download-all")
    elif op_n == "wait":
        cmd.extend(["--timeout", str(float(timeout_s))])
    return _run_v35_subprocess(cmd, timeout_s=int(timeout_s) + 60)
