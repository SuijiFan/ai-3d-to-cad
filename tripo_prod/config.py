"""Configuration dataclasses and domain presets for tripo-prod-optimizer."""

from __future__ import annotations

from dataclasses import asdict, dataclass, field, replace
import os
from pathlib import Path
import shutil
from typing import Any, Dict, List, Literal, Optional, Tuple

ModeType = Literal["auto", "hard-surface", "hybrid", "organic"]
UpAxisType = Literal["auto", "y", "z"]
SymmetryType = Literal["auto", "force", "off"]


def resolve_default_blender_exe() -> str:
    """Resolve Blender executable via env vars, PATH, or standard OS install directories."""
    for env_key in ("TRIPO_BLENDER_EXE", "BLENDER_EXE"):
        val = (os.getenv(env_key) or "").strip()
        if val:
            return val
    which_hit = shutil.which("blender")
    if which_hit:
        return which_hit

    cands: List[Path] = []
    blender_versions = ("5.3", "5.2", "5.1", "5.0", "4.5", "4.4", "4.3", "4.2")
    for drv in ("C", "D", "E"):
        root = Path(f"{drv}:/")
        for ver in blender_versions:
            cands.append(root / "Program Files" / "Blender Foundation" / f"Blender {ver}" / "blender.exe")
        cands.append(root / "Program Files (x86)" / "Steam" / "steamapps" / "common" / "Blender" / "blender.exe")
        cands.append(root / "Program Files" / "Steam" / "steamapps" / "common" / "Blender" / "blender.exe")
        cands.append(root / "install" / "steam" / "steamapps" / "common" / "Blender" / "blender.exe")
        cands.append(root / "SteamLibrary" / "steamapps" / "common" / "Blender" / "blender.exe")
    cands.extend(
        [
            Path("/Applications/Blender.app/Contents/MacOS/Blender"),
            Path("/usr/bin/blender"),
            Path("/usr/local/bin/blender"),
        ]
    )
    for cand in cands:
        try:
            if cand.is_file():
                return str(cand)
        except OSError:
            continue
    return "blender"


def resolve_default_bambu_exe() -> str:
    """Resolve Bambu Studio CLI executable via env vars, PATH, or standard OS install directories."""
    for env_key in ("TRIPO_BAMBU_EXE", "BAMBU_STUDIO_EXE"):
        val = (os.getenv(env_key) or "").strip()
        if val:
            return val
    which_hit = shutil.which("bambu-studio") or shutil.which("BambuStudio")
    if which_hit:
        return which_hit

    cands: List[Path] = []
    for drv in ("C", "D", "E"):
        root = Path(f"{drv}:/")
        cands.append(root / "Program Files" / "Bambu Studio" / "bambu-studio.exe")
        cands.append(root / "install" / "Bambu Studio" / "bambu-studio.exe")
    cands.extend(
        [
            Path("/Applications/BambuStudio.app/Contents/MacOS/BambuStudio"),
            Path("/usr/bin/bambu-studio"),
            Path("/usr/local/bin/bambu-studio"),
        ]
    )
    for cand in cands:
        try:
            if cand.is_file():
                return str(cand)
        except OSError:
            continue
    return "bambu-studio"


@dataclass
class OptimizationConfig:
    """Complete configuration for the 7-stage Tripo production optimization pipeline."""

    # General & classification
    mode: ModeType = "auto"
    up_axis: UpAxisType = "auto"

    # Physical calibration (mm)
    target_height_mm: Optional[float] = None
    target_length_mm: Optional[float] = None
    target_width_mm: Optional[float] = None
    target_max_dim_mm: Optional[float] = None
    default_normalized_max_mm: float = 200.0

    # Working mesh resolution & Tripo 3.5 ingestion
    working_faces: int = 0
    auto_max_working_faces: int = 650000
    tripo_task_json: Optional[str] = None
    input_units: Literal["auto", "meters", "mm"] = "auto"
    use_native_parts: bool = True
    preserve_textures: Literal["auto", "bake", "off"] = "auto"
    texture_bake_res: int = 2048

    # Alignment & symmetry
    symmetry: SymmetryType = "auto"
    sym_auto_mean_ratio: float = 0.025
    sym_auto_p90_ratio: float = 0.06
    seat_ground: bool = True
    ground_flat_tol_mm: float = 0.35
    level_max_tilt_deg: float = 12.0

    # Hybrid denoising & crease restoration
    normal_iters: int = 8
    pos_iters: int = 20
    sigma_s_ratio: float = 2.5
    sigma_r: float = 0.35
    crease_angle_deg: float = 28.0
    fidelity_weight: float = 0.025
    organic_taubin_iters: int = 10
    preserve_fading_ridges: bool = True
    micro_detail_strength: float = 0.0

    # Primitive extraction & GlobFit regularization
    enable_primitives: bool = True
    patch_break_angle_deg: float = 22.0
    plane_rms_ratio: float = 0.0045
    cyl_rms_ratio: float = 0.0055
    min_patch_area_ratio: float = 0.006
    globfit_angle_deg: float = 4.5
    globfit_radius_rel: float = 0.03
    snap_nominal_mm: float = 0.0
    project_strength: float = 0.95

    # Engineering & manufacturing conditioning
    shell_wall_mm: Optional[float] = None
    open_bottom: bool = False
    drain_hole_mm: Optional[float] = None
    min_wall_mm: float = 1.2
    overhang_deg: float = 45.0
    draft_min_deg: float = 1.5
    sdf_voxel_mm: Optional[float] = None
    sdf_fillet_iters: int = 0
    sdf_mean_iters: int = 1
    adaptive_wall: bool = False
    infill_lattice: str = "none"  # "none" | "gyroid"
    gyroid_period_mm: float = 16.0
    gyroid_wall_mm: float = 1.4

    # Export & backend options
    exports: Tuple[str, ...] = ("glb", "stl", "step")
    use_blender: bool = True
    blender_exe: str = field(default_factory=resolve_default_blender_exe)
    quad_remesh_faces: Optional[int] = None
    render_max_faces: int = 150000
    cad_nurbs_quads: int = 1600
    cad_use_nurbs: bool = True
    cad_nurbs_continuity: str = "g2_subd"  # "g2_subd" | "c0_pn"
    segment_parts: bool = True
    qa_render: bool = True

    # 3D printing & DFA assembly options
    printer: str = "bambu_x1c"
    material: str = "PLA"
    auto_assemble: bool = False
    joint_type: str = "auto"
    slice_bambu: bool = False
    bambu_exe: str = field(default_factory=resolve_default_bambu_exe)

    def to_dict(self) -> Dict[str, Any]:
        d = asdict(self)
        d["exports"] = list(self.exports)
        return d


PRESETS: Dict[str, Dict[str, Any]] = {
    "auto": {},
    "hard-surface": {
        "mode": "hard-surface",
        "normal_iters": 10,
        "pos_iters": 22,
        "sigma_r": 0.28,
        "crease_angle_deg": 25.0,
        "organic_taubin_iters": 0,
        "enable_primitives": True,
        "patch_break_angle_deg": 22.0,
        "project_strength": 0.98,
    },
    "hybrid": {
        "mode": "hybrid",
        "normal_iters": 10,
        "pos_iters": 20,
        "sigma_r": 0.35,
        "crease_angle_deg": 28.0,
        "organic_taubin_iters": 8,
        "enable_primitives": True,
        "patch_break_angle_deg": 20.0,
        "project_strength": 0.95,
    },
    "organic": {
        "mode": "organic",
        "normal_iters": 6,
        "pos_iters": 14,
        "sigma_r": 0.45,
        "crease_angle_deg": 32.0,
        "organic_taubin_iters": 10,
        "enable_primitives": False,
        "exports": ("glb", "stl", "blend"),
    },
    "print-ready": {
        "mode": "auto",
        "seat_ground": True,
        "ground_flat_tol_mm": 0.5,
        "min_wall_mm": 1.5,
        "exports": ("stl", "3mf", "glb"),
    },
    "cad-ready": {
        "mode": "hard-surface",
        "normal_iters": 10,
        "pos_iters": 18,
        "sigma_r": 0.28,
        "organic_taubin_iters": 2,
        "enable_primitives": True,
        "snap_nominal_mm": 0.5,
        "project_strength": 0.98,
        "exports": ("step", "glb", "stl"),
    },
    "tripo-h35": {
        "mode": "auto",
        "auto_max_working_faces": 650000,
        "use_native_parts": True,
        "preserve_textures": "auto",
    },
    "tripo-h35-parts": {
        "mode": "auto",
        "auto_max_working_faces": 650000,
        "use_native_parts": True,
        "preserve_textures": "off",
        "segment_parts": True,
        "exports": ("glb", "stl", "3mf", "step"),
    },
    "tripo-p2-quad": {
        "mode": "auto",
        "normal_iters": 4,
        "pos_iters": 8,
        "organic_taubin_iters": 0,
        "fidelity_weight": 0.08,
        "working_faces": -1,
        "render_max_faces": -1,
        "preserve_textures": "auto",
    },
}


def get_preset_config(preset: str = "auto", **overrides: Any) -> OptimizationConfig:
    """Create an OptimizationConfig from a named preset plus field overrides."""
    if preset not in PRESETS:
        raise ValueError(f"Unknown preset '{preset}'. Valid presets: {sorted(PRESETS)}")
    cfg = OptimizationConfig(**PRESETS[preset])
    valid_overrides = {k: v for k, v in overrides.items() if v is not None}
    if "exports" in valid_overrides and isinstance(valid_overrides["exports"], (list, set)):
        valid_overrides["exports"] = tuple(valid_overrides["exports"])
    return replace(cfg, **valid_overrides)
