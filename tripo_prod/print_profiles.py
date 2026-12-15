"""Hardware printer & material profiles plus Bambu Studio profile inheritance resolver."""

from __future__ import annotations

from dataclasses import dataclass
import json
import os
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

from .config import resolve_default_bambu_exe


def resolve_default_bbl_profile_dir() -> Path:
    """Resolve Bambu Studio BBL system filament/process/machine profile directory."""
    env_dir = (os.getenv("TRIPO_BBL_PROFILE_DIR") or "").strip()
    if env_dir:
        return Path(env_dir)
    bambu_exe = Path(resolve_default_bambu_exe())
    cands: List[Path] = []
    if bambu_exe.is_file():
        cands.append(bambu_exe.resolve().parent / "resources" / "profiles" / "BBL")
    for drv in ("C", "D", "E"):
        root = Path(f"{drv}:/")
        cands.append(root / "Program Files" / "Bambu Studio" / "resources" / "profiles" / "BBL")
        cands.append(root / "install" / "Bambu Studio" / "resources" / "profiles" / "BBL")
    cands.extend(
        [
            Path("/Applications/BambuStudio.app/Contents/Resources/profiles/BBL"),
            Path("/usr/share/bambu-studio/resources/profiles/BBL"),
        ]
    )
    for cand in cands:
        try:
            if cand.is_dir():
                return cand
        except OSError:
            continue
    return Path("resources/profiles/BBL")


BBL_PROFILE_DIR = resolve_default_bbl_profile_dir()


@dataclass(frozen=True)
class PrinterProfile:
    """Target additive manufacturing hardware capabilities & tolerance baselines."""

    name: str
    display_name: str
    bed_x_mm: float
    bed_y_mm: float
    bed_z_mm: float
    usable_z_mm: float
    exclusion_xy_mm: Optional[Tuple[float, float, float, float]]  # (x0, y0, x1, y1) corner keep-out
    nozzle_mm: float
    min_wall_mm: float
    min_feature_mm: float
    overhang_deg: float
    xy_clearance_mm: float
    z_clearance_mm: float
    needs_drain_holes: bool = False
    bambu_machine_json: Optional[str] = None
    bambu_process_json: Optional[str] = None
    enclosed_chamber: bool = True
    max_nozzle_temp_c: int = 300
    max_bed_temp_c: int = 110


@dataclass(frozen=True)
class MaterialProfile:
    """Target print filament / resin / powder properties."""

    name: str
    density_g_cm3: float
    shrinkage_pct: float
    default_layer_mm: float
    default_wall_loops: int
    default_infill_pct: int
    default_support_type: str
    bambu_filament_json: Optional[str] = None
    requires_enclosure: bool = False
    min_nozzle_temp_c: int = 210
    min_bed_temp_c: int = 45
    bambu_filament_by_printer: Optional[Dict[str, str]] = None
    mechanical_notes: str = ""


PRINTER_PROFILES: Dict[str, PrinterProfile] = {
    "bambu_x1c": PrinterProfile(
        name="bambu_x1c",
        display_name="Bambu Lab X1 Carbon (0.4 mm)",
        bed_x_mm=256.0,
        bed_y_mm=256.0,
        bed_z_mm=256.0,
        usable_z_mm=250.0,
        exclusion_xy_mm=(0.0, 0.0, 18.0, 28.0),
        nozzle_mm=0.4,
        min_wall_mm=1.2,
        min_feature_mm=0.8,
        overhang_deg=48.0,
        xy_clearance_mm=0.20,
        z_clearance_mm=0.35,
        needs_drain_holes=False,
        bambu_machine_json=str(BBL_PROFILE_DIR / "machine" / "Bambu Lab X1 Carbon 0.4 nozzle.json"),
        bambu_process_json=str(BBL_PROFILE_DIR / "process" / "0.20mm Standard @BBL X1C.json"),
    ),
    "bambu_a1_mini": PrinterProfile(
        name="bambu_a1_mini",
        display_name="Bambu Lab A1 mini (0.4 mm)",
        bed_x_mm=180.0,
        bed_y_mm=180.0,
        bed_z_mm=180.0,
        usable_z_mm=178.0,
        exclusion_xy_mm=None,
        nozzle_mm=0.4,
        min_wall_mm=1.2,
        min_feature_mm=0.8,
        overhang_deg=48.0,
        xy_clearance_mm=0.22,
        z_clearance_mm=0.35,
        needs_drain_holes=False,
        bambu_machine_json=str(BBL_PROFILE_DIR / "machine" / "Bambu Lab A1 mini 0.4 nozzle.json"),
        bambu_process_json=str(BBL_PROFILE_DIR / "process" / "0.20mm Standard @BBL A1M.json"),
        enclosed_chamber=False,
        max_nozzle_temp_c=300,
        max_bed_temp_c=80,
    ),
    "sla_resin": PrinterProfile(
        name="sla_resin",
        display_name="Industrial LCD / SLA Resin (9-inch)",
        bed_x_mm=218.0,
        bed_y_mm=122.0,
        bed_z_mm=250.0,
        usable_z_mm=245.0,
        exclusion_xy_mm=None,
        nozzle_mm=0.05,
        min_wall_mm=1.5,
        min_feature_mm=0.3,
        overhang_deg=35.0,
        xy_clearance_mm=0.15,
        z_clearance_mm=0.25,
        needs_drain_holes=True,
    ),
    "sls_nylon": PrinterProfile(
        name="sls_nylon",
        display_name="Industrial SLS PA12 Powder Bed",
        bed_x_mm=300.0,
        bed_y_mm=300.0,
        bed_z_mm=300.0,
        usable_z_mm=295.0,
        exclusion_xy_mm=None,
        nozzle_mm=0.1,
        min_wall_mm=1.0,
        min_feature_mm=0.6,
        overhang_deg=90.0,
        xy_clearance_mm=0.35,
        z_clearance_mm=0.40,
        needs_drain_holes=True,
    ),
}

MATERIAL_PROFILES: Dict[str, MaterialProfile] = {
    "PLA": MaterialProfile(
        name="PLA",
        density_g_cm3=1.24,
        shrinkage_pct=0.25,
        default_layer_mm=0.20,
        default_wall_loops=3,
        default_infill_pct=15,
        default_support_type="tree(auto)",
        bambu_filament_json=str(BBL_PROFILE_DIR / "filament" / "Bambu PLA Basic @BBL X1C.json"),
        bambu_filament_by_printer={
            "bambu_a1_mini": str(BBL_PROFILE_DIR / "filament" / "Bambu PLA Basic @BBL A1M.json"),
        },
    ),
    "PETG": MaterialProfile(
        name="PETG",
        density_g_cm3=1.27,
        shrinkage_pct=0.35,
        default_layer_mm=0.20,
        default_wall_loops=3,
        default_infill_pct=20,
        default_support_type="tree(auto)",
        bambu_filament_json=str(BBL_PROFILE_DIR / "filament" / "Bambu PETG Basic @BBL X1C.json"),
        bambu_filament_by_printer={
            "bambu_a1_mini": str(BBL_PROFILE_DIR / "filament" / "Bambu PETG Basic @BBL A1M 0.4 nozzle.json"),
        },
    ),
    "ABS": MaterialProfile(
        name="ABS",
        density_g_cm3=1.04,
        shrinkage_pct=0.65,
        default_layer_mm=0.20,
        default_wall_loops=4,
        default_infill_pct=20,
        default_support_type="tree(auto)",
        bambu_filament_json=str(BBL_PROFILE_DIR / "filament" / "Bambu ABS @BBL X1C.json"),
        requires_enclosure=True,
        min_nozzle_temp_c=250,
        min_bed_temp_c=90,
    ),
    "TPU95A": MaterialProfile(
        name="TPU95A",
        density_g_cm3=1.21,
        shrinkage_pct=0.50,
        default_layer_mm=0.16,
        default_wall_loops=2,
        default_infill_pct=15,
        default_support_type="normal(auto)",
        bambu_filament_json=str(BBL_PROFILE_DIR / "filament" / "Bambu TPU 95A @BBL X1C.json"),
        bambu_filament_by_printer={
            "bambu_a1_mini": str(BBL_PROFILE_DIR / "filament" / "Bambu TPU 95A @BBL A1M.json"),
        },
        mechanical_notes="Flexible elastomer; not suitable for rigid bending levers",
    ),
    "PAHT_CF": MaterialProfile(
        name="PAHT_CF",
        density_g_cm3=1.36,
        shrinkage_pct=0.35,
        default_layer_mm=0.20,
        default_wall_loops=4,
        default_infill_pct=25,
        default_support_type="tree(auto)",
        bambu_filament_json=str(BBL_PROFILE_DIR / "filament" / "Bambu PAHT-CF @BBL X1C.json"),
        requires_enclosure=True,
        min_nozzle_temp_c=280,
        min_bed_temp_c=90,
        mechanical_notes="High-temp carbon-fiber nylon; hardened steel nozzle & enclosure required",
    ),
    "PPS_CF": MaterialProfile(
        name="PPS_CF",
        density_g_cm3=1.26,
        shrinkage_pct=0.25,
        default_layer_mm=0.20,
        default_wall_loops=4,
        default_infill_pct=25,
        default_support_type="normal(auto)",
        bambu_filament_json=str(BBL_PROFILE_DIR / "filament" / "Bambu PPS-CF @BBL X1E.json"),
        requires_enclosure=True,
        min_nozzle_temp_c=315,
        min_bed_temp_c=100,
        mechanical_notes="Ultra-rigid impact/heat-resistant engineering plastic; requires >=315C high-temp printer (e.g. X1E/H2D)",
    ),
    "Resin_Tough": MaterialProfile(
        name="Resin_Tough",
        density_g_cm3=1.18,
        shrinkage_pct=0.80,
        default_layer_mm=0.05,
        default_wall_loops=1,
        default_infill_pct=100,
        default_support_type="tree(auto)",
    ),
    "PA12_SLS": MaterialProfile(
        name="PA12_SLS",
        density_g_cm3=1.01,
        shrinkage_pct=1.80,
        default_layer_mm=0.10,
        default_wall_loops=1,
        default_infill_pct=100,
        default_support_type="none",
    ),
}


def resolve_filament_json_for_printer(printer: PrinterProfile, material: MaterialProfile) -> Optional[Path]:
    """Return printer-matched Bambu filament JSON path when available on disk."""
    by_pr = material.bambu_filament_by_printer or {}
    if printer.name in by_pr:
        cand = Path(by_pr[printer.name])
        if cand.exists():
            return cand
    if material.bambu_filament_json:
        cand = Path(material.bambu_filament_json)
        if cand.exists():
            return cand
    return None


def check_hardware_material_compatibility(printer: PrinterProfile, material: MaterialProfile) -> Tuple[bool, List[str]]:
    """Verify chamber enclosure, nozzle temperature, and bed temperature requirements."""
    issues: List[str] = []
    if material.requires_enclosure and not printer.enclosed_chamber:
        issues.append(f"{material.name} requires an enclosed heated chamber, which {printer.display_name} lacks.")
    if material.min_nozzle_temp_c > printer.max_nozzle_temp_c:
        issues.append(
            f"{material.name} requires >= {material.min_nozzle_temp_c}C nozzle temperature, exceeding {printer.display_name} limit ({printer.max_nozzle_temp_c}C)."
        )
    if material.min_bed_temp_c > printer.max_bed_temp_c:
        issues.append(
            f"{material.name} requires >= {material.min_bed_temp_c}C bed temperature, exceeding {printer.display_name} limit ({printer.max_bed_temp_c}C)."
        )
    return (len(issues) == 0), issues


def get_printer_profile(name: str) -> PrinterProfile:
    key = name.strip().lower()
    if key not in PRINTER_PROFILES:
        raise ValueError(f"Unknown printer profile {name!r}. Available: {sorted(PRINTER_PROFILES)}")
    return PRINTER_PROFILES[key]


def get_material_profile(name: str) -> MaterialProfile:
    for k, prof in MATERIAL_PROFILES.items():
        if k.lower() == name.strip().lower():
            return prof
    raise ValueError(f"Unknown material profile {name!r}. Available: {sorted(MATERIAL_PROFILES)}")


def resolve_bambu_profile_json(
    json_path: Path,
    overrides: Optional[Dict[str, Any]] = None,
) -> Dict[str, Any]:
    """Flatten Bambu Studio JSON `inherits` chain recursively and apply explicit overrides."""
    seen = set()

    def _load_merged(p: Path) -> Dict[str, Any]:
        rp = p.resolve()
        if rp in seen or not rp.exists():
            return {}
        seen.add(rp)
        raw = json.loads(rp.read_text(encoding="utf-8"))
        inh = raw.get("inherits")
        merged: Dict[str, Any] = {}
        if isinstance(inh, str) and inh.strip():
            parent_p = rp.parent / f"{inh.strip()}.json"
            if parent_p.exists():
                merged.update(_load_merged(parent_p))
        for k, v in raw.items():
            if k != "inherits":
                merged[k] = v
        return merged

    resolved = _load_merged(Path(json_path))
    if overrides:
        for k, v in overrides.items():
            resolved[k] = v
    return resolved
