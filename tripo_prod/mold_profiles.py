"""Injection molding material specifications, DFM design rules, and fastener boss lookup tables."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Dict


@dataclass(frozen=True)
class InjectionMaterial:
    """Thermoplastic injection molding engineering profile & handbook limits."""

    name: str
    display_name: str
    density_g_cm3: float
    shrinkage_pct: float
    nominal_wall_mm: float
    min_wall_mm: float
    max_wall_mm: float
    max_rib_wall_ratio: float
    min_draft_deg: float
    textured_draft_deg: float
    allowable_strain_pct: float
    elastic_modulus_mpa: float
    friction_coeff: float
    default_surface_finish: str
    general_tolerance_std: str = "ISO 2768-mK"
    cavity_pressure_mpa: float = 42.0


INJECTION_MATERIALS: Dict[str, InjectionMaterial] = {
    "ABS": InjectionMaterial(
        name="ABS",
        display_name="ABS (Acrylonitrile Butadiene Styrene)",
        density_g_cm3=1.05,
        shrinkage_pct=0.55,
        nominal_wall_mm=2.2,
        min_wall_mm=1.2,
        max_wall_mm=3.5,
        max_rib_wall_ratio=0.60,
        min_draft_deg=1.5,
        textured_draft_deg=3.0,
        allowable_strain_pct=2.5,
        elastic_modulus_mpa=2300.0,
        friction_coeff=0.35,
        default_surface_finish="VDI 27 / SPI B-2",
        general_tolerance_std="ISO 2768-mK",
        cavity_pressure_mpa=38.0,
    ),
    "PC_ABS": InjectionMaterial(
        name="PC_ABS",
        display_name="PC+ABS Blend (High-Impact Consumer Housing)",
        density_g_cm3=1.14,
        shrinkage_pct=0.55,
        nominal_wall_mm=2.0,
        min_wall_mm=1.2,
        max_wall_mm=3.2,
        max_rib_wall_ratio=0.60,
        min_draft_deg=1.5,
        textured_draft_deg=3.0,
        allowable_strain_pct=2.2,
        elastic_modulus_mpa=2400.0,
        friction_coeff=0.38,
        default_surface_finish="VDI 24 (Fine Matte)",
        general_tolerance_std="ISO 2768-mK",
        cavity_pressure_mpa=45.0,
    ),
    "PC": InjectionMaterial(
        name="PC",
        display_name="Polycarbonate (Optical / Structural)",
        density_g_cm3=1.20,
        shrinkage_pct=0.60,
        nominal_wall_mm=2.0,
        min_wall_mm=1.2,
        max_wall_mm=3.5,
        max_rib_wall_ratio=0.55,
        min_draft_deg=1.5,
        textured_draft_deg=3.0,
        allowable_strain_pct=2.0,
        elastic_modulus_mpa=2350.0,
        friction_coeff=0.38,
        default_surface_finish="SPI A-2 / VDI 21",
        general_tolerance_std="ISO 2768-mK",
        cavity_pressure_mpa=55.0,
    ),
    "PP": InjectionMaterial(
        name="PP",
        display_name="Polypropylene (Living Hinge / Chemical Resistant)",
        density_g_cm3=0.91,
        shrinkage_pct=1.60,
        nominal_wall_mm=2.0,
        min_wall_mm=1.0,
        max_wall_mm=3.5,
        max_rib_wall_ratio=0.55,
        min_draft_deg=1.5,
        textured_draft_deg=3.0,
        allowable_strain_pct=5.0,
        elastic_modulus_mpa=1400.0,
        friction_coeff=0.25,
        default_surface_finish="VDI 27",
        general_tolerance_std="ISO 2768-mK",
        cavity_pressure_mpa=32.0,
    ),
    "PA66_GF30": InjectionMaterial(
        name="PA66_GF30",
        display_name="PA66 + 30% Glass Fiber (High-Stiffness Bracket)",
        density_g_cm3=1.36,
        shrinkage_pct=0.50,
        nominal_wall_mm=2.2,
        min_wall_mm=1.4,
        max_wall_mm=4.0,
        max_rib_wall_ratio=0.50,
        min_draft_deg=2.0,
        textured_draft_deg=3.5,
        allowable_strain_pct=1.2,
        elastic_modulus_mpa=8500.0,
        friction_coeff=0.32,
        default_surface_finish="VDI 30",
        general_tolerance_std="ISO 2768-mK",
        cavity_pressure_mpa=50.0,
    ),
}


SCREW_BOSS_TABLE: Dict[str, Dict[str, float]] = {
    "M2": {
        "pilot_dia_mm": 1.6,
        "boss_od_mm": 3.8,
        "thru_dia_mm": 2.3,
        "cbore_dia_mm": 4.4,
        "cbore_depth_mm": 2.0,
        "engage_depth_mm": 6.0,
    },
    "M2.5": {
        "pilot_dia_mm": 2.0,
        "boss_od_mm": 4.8,
        "thru_dia_mm": 2.8,
        "cbore_dia_mm": 5.4,
        "cbore_depth_mm": 2.5,
        "engage_depth_mm": 7.0,
    },
    "M3": {
        "pilot_dia_mm": 2.5,
        "boss_od_mm": 5.8,
        "thru_dia_mm": 3.4,
        "cbore_dia_mm": 6.2,
        "cbore_depth_mm": 3.0,
        "engage_depth_mm": 8.5,
    },
}


def get_injection_material(name: str) -> InjectionMaterial:
    """Resolve an injection molding resin profile by case-insensitive key or alias."""
    norm = name.strip().upper().replace("-", "_").replace("+", "_")
    if norm in INJECTION_MATERIALS:
        return INJECTION_MATERIALS[norm]
    raise ValueError(f"Unknown injection material {name!r}. Available: {sorted(INJECTION_MATERIALS)}")
