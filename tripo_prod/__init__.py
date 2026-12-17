"""tripo_prod: Production-grade Tripo 3D product model, 3D printing, DFA assembly & factory DFM engine."""

__version__ = "1.2.0"

from .blender_backend import run_blender_workbench_4views
from .cad_exporter import audit_bezier_patch_continuity
from .assembly import (
    AssemblyPart,
    AssemblyResult,
    AssemblyVerification,
    JointRecord,
    SplitPlane,
    design_and_verify_assembly,
    plan_assembly_sequence,
    split_solid_localized,
)
from .config import OptimizationConfig, get_preset_config
from .denoising import denoise_parts_seam_locked
from .engineering import prune_trapped_internal_cavities, shell_mesh_organic_sdf
from .draft_mold import (
    DraftAudit,
    DraftEnvelopeGrid,
    SliderPlan,
    analyze_draft_and_undercuts,
    evaluate_pull_direction_and_tonnage,
    reconstruct_drafted_solid,
)
from .drawing_2d import generate_engineering_drawing
from .factory_pipeline import FactoryDFMResult, run_factory_dfm_pipeline
from .injection_dfm import SDFVolumeCache, build_sdf_volume_cache, compute_snap_fit_mechanics
from .mold_profiles import INJECTION_MATERIALS, InjectionMaterial, get_injection_material
from .overmolding import (
    ElastomerMaterial,
    OVERMOLD_ELASTOMERS,
    get_overmold_elastomer,
    synthesize_2k_overmold_grip,
)
from .packaging import InternalComponent, PackagingSpec, PortCutout, audit_packaging, auto_generate_packaging_spec, transform_packaging_spec
from .parametric_export import export_parametric_cad_script
from .parting_line import PartingSurface, apply_reveal_groove, extract_parting_surface, split_along_parting_surface
from .pipeline import OptimizationResult, optimize_tripo_model
from .preprocess import vtk_voxelize_solid
from .print_optimizer import (
    add_drain_and_vent_holes,
    audit_structural_printability,
    generate_tolerance_coupon,
    optimize_for_3d_printing,
    optimize_print_orientation,
    slice_with_bambu_studio,
)
from .print_profiles import MATERIAL_PROFILES, PRINTER_PROFILES, MaterialProfile, PrinterProfile, check_hardware_material_compatibility
from .tripo_v35_adapter import (
    NativeScenePart,
    TripoSourceInfo,
    load_tripo_scene,
    run_tripo_v35_generate,
    run_tripo_v35_post,
    run_tripo_v35_task_op,
)

__all__ = [
    "OptimizationConfig",
    "OptimizationResult",
    "NativeScenePart",
    "TripoSourceInfo",
    "PrinterProfile",
    "MaterialProfile",
    "PRINTER_PROFILES",
    "MATERIAL_PROFILES",
    "SplitPlane",
    "JointRecord",
    "AssemblyPart",
    "AssemblyVerification",
    "AssemblyResult",
    "InjectionMaterial",
    "INJECTION_MATERIALS",
    "SliderPlan",
    "DraftAudit",
    "DraftEnvelopeGrid",
    "SDFVolumeCache",
    "PartingSurface",
    "InternalComponent",
    "PortCutout",
    "PackagingSpec",
    "transform_packaging_spec",
    "FactoryDFMResult",
    "get_preset_config",
    "get_injection_material",
    "load_tripo_scene",
    "run_tripo_v35_generate",
    "run_tripo_v35_post",
    "run_tripo_v35_task_op",
    "run_blender_workbench_4views",
    "optimize_tripo_model",
    "optimize_for_3d_printing",
    "optimize_print_orientation",
    "audit_structural_printability",
    "check_hardware_material_compatibility",
    "add_drain_and_vent_holes",
    "generate_tolerance_coupon",
    "slice_with_bambu_studio",
    "design_and_verify_assembly",
    "analyze_draft_and_undercuts",
    "evaluate_pull_direction_and_tonnage",
    "build_sdf_volume_cache",
    "reconstruct_drafted_solid",
    "extract_parting_surface",
    "split_along_parting_surface",
    "apply_reveal_groove",
    "audit_packaging",
    "auto_generate_packaging_spec",
    "compute_snap_fit_mechanics",
    "generate_engineering_drawing",
    "export_parametric_cad_script",
    "run_factory_dfm_pipeline",
    "plan_assembly_sequence",
    "split_solid_localized",
    "prune_trapped_internal_cavities",
    "shell_mesh_organic_sdf",
    "audit_bezier_patch_continuity",
    "ElastomerMaterial",
    "OVERMOLD_ELASTOMERS",
    "get_overmold_elastomer",
    "synthesize_2k_overmold_grip",
    "denoise_parts_seam_locked",
    "vtk_voxelize_solid",
]
