"""Regression tests for v1.1.0 Wave-2 real-world stress optimization fixes."""

from __future__ import annotations

import tempfile
from pathlib import Path

import manifold3d as m3d
import numpy as np
import trimesh
from OCP.BRepCheck import BRepCheck_Analyzer

from tripo_prod.alignment import align_and_symmetrize
from tripo_prod.assembly import (
    _single_component_to_ocp_solid,
    design_and_verify_assembly,
    plan_part_splits,
)
from tripo_prod.cad_exporter import export_hybrid_step
from tripo_prod.config import get_preset_config
from tripo_prod.denoising import denoise_hybrid
from tripo_prod.draft_mold import evaluate_pull_direction_and_tonnage
from tripo_prod.drawing_2d import generate_engineering_drawing
from tripo_prod.engineering import condition_for_manufacturing
from tripo_prod.injection_dfm import build_inner_clip_manifold, synthesize_injection_bosses
from tripo_prod.mold_profiles import get_injection_material
from tripo_prod.overmolding import synthesize_2k_overmold_grip
from tripo_prod.packaging import (
    apply_packaging_features,
    audit_packaging,
    auto_generate_packaging_spec,
)
from tripo_prod.parting_line import extract_parting_surface, split_along_parting_surface
from tripo_prod.preprocess import from_manifold, to_manifold
from tripo_prod.primitives import fit_and_regularize_primitives
from tripo_prod.print_profiles import get_printer_profile


def _rounded_box_manifold(ext_x: float, ext_y: float, ext_z: float, rad: float = 4.0) -> m3d.Manifold:
    """Create a smooth rounded rectangular box centered in XY and resting on Z>=0."""
    ix = max(ext_x - 2.0 * rad, 2.0)
    iy = max(ext_y - 2.0 * rad, 2.0)
    iz = max(ext_z - 2.0 * rad, 2.0)
    corners = []
    for sx in (-0.5 * ix, 0.5 * ix):
        for sy in (-0.5 * iy, 0.5 * iy):
            for sz in (rad, rad + iz):
                corners.append(m3d.Manifold.sphere(rad, 16).translate([sx, sy, sz]))
    return m3d.Manifold.compose(corners).hull()


def test_thin_slab_front_orientation_and_localized_spike_guard() -> None:
    """1. Thin front/back slab keeps recessed screen & asymmetric buttons on -Y and blocks false NNI spike."""
    body = _rounded_box_manifold(160.0, 34.0, 72.0, rad=4.0)
    # Recessed bezel screen on -Y front face (flat back sits cleanly at +Y)
    screen_cut = m3d.Manifold.cube([76.0, 10.0, 44.0], True).translate([0.0, -16.5, 36.0])
    # Localized asymmetric joystick/button boss ONLY on (+X, -Y) front panel (~9 mm relief out of Y=-17)
    nub = m3d.Manifold.cylinder(18.0, 9.0, 7.5, 24, True).rotate([90.0, 0.0, 0.0]).translate([54.0, -17.0, 44.0])
    console_man = (body - screen_cut + nub).refine_to_length(3.0)

    # Rotate 180 deg around Z so flat back starts facing -Y and recessed screen starts on +Y
    flipped = from_manifold(console_man)
    flipped.apply_transform(trimesh.transformations.rotation_matrix(np.pi, [0.0, 0.0, 1.0]))

    cfg = get_preset_config("hybrid", symmetry="auto", seat_ground=True)
    aligned, meta = align_and_symmetrize(flipped, cfg, resolved_mode="hybrid")

    assert aligned.is_watertight
    assert meta["symmetry_enforced"] is False, f"Localized asymmetric buttons should not be mirrored: {meta}"
    # Verify flat back rotated to +Y while screen/buttons sit on -Y (more planar +Y triangles than -Y)
    fc = aligned.triangles_center
    fn = aligned.face_normals
    fa = aligned.area_faces
    pos_y_flat = float(np.sum(fa[(fc[:, 1] > 0.25 * 34.0) & (fn[:, 1] >= 0.90)]))
    neg_y_flat = float(np.sum(fa[(fc[:, 1] < -0.25 * 34.0) & (fn[:, 1] <= -0.90)]))
    assert pos_y_flat >= neg_y_flat, f"Expected flatter +Y back ({pos_y_flat:.1f}) vs -Y screen ({neg_y_flat:.1f})"

    # Inject mild sensor ripple so denoising tightens normals without NNI degradation
    rng = np.random.default_rng(42)
    noisy = aligned.copy()
    noisy.vertices = noisy.vertices + rng.normal(0.0, 0.08, size=noisy.vertices.shape)
    noisy.fix_normals()
    denoised, dmeta = denoise_hybrid(noisy, cfg, resolved_mode="hybrid")
    assert denoised.is_watertight
    assert dmeta["nni_reduction_pct"] >= 0.0


def test_pedestal_ring_stability_and_analytical_closed_step(tmp_path: Path) -> None:
    """2. Tilted pedestal foot stabilizes properly and high-analytical CAD closes as plane+cylinder STEP."""
    # Circular pedestal foot + tapered kettle body, tilted slightly by 0.5 mm across its base
    foot_ring = m3d.Manifold.cylinder(8.0, 44.0, 44.0, 48, False) - m3d.Manifold.cylinder(8.0, 30.0, 30.0, 48, False)
    dome = m3d.Manifold.cylinder(96.0, 46.0, 26.0, 48, False).translate([0.0, 0.0, 7.0])
    kettle_man = (foot_ring + dome).refine_to_length(4.5)
    kettle = from_manifold(kettle_man)
    tilt = trimesh.transformations.rotation_matrix(np.radians(0.65), [0.0, 1.0, 0.0])
    kettle.apply_transform(tilt)
    kettle.apply_translation([0.0, 0.0, -float(kettle.bounds[0, 2])])

    cfg_k = get_preset_config("hybrid", target_height_mm=120.0, seat_ground=True)
    aligned_k, _ = align_and_symmetrize(kettle, cfg_k)
    cond_k, k_meta = condition_for_manufacturing(aligned_k, cfg_k, tmp_path / "cond_k")
    assert cond_k.is_watertight
    assert k_meta["dfm"]["standing_stable"] is True, f"Expected pedestal foot stable, got {k_meta['dfm']}"
    assert k_meta["dfm"]["base_contact_area_mm2"] > 100.0

    # Stepped box + cylinder CAD closed-solid STEP (retaining native plane & cylinder faces)
    box = m3d.Manifold.cube([80.0, 60.0, 20.0], True).translate([0.0, 0.0, 10.0])
    cyl = m3d.Manifold.cylinder(30.0, 18.0, 18.0, 48, False).translate([0.0, 0.0, 20.0])
    cad_mesh = from_manifold((box + cyl).refine_to_length(3.0))
    cfg_cad = get_preset_config("cad-ready", snap_nominal_mm=0.5)
    reg, prim_model, _ = fit_and_regularize_primitives(cad_mesh, cfg_cad, has_x_sym=True, resolved_mode="cad-ready")
    step_audit = export_hybrid_step(reg, prim_model, tmp_path / "stepped_closed.step", cfg_cad)
    assert step_audit["step_valid"] is True
    assert step_audit["is_closed_solid"] is True
    assert step_audit["surface_counts"]["plane"] >= 4
    assert step_audit["surface_counts"]["cylinder"] >= 1


def test_u_arch_crown_split_and_compact_enclosure_mid_split(tmp_path: Path) -> None:
    """3. Oversized U-arch splits at X=0 crown; compact functional housing splits 2 halves; <3k shell closes."""
    # Part A: Oversized U-arch headphone headband (X span = 212 mm > A1 mini 180 mm bed)
    arch_segs = []
    for theta in np.linspace(-0.50 * np.pi, 0.50 * np.pi, 15):
        cx = 92.0 * np.sin(theta)
        cz = 42.0 + 138.0 * np.cos(theta)
        arch_segs.append(m3d.Manifold.sphere(16.0, 14).translate([float(cx), 0.0, float(cz)]))
    cup_l = m3d.Manifold.cylinder(28.0, 22.0, 22.0, 20, True).rotate([0.0, 90.0, 0.0]).translate([-92.0, 0.0, 28.0])
    cup_r = m3d.Manifold.cylinder(28.0, 22.0, 22.0, 20, True).rotate([0.0, 90.0, 0.0]).translate([92.0, 0.0, 28.0])
    u_arch_man = m3d.Manifold.batch_boolean(
        [m3d.Manifold.compose([arch_segs[i], arch_segs[i + 1]]).hull() for i in range(len(arch_segs) - 1)]
        + [cup_l, cup_r],
        m3d.OpType.Add,
    )
    u_arch = from_manifold(u_arch_man)
    u_arch.apply_translation([0.0, 0.0, -float(u_arch.bounds[0, 2])])

    pr_a1m = get_printer_profile("bambu_a1_mini")
    splits_u = plan_part_splits(u_arch, None, pr_a1m, strategy="auto", max_parts=6)
    assert len(splits_u) == 1, f"Expected single X=0 crown split on U-arch, got {splits_u}"
    assert abs(splits_u[0].normal[0]) > 0.9

    # Bed-fitting small dome under strategy="auto" must produce 0 splits
    small_dome = from_manifold(_rounded_box_manifold(72.0, 52.0, 32.0, rad=5.0).refine_to_length(4.0))
    assert plan_part_splits(small_dome, None, pr_a1m, strategy="auto") == []

    # Part B: Compact 72 mm functional enclosure -> 2 horizontal halves + 2 STEP solids
    asm_res = design_and_verify_assembly(
        small_dome,
        out_dir=tmp_path / "compact_tws_asm",
        stem="compact_tws",
        printer_name="bambu_a1_mini",
        strategy="functional",
        run_slicer=False,
        export_step=True,
        generate_coupon=False,
    )
    assert len(asm_res.parts) == 2
    assert asm_res.verification.collision_free is True
    assert asm_res.verification.deadlock_free_sequence is True
    assert asm_res.verification.step_valid is True
    assert asm_res.verification.step_solids == 2

    # Part C: <3000-face thin hollow shell converts cleanly to valid OCP TopoDS_Solid
    outer_shell = _rounded_box_manifold(76.0, 56.0, 36.0, rad=6.0)
    inner_cav = _rounded_box_manifold(68.0, 48.0, 30.0, rad=4.0).translate([0.0, 0.0, 3.0])
    thin_shell = from_manifold((outer_shell - inner_cav).simplify(0.25))
    assert len(thin_shell.faces) < 3000
    ocp_solid = _single_component_to_ocp_solid(thin_shell, max_tris=2900)
    assert ocp_solid is not None and BRepCheck_Analyzer(ocp_solid).IsValid()


def test_packaging_curved_shell_zero_protrusion_and_eroded_bosses() -> None:
    """4. Auto packaging fits curved domed shells with 0.0 mm3 exterior protrusion; eroded bosses stay inside."""
    dome = m3d.Manifold.sphere(56.0, 40).scale([1.0, 0.80, 0.90]).translate([0.0, 0.0, 38.0])
    floor_trim = m3d.Manifold.cube([160.0, 160.0, 80.0], True).translate([0.0, 0.0, -40.0])
    outer_man = (dome - floor_trim).refine_to_length(4.0)
    outer_mesh = from_manifold(outer_man)
    wall_mm = 2.2
    mat = get_injection_material("ABS")

    parting = extract_parting_surface(outer_mesh, mode="silhouette")
    spec = auto_generate_packaging_spec(outer_mesh, wall_mm=wall_mm, parting_z=parting.z_mean, product_name="dome_pod")
    inner_clip = build_inner_clip_manifold(outer_mesh, inset_mm=wall_mm + 0.15)
    full_shell = outer_man - inner_clip
    lower_man, upper_man, _ = split_along_parting_surface(full_shell, parting, grid_n=48)

    lower_pk, upper_pk, _ = apply_packaging_features(lower_man, upper_man, inner_clip, spec, wall_mm, mat, outer_mesh)
    pkg_audit = audit_packaging({"lower": lower_pk, "upper": upper_pk}, spec, outer_solid_man=outer_man)
    assert all(c["protrusion_outside_mm3"] == 0.0 for c in pkg_audit["components"]), f"Unexpected exterior protrusion: {pkg_audit}"
    assert pkg_audit["all_hard_collision_free"] is True, f"Unexpected packaging collision: {pkg_audit}"

    lower_b, upper_b, boss_meta = synthesize_injection_bosses(
        lower_pk,
        upper_pk,
        outer_mesh,
        inner_clip,
        None,
        parting,
        wall_mm,
        mat,
        n_bosses=4,
    )
    assert boss_meta["bosses_placed"] >= 2
    ext_protrusion = float(((lower_b + upper_b) - outer_man).volume())
    assert ext_protrusion < 1e-2, f"Bosses protruded {ext_protrusion:.3f} mm3 outside curved skin"


def test_clamshell_pull_axis_2k_wing_grips_and_wall_leader(tmp_path: Path) -> None:
    """5. Thin dual-grip console picks +-Y pull + 2K wing grips; perforated vessel locks +Z; 2D drawing shows WALL leader."""
    # Thin wide dual-grip console in Z-up resting orientation (X=170, Y=34, Z=78 -> ext_y <= 0.65 * ext_x)
    console_man = _rounded_box_manifold(170.0, 34.0, 78.0, rad=5.0)
    grip_l = m3d.Manifold.sphere(15.0, 16).scale([1.1, 1.05, 1.2]).translate([-68.0, 0.0, 8.0])
    grip_r = m3d.Manifold.sphere(15.0, 16).scale([1.1, 1.05, 1.2]).translate([68.0, 0.0, 8.0])
    rec = m3d.Manifold.cube([74.0, 8.0, 44.0], True).translate([0.0, -17.0, 39.0])
    console_mesh = from_manifold((console_man + grip_l + grip_r - rec).refine_to_length(4.0))
    console_mesh.apply_translation([0.0, 0.0, -float(console_mesh.bounds[0, 2])])

    eval_c = evaluate_pull_direction_and_tonnage(console_mesh, auto_search=True)
    assert abs(eval_c["recommended_axis"][1]) > 0.9, f"Expected +-Y clamshell pull for thin console, got {eval_c['recommended_axis']}"

    # Standing perforated vessel with radial cutouts locks upright +Z
    vessel_body = m3d.Manifold.cylinder(155.0, 50.0, 46.0, 48, False)
    hole1 = m3d.Manifold.cylinder(120.0, 12.0, 12.0, 20, True).rotate([0.0, 90.0, 0.0]).translate([0.0, 0.0, 80.0])
    hole2 = m3d.Manifold.cylinder(120.0, 12.0, 12.0, 20, True).rotate([90.0, 0.0, 0.0]).translate([0.0, 0.0, 112.0])
    vessel_mesh = from_manifold((vessel_body - hole1 - hole2).refine_to_length(4.5))
    eval_v = evaluate_pull_direction_and_tonnage(vessel_mesh, auto_search=True)
    assert eval_v["recommended_axis"][2] > 0.9, f"Expected +Z pull for standing perforated vessel, got {eval_v['recommended_axis']}"

    # Mold-frame wide dual-grip console (pulled along +Z after XY rotation -> thin Z height, wide X grips)
    mold_console = from_manifold(_rounded_box_manifold(170.0, 78.0, 34.0, rad=5.0).refine_to_length(4.0))
    wall_mm = 2.2
    parting = extract_parting_surface(mold_console, mode="planar", custom_z_mm=17.0)
    inner_clip = build_inner_clip_manifold(mold_console, inset_mm=wall_mm + 0.15)
    full_shell = to_manifold(mold_console) - inner_clip
    lower_m, upper_m, _ = split_along_parting_surface(full_shell, parting, grid_n=48)
    upper_g, lower_g, tpe_parts, over_meta = synthesize_2k_overmold_grip(
        upper_m,
        lower_m,
        full_shell,
        mold_console,
        parting,
        wall_mm=wall_mm,
        sdf_cache=None,
    )
    assert len(tpe_parts) >= 2, f"Expected >=2 wing TPE pads, got {over_meta}"
    assert over_meta["max_tpe_collision_mm3"] == 0.0
    for _, pad in tpe_parts:
        cx = abs(float(np.mean(from_manifold(pad).bounds[:, 0])))
        assert cx > 0.24 * 170.0, f"Expected TPE wing pad near lateral grip, got |x|={cx:.1f} mm"
    assert upper_g.volume() > 0.0 and lower_g.volume() > 0.0

    # 2D engineering drawing with WALL callout & exterior leader
    mat = get_injection_material("ABS")
    draw_res = generate_engineering_drawing(
        from_manifold(upper_g),
        out_prefix=tmp_path / "Console_Upper",
        part_name="Console Upper Housing",
        part_number="V11-001",
        material=mat,
        wall_mm=wall_mm,
    )
    assert Path(draw_res["pdf"]).exists()
    assert Path(draw_res["svg"]).exists()
    assert Path(draw_res["dxf"]).exists()
    assert Path(draw_res["preview_png"]).exists()
    svg_txt = Path(draw_res["svg"]).read_text(encoding="utf-8")
    assert "WALL t=" in svg_txt


def main() -> None:
    test_thin_slab_front_orientation_and_localized_spike_guard()
    print("PASS test_thin_slab_front_orientation_and_localized_spike_guard")
    with tempfile.TemporaryDirectory() as td:
        tp = Path(td)
        test_pedestal_ring_stability_and_analytical_closed_step(tp)
        print("PASS test_pedestal_ring_stability_and_analytical_closed_step")
        test_u_arch_crown_split_and_compact_enclosure_mid_split(tp)
        print("PASS test_u_arch_crown_split_and_compact_enclosure_mid_split")
        test_packaging_curved_shell_zero_protrusion_and_eroded_bosses()
        print("PASS test_packaging_curved_shell_zero_protrusion_and_eroded_bosses")
        test_clamshell_pull_axis_2k_wing_grips_and_wall_leader(tp)
        print("PASS test_clamshell_pull_axis_2k_wing_grips_and_wall_leader")


if __name__ == "__main__":
    main()
