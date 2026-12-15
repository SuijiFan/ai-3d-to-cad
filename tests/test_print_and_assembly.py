"""Unit tests for v0.3 3D-printing optimizer, Bambu Studio CLI slicing, & DFA assembly joinery."""

from __future__ import annotations

from pathlib import Path
import tempfile

import manifold3d as m3d
import numpy as np
import trimesh

from tripo_prod.assembly import (
    SplitPlane,
    design_and_verify_assembly,
    split_solid_cleanly,
    synthesize_joint,
)
from tripo_prod.preprocess import from_manifold
from tripo_prod.print_optimizer import (
    add_drain_and_vent_holes,
    audit_structural_printability,
    generate_tolerance_coupon,
    optimize_for_3d_printing,
    optimize_print_orientation,
    slice_with_bambu_studio,
)
from tripo_prod.print_profiles import (
    check_hardware_material_compatibility,
    get_material_profile,
    get_printer_profile,
    resolve_filament_json_for_printer,
)


def test_orientation_flips_inverted_t():
    printer = get_printer_profile("bambu_x1c")
    stem = m3d.Manifold.cube([18.0, 18.0, 32.0], False).translate([-9.0, -9.0, 0.0])
    flange = m3d.Manifold.cube([90.0, 42.0, 10.0], False).translate([-45.0, -21.0, 32.0])
    inv_t = from_manifold(stem + flange)

    oriented, T, audit = optimize_print_orientation(inv_t, printer)
    assert audit["fits_bed"] is True
    assert audit["after_overhang_pct"] < 1.0
    assert audit["before_overhang_pct"] > 20.0
    assert audit["support_volume_reduction_pct"] > 95.0
    assert audit["standing_stable"] is True
    assert oriented.extents[2] < 45.0


def test_all_four_joint_types():
    printer = get_printer_profile("bambu_x1c")

    # 1. dowel_keyed
    box1 = m3d.Manifold.cube([60.0, 40.0, 50.0], False).translate([-30.0, -20.0, 0.0])
    pos1, neg1 = split_solid_cleanly(box1, np.array([0.0, 0.0, 1.0]), 25.0)
    p1, c1, jr1 = synthesize_joint(neg1[0], pos1[0], np.array([0.0, 0.0, 1.0]), 25.0, "dowel_keyed", printer)
    assert len(p1.decompose()) == 1 and len(c1.decompose()) == 1
    assert float((p1 ^ c1).volume()) < 1e-2
    assert jr1.sweep_pass is True

    # 2. dovetail
    p2, c2, jr2 = synthesize_joint(neg1[0], pos1[0], np.array([0.0, 0.0, 1.0]), 25.0, "dovetail", printer)
    assert len(p2.decompose()) == 1 and len(c2.decompose()) == 1
    assert float((p2 ^ c2).volume()) < 1e-2
    assert jr2.sweep_pass is True, f"dovetail sweep failed: ov={jr2.sweep_max_overlap_mm3}"

    # 3. rabbet_lip on 3.0 mm hollow annulus
    outer_cyl = m3d.Manifold.cylinder(60.0, 26.0, 26.0, 48, False)
    inner_cyl = m3d.Manifold.cylinder(62.0, 23.0, 23.0, 48, False).translate([0.0, 0.0, -1.0])
    tube = outer_cyl - inner_cyl
    pos3, neg3 = split_solid_cleanly(tube, np.array([0.0, 0.0, 1.0]), 30.0)
    p3, c3, jr3 = synthesize_joint(neg3[0], pos3[0], np.array([0.0, 0.0, 1.0]), 30.0, "rabbet_lip", printer)
    assert jr3.joint_type == "rabbet_lip"
    assert len(p3.decompose()) == 1 and len(c3.decompose()) == 1
    assert float((p3 ^ c3).volume()) < 1e-2
    assert jr3.sweep_pass is True

    # 4. screw_boss
    box4 = m3d.Manifold.cube([80.0, 50.0, 40.0], False).translate([-40.0, -25.0, 0.0])
    pos4, neg4 = split_solid_cleanly(box4, np.array([0.0, 0.0, 1.0]), 24.0)
    p4, c4, jr4 = synthesize_joint(neg4[0], pos4[0], np.array([0.0, 0.0, 1.0]), 24.0, "screw_boss", printer)
    assert jr4.joint_type == "screw_boss"
    assert len(p4.decompose()) == 1 and len(c4.decompose()) == 1
    assert float((p4 ^ c4).volume()) < 1e-2
    assert jr4.sweep_pass is True


def test_sliver_remerge_and_drain_holes():
    # C-shape with a tiny bump extending 2 mm above cut plane z=20 -> must merge back to prevent fragile shard
    main_blk = m3d.Manifold.cube([50.0, 20.0, 20.0], False)
    tall_leg = m3d.Manifold.cube([15.0, 20.0, 35.0], False)
    tiny_ear = m3d.Manifold.cube([6.0, 6.0, 22.0], False).translate([42.0, 7.0, 0.0])
    c_shape = main_blk + tall_leg + tiny_ear
    pos, neg = split_solid_cleanly(c_shape, np.array([0.0, 0.0, 1.0]), 20.0)
    assert len(pos) == 1 and len(neg) == 1

    # Test drain & vent hole punching on closed hollow cube
    hollow = m3d.Manifold.cube([40.0, 40.0, 40.0], False) - m3d.Manifold.cube([34.0, 34.0, 34.0], False).translate([3.0, 3.0, 3.0])
    dr_mesh, dr_meta = add_drain_and_vent_holes(from_manifold(hollow), wall_mm=3.0, hole_diam_mm=4.5)
    assert dr_meta["holes_added"] == 2
    assert dr_mesh.is_watertight


def test_tolerance_coupon_step_and_bambu_slice(tmp_path: Path):
    c_meta = generate_tolerance_coupon(tmp_path / "coupon.stl", base_clearance_mm=0.20)
    assert c_meta["watertight"] is True
    assert c_meta["components"] == 2

    # Stepped housing split -> screw_boss + multi-solid STEP + real X1C slicing
    base = m3d.Manifold.cube([70.0, 50.0, 26.0], False).translate([-35.0, -25.0, 0.0])
    cap = m3d.Manifold.cylinder(14.0, 16.0, 16.0, 36, False).translate([0.0, 0.0, 26.0])
    mesh = from_manifold(base + cap)

    res = design_and_verify_assembly(
        mesh,
        out_dir=tmp_path / "asm",
        stem="unit_housing",
        printer_name="bambu_x1c",
        material_name="PLA",
        manual_splits=[SplitPlane(normal=np.array([0.0, 0.0, 1.0]), offset=18.0, reason="manual_test", joint_type="screw_boss")],
        run_slicer=True,
        export_step=True,
        generate_coupon=True,
    )
    assert len(res.parts) == 2
    assert res.verification.all_watertight is True
    assert res.verification.all_single_component is True
    assert res.verification.collision_free is True
    assert res.verification.all_sweeps_pass is True
    assert res.verification.all_fit_bed is True
    assert res.verification.step_valid is True
    assert (res.verification.step_solids or 0) >= 2
    assert res.slicer_audit.get("slice_ok") is True, f"slicer failed: {res.slicer_audit}"
    assert res.slicer_audit.get("gcode_bytes_total", 0) > 10000
    assert res.slicer_audit.get("outside_bed") is False
    assert res.slicer_audit.get("estimated_filament_g", 0.0) > 0.0
    assert Path(res.files["assembly_qa_png"]).exists()


def test_orientation_transform_exactness_and_slender_fracture_guard(tmp_path: Path):
    pr_x1c = get_printer_profile("bambu_x1c")
    pr_a1m = get_printer_profile("bambu_a1_mini")

    # 1. Exact T_full match on non-zero Z input
    box = trimesh.creation.box((30.0, 40.0, 80.0))
    box.apply_translation([10.0, -5.0, 25.0])
    m_out, T_full, _ = optimize_print_orientation(box, pr_x1c)
    box_tf = box.copy()
    box_tf.apply_transform(T_full)
    assert float(np.max(np.abs(m_out.bounds - box_tf.bounds))) < 1e-4

    # 2. Slender upright wand with 4.4 mm thin neck must tilt/lay flat to resist Z-layer fracture
    base = m3d.Manifold.cylinder(6.0, 12.0, 12.0, 32, False)
    neck = m3d.Manifold.cylinder(110.0, 2.2, 2.2, 24, False).translate([0.0, 0.0, 6.0])
    head = m3d.Manifold.sphere(9.0, 24).translate([0.0, 0.0, 116.0])
    wand = from_manifold(base + neck + head)
    wand_opt, _, w_aud = optimize_print_orientation(wand, pr_x1c)
    assert wand_opt.extents[2] < 95.0, f"Slender wand stayed upright Z={wand_opt.extents[2]:.1f}"
    assert w_aud["slenderness_z"] < 1.5
    assert w_aud["support_volume_reduction_pct"] > 50.0
    assert w_aud["after_overhang_pct"] < 25.0

    # Structural printability audit detects thin neck risk when evaluated upright
    st_up = audit_structural_printability(wand, pr_x1c, wall_loops=2)
    assert st_up["z_delamination_risk"] == "high"
    assert st_up["recommended_wall_loops"] >= 4
    assert st_up["min_neck_diameter_mm"] < 7.0

    # 3. Single deduplicated paired drain + vent hole punch when shelling with drain_hole_mm
    cube = from_manifold(m3d.Manifold.cube([44.0, 44.0, 44.0], False))
    rep_dr = optimize_for_3d_printing(
        cube,
        out_dir=tmp_path / "drain_dedup",
        stem="cube_drain",
        printer_name="bambu_x1c",
        material_name="PLA",
        shell_wall_mm=3.0,
        open_bottom=False,
        drain_hole_mm=4.5,
        generate_coupon=False,
        run_slicer=False,
    )
    assert rep_dr["drain_holes"]["holes_added"] == 2
    stl_dr = trimesh.load(rep_dr["stl_path"], force="mesh", process=True)
    assert stl_dr.is_watertight
    assert stl_dr.body_count == 1

    # 4. Hardware-material compatibility guard + A1 mini native @BBL A1M filament slicing
    pla = get_material_profile("PLA")
    abs_m = get_material_profile("ABS")
    pps_cf = get_material_profile("PPS_CF")
    assert check_hardware_material_compatibility(pr_a1m, abs_m)[0] is False
    assert check_hardware_material_compatibility(pr_x1c, pps_cf)[0] is False
    assert resolve_filament_json_for_printer(pr_a1m, pla).name == "Bambu PLA Basic @BBL A1M.json"

    small_stl = tmp_path / "a1m_cube.stl"
    from_manifold(m3d.Manifold.cube([20.0, 20.0, 20.0], False)).export(str(small_stl))
    bad_slice = slice_with_bambu_studio([small_stl], tmp_path / "bad.gcode.3mf", pr_a1m, abs_m)
    assert bad_slice["slice_ok"] is False
    assert "incompatible_hardware_material" in bad_slice["reason"]

    ok_slice = slice_with_bambu_studio([small_stl], tmp_path / "good_a1m.gcode.3mf", pr_a1m, pla)
    assert ok_slice["slice_ok"] is True, f"A1M slice failed: {ok_slice}"
    assert ok_slice["outside_bed"] is False


def test_thin_wall_blind_joint_no_cosmetic_pierce():
    printer = get_printer_profile("bambu_x1c")
    # Case A: 2.8 mm ultra-thin floor -> blind guard keeps >= 0.85 mm skin, preventing exterior pierce
    parent_thin = m3d.Manifold.cube([50.0, 30.0, 2.8], False).translate([-25.0, -15.0, 0.0])
    child_post = m3d.Manifold.cube([24.0, 20.0, 20.0], False).translate([-12.0, -10.0, 2.8])
    p_a, c_a, j_a = synthesize_joint(
        parent_thin,
        child_post,
        np.array([0.0, 0.0, 1.0]),
        2.8,
        "dowel_keyed",
        printer,
    )
    pa_mesh = from_manifold(p_a)
    assert pa_mesh.is_watertight
    assert len(p_a.decompose()) == 1 and len(c_a.decompose()) == 1
    assert float((p_a ^ c_a).volume()) < 1e-2
    assert j_a.sweep_pass is True
    sec_bot = pa_mesh.section(plane_origin=[0.0, 0.0, 0.2], plane_normal=[0.0, 0.0, 1.0])
    polys_bot = list(sec_bot.to_2D()[0].polygons_full)
    assert len(polys_bot) == 1 and len(polys_bot[0].interiors) == 0

    # Case B: 3.8 mm floor -> dowel clamps <= (3.8 - 0.35 - 0.85 = 2.60 mm) without piercing bottom z=0.2
    parent_38 = m3d.Manifold.cube([50.0, 30.0, 3.8], False).translate([-25.0, -15.0, 0.0])
    child_38 = m3d.Manifold.cube([24.0, 20.0, 20.0], False).translate([-12.0, -10.0, 3.8])
    p_b, c_b, j_b = synthesize_joint(
        parent_38,
        child_38,
        np.array([0.0, 0.0, 1.0]),
        3.8,
        "dowel_keyed",
        printer,
    )
    pb_mesh = from_manifold(p_b)
    assert pb_mesh.is_watertight
    assert j_b.joint_type == "dowel_keyed"
    assert 1.8 <= j_b.insertion_depth_mm <= 2.65
    assert j_b.sweep_pass is True
    sec_b = pb_mesh.section(plane_origin=[0.0, 0.0, 0.25], plane_normal=[0.0, 0.0, 1.0])
    polys_b = list(sec_b.to_2D()[0].polygons_full)
    assert len(polys_b) == 1 and len(polys_b[0].interiors) == 0


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as td:
        tp = Path(td)
        test_orientation_flips_inverted_t()
        print("PASS test_orientation_flips_inverted_t")
        test_all_four_joint_types()
        print("PASS test_all_four_joint_types")
        test_sliver_remerge_and_drain_holes()
        print("PASS test_sliver_remerge_and_drain_holes")
        test_tolerance_coupon_step_and_bambu_slice(tp)
        print("PASS test_tolerance_coupon_step_and_bambu_slice")
        test_orientation_transform_exactness_and_slender_fracture_guard(tp)
        print("PASS test_orientation_transform_exactness_and_slender_fracture_guard")
        test_thin_wall_blind_joint_no_cosmetic_pierce()
        print("PASS test_thin_wall_blind_joint_no_cosmetic_pierce")
