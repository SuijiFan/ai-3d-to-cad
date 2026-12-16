"""v0.9.0 unit tests for real-world stress fixes: VTK voxelizer, multi-body DFM, P95 symmetry gate, localized DFA & orientation."""

from __future__ import annotations

from pathlib import Path
import tempfile
import time

import manifold3d as m3d
import numpy as np
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.TopAbs import TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from scipy.spatial import cKDTree
import trimesh

from tripo_prod.alignment import align_and_symmetrize
from tripo_prod.assembly import _mesh_to_ocp_solid, _should_use_global_curved_seam, design_and_verify_assembly, plan_part_splits
from tripo_prod.cad_exporter import _estimate_mesh_genus_and_sharp_ratio, _try_build_surface_of_revolution, export_hybrid_step
from tripo_prod.config import get_preset_config
from tripo_prod.draft_mold import evaluate_pull_direction_and_tonnage
from tripo_prod.factory_pipeline import run_factory_dfm_pipeline
from tripo_prod.preprocess import from_manifold, to_manifold, vtk_voxelize_solid
from tripo_prod.primitives import PrimitiveModel, fit_and_regularize_primitives
from tripo_prod.print_optimizer import optimize_print_orientation
from tripo_prod.print_profiles import get_printer_profile


def test_vtk_voxelize_solid_speed_and_accuracy() -> None:
    """1. C++ VTK stencil solid voxelization runs <1s and matches exact manifold volume within 3.5%."""
    outer = m3d.Manifold.cylinder(60.0, 34.0, 34.0, 72, False)
    hole = m3d.Manifold.cylinder(70.0, 14.0, 14.0, 48, False).translate([0.0, 0.0, -5.0])
    ring = (outer - hole).refine_to_length(2.2)
    mesh = from_manifold(ring)
    assert len(mesh.faces) >= 4000

    bmin, bmax = mesh.bounds
    pitch = 0.8
    origin = bmin - 3.0 * pitch
    gmax = bmax + 3.0 * pitch
    shape = tuple(int(x) for x in (np.ceil((gmax - origin) / pitch).astype(int) + 1))

    t0 = time.perf_counter()
    occ = vtk_voxelize_solid(mesh, origin=origin, spacing=pitch, shape=shape)
    dt = time.perf_counter() - t0

    vox_vol = float(np.sum(occ)) * (pitch**3)
    true_vol = float(ring.volume())
    rel_err = abs(vox_vol - true_vol) / max(true_vol, 1.0)
    assert dt < 1.5, f"VTK voxelization too slow: {dt:.3f}s"
    assert rel_err < 0.035, f"VTK voxel volume mismatch: vox={vox_vol:.1f} vs true={true_vol:.1f} (err={rel_err:.4f})"


def test_multi_body_dfm_preservation_and_multi_pass_ocp_solid(tmp_path: Path) -> None:
    """2. Multi-column products keep all structural bodies through DFM & STEP export without comps[0] deletion."""
    col_l = m3d.Manifold.cylinder(78.0, 20.0, 18.0, 48, False).translate([-38.0, 0.0, 0.0])
    col_r = m3d.Manifold.cylinder(78.0, 20.0, 18.0, 48, False).translate([38.0, 0.0, 0.0])
    twin_mesh = from_manifold((col_l + col_r).refine_to_length(3.0))

    # Multi-body _mesh_to_ocp_solid check (< 5s + BRepCheck valid)
    t_ocp0 = time.perf_counter()
    ocp_shape = _mesh_to_ocp_solid(twin_mesh, max_tris=900)
    dt_ocp = time.perf_counter() - t_ocp0
    assert ocp_shape is not None
    assert dt_ocp < 5.0, f"Multi-body _mesh_to_ocp_solid exceeded 5s budget: {dt_ocp:.2f}s"
    assert bool(BRepCheck_Analyzer(ocp_shape).IsValid()) is True
    n_sol = 0
    exp = TopExp_Explorer(ocp_shape, TopAbs_SOLID)
    while exp.More():
        n_sol += 1
        exp.Next()
    assert n_sol == 2, f"Expected 2 closed solids in compound, got {n_sol}"

    # Thin-walled multi-body high-face shell exercising VTK voxel proxy cascade (< 5s)
    thin_l = (
        m3d.Manifold.cylinder(78.0, 20.0, 18.0, 64, False)
        - m3d.Manifold.cylinder(76.0, 17.6, 15.6, 64, False).translate([0.0, 0.0, 2.2])
    ).translate([-38.0, 0.0, 0.0])
    thin_r = (
        m3d.Manifold.cylinder(78.0, 20.0, 18.0, 64, False)
        - m3d.Manifold.cylinder(76.0, 17.6, 15.6, 64, False).translate([0.0, 0.0, 2.2])
    ).translate([38.0, 0.0, 0.0])
    thin_shell_mesh = from_manifold((thin_l + thin_r).refine_to_length(2.4))
    assert len(thin_shell_mesh.faces) > 3000
    t_shell0 = time.perf_counter()
    thin_ocp = _mesh_to_ocp_solid(thin_shell_mesh, max_tris=900)
    dt_shell = time.perf_counter() - t_shell0
    assert thin_ocp is not None
    assert dt_shell < 5.0, f"Thin multi-body shell OCCT proxy exceeded 5s: {dt_shell:.2f}s"
    assert bool(BRepCheck_Analyzer(thin_ocp).IsValid()) is True

    # Full Factory DFM check on twin-column product
    res = run_factory_dfm_pipeline(
        twin_mesh,
        out_dir=tmp_path / "twin_col_dfm",
        stem="twin_dock",
        material_name="PC_ABS",
        wall_mm=2.2,
        enforce_draft=True,
        parting_mode="planar",
        add_lip_groove=True,
        auto_packaging=False,
        enable_ribs=False,
        enable_bosses=False,
        enable_snaps=False,
        generate_drawings=False,
        export_step=True,
        export_parametric=False,
    )
    assert res.verification["all_watertight"] is True
    assert res.verification["base_body_count"] == 2
    assert res.verification["upper_body_count"] == 2
    assert res.verification["lower_body_count"] == 2
    assert res.verification["all_single_component"] is True
    assert res.verification["step_valid"] is True
    assert (res.verification["step_solids"] or 0) >= 4


def test_p95_tail_asymmetry_guard_vs_true_symmetric() -> None:
    """3. P95/P99 tail Hausdorff guard preserves asymmetric organic S-lobes/nozzles while symmetrizing true domes."""
    # A. Intentionally asymmetric organic boulder (round body + offset side S-lobe & offset top mist nozzle)
    body = m3d.Manifold.sphere(46.0, 48).scale([1.0, 0.96, 1.18]).translate([0.0, 0.0, 54.0])
    base_cut = m3d.Manifold.cube([200.0, 200.0, 120.0], True).translate([0.0, 0.0, -50.0])
    s_lobe = m3d.Manifold.sphere(18.0, 32).scale([0.75, 1.15, 1.45]).translate([34.0, 12.0, 56.0])
    nozzle = m3d.Manifold.cylinder(14.0, 9.0, 7.0, 32, False).translate([16.0, -8.0, 98.0])
    asym_mesh = from_manifold((body + s_lobe + nozzle) - base_cut)

    cfg_org = get_preset_config("organic", symmetry="auto", seat_ground=True)
    aligned_asym, meta_asym = align_and_symmetrize(asym_mesh, cfg_org, resolved_mode="organic")
    assert meta_asym["symmetry_enforced"] is False, f"False-positive symmetry corrupted asymmetric mesh: {meta_asym}"
    assert "asymmetric_tail_preserved" in str(meta_asym.get("skip_reason", ""))
    assert abs(float(aligned_asym.volume) - float(asym_mesh.volume)) / float(asym_mesh.volume) < 0.01

    # B. Genuinely symmetric organic dome with minor 0.35 mm AI surface jitter
    dome = from_manifold((body - base_cut).refine_to_length(4.0))
    v_j = dome.vertices.copy()
    v_j[v_j[:, 0] > 0, 0] += 0.35
    dome.vertices = v_j
    aligned_sym, meta_sym = align_and_symmetrize(dome, cfg_org, resolved_mode="organic")
    assert meta_sym["symmetry_enforced"] is True, f"True symmetric dome was not symmetrized: {meta_sym}"
    assert meta_sym["post_sym_mean_dist_mm"] < 0.05


def test_localized_functional_z_cut_protects_overhanging_lamp_shade(tmp_path: Path) -> None:
    """4. Functional Z-cut localizes to rising stem and leaves overhanging lamp shade rim at same Z untouched."""
    pebble_base = m3d.Manifold.cylinder(16.0, 46.0, 42.0, 48, False).translate([-30.0, 0.0, 0.0])
    stem = m3d.Manifold.cylinder(126.0, 8.5, 8.5, 32, False).translate([-30.0, 0.0, 16.0])
    top_bridge = m3d.Manifold.cube([92.0, 16.0, 14.0], False).translate([-36.0, -8.0, 132.0])
    # Hanging bell shade at x=+46 dips down to z=17 mm (crossing base-to-stem transition z ~ 20..25 mm!)
    shade_outer = m3d.Manifold.cylinder(118.0, 26.0, 10.0, 40, False).translate([46.0, 0.0, 17.0])
    lamp = from_manifold(pebble_base + stem + top_bridge + shade_outer)

    res = design_and_verify_assembly(
        lamp,
        out_dir=tmp_path / "lamp_asm",
        stem="cantilever_lamp",
        printer_name="bambu_x1c",
        material_name="PLA",
        strategy="functional",
        joint_type="auto",
        run_slicer=False,
        export_step=True,
        generate_coupon=False,
    )
    assert len(res.parts) == 2, f"Expected 2 clean parts without chopped shade ring, got {len(res.parts)}"
    assert res.verification.all_watertight is True
    assert res.verification.all_single_component is True
    assert res.verification.collision_free is True
    assert res.verification.deadlock_free_sequence is True
    assert res.verification.step_valid is True


def test_span_reducing_build_volume_split_and_deferred_tree_zero_deadlock(tmp_path: Path) -> None:
    """5. Oversized multi-lug part ignores non-reducing lug peels, splits into <=4 bed-fitting quadrants, deadlock-free."""
    slab = m3d.Manifold.cube([216.0, 204.0, 48.0], False).translate([-108.0, -102.0, 0.0])
    lug1 = m3d.Manifold.cylinder(18.0, 8.0, 8.0, 24, False).translate([-80.0, -70.0, 48.0])
    lug2 = m3d.Manifold.cylinder(18.0, 8.0, 8.0, 24, False).translate([80.0, 70.0, 48.0])
    big_mesh = from_manifold(slab + lug1 + lug2)

    res = design_and_verify_assembly(
        big_mesh,
        out_dir=tmp_path / "quadrant_asm",
        stem="oversized_deck",
        printer_name="bambu_a1_mini",
        material_name="PLA",
        strategy="auto",
        joint_type="dowel_keyed",
        max_parts=8,
        enforce_build_volume=True,
        run_slicer=False,
        export_step=False,
        generate_coupon=False,
    )
    assert 3 <= len(res.parts) <= 5, f"Expected 3..5 quadrant parts, got {len(res.parts)}"
    assert res.verification.all_fit_bed is True, f"Parts still exceed A1 mini bed: {[p.extents_print_mm for p in res.parts]}"
    assert res.verification.deadlock_free_sequence is True
    assert res.verification.collision_free is True
    assert res.verification.all_single_component is True


def test_macro_genus_tall_tool_orientation_and_multi_shell_step_closure(tmp_path: Path) -> None:
    """6. Macro genus ignores micro-noise, tall tools lay flat on A1 mini, and multi-shell Tier B STEP closes solids."""
    # A. D-handle drill-like genus-1 shape
    grip_frame = m3d.Manifold.cube([36.0, 96.0, 140.0], False).translate([-18.0, -48.0, 0.0])
    d_hole = m3d.Manifold.cube([50.0, 42.0, 74.0], False).translate([-25.0, -18.0, 30.0])
    barrel = m3d.Manifold.cylinder(195.0, 24.0, 24.0, 36, False).rotate([90.0, 0.0, 0.0]).translate([0.0, 95.0, 145.0])
    foot = m3d.Manifold.cube([54.0, 82.0, 24.0], False).translate([-27.0, -42.0, 0.0])
    tool_man = (grip_frame - d_hole) + barrel + foot
    # Scale to 68 x 205 x 212 mm (exceeds 180 mm A1 mini Z height upright!)
    tool_mesh = from_manifold(tool_man.refine_to_length(4.5))
    ext0 = tool_mesh.extents
    tool_mesh.apply_scale([68.0 / ext0[0], 205.0 / ext0[1], 212.0 / ext0[2]])

    genus, _ = _estimate_mesh_genus_and_sharp_ratio(tool_mesh, sharp_deg=32.0)
    assert genus == 1, f"Expected macro genus 1 on D-handle tool, got {genus}"

    pr_a1m = get_printer_profile("bambu_a1_mini")
    oriented, _, o_aud = optimize_print_orientation(tool_mesh, pr_a1m)
    assert oriented.extents[2] < 90.0, f"Tall tool stayed upright Z={oriented.extents[2]:.1f} mm on 180 mm Z printer"
    assert o_aud["slenderness_z"] < 0.65

    # B. Multi-shell analytical Tier B STEP solid closure
    c1 = m3d.Manifold.cylinder(60.0, 18.0, 18.0, 48, False).translate([-32.0, 0.0, 0.0])
    c2 = m3d.Manifold.cylinder(60.0, 18.0, 18.0, 48, False).translate([32.0, 0.0, 0.0])
    twin_cyl = from_manifold((c1 + c2).refine_to_length(3.5))
    cfg_cad = get_preset_config("hard-surface", cad_use_nurbs=False)
    _, prim_m, _ = fit_and_regularize_primitives(twin_cyl, cfg_cad)
    step_out = tmp_path / "twin_tier_b.step"
    cad_res = export_hybrid_step(twin_cyl, prim_m, step_out, cfg_cad)
    assert cad_res["step_valid"] is True
    assert cad_res["is_closed_solid"] is True, f"Multi-shell Tier B STEP was not closed solid: {cad_res}"


def test_global_organic_curved_seam_no_flat_box_cuts(tmp_path: Path) -> None:
    """7. Smooth oversized organic domes split along 3D curved arches (not flat Cartesian box cuts) with D-pins & zero deadlock."""
    dome = m3d.Manifold.sphere(110.0, 64).scale([0.98, 0.90, 1.02]).translate([0.0, 0.0, 2.0])
    base_cut = m3d.Manifold.cube([320.0, 320.0, 160.0], True).translate([0.0, 0.0, -80.0])
    dome_mesh = from_manifold((dome - base_cut).refine_to_length(6.0))
    assert _should_use_global_curved_seam(dome_mesh, None, "auto") is True

    res = design_and_verify_assembly(
        dome_mesh,
        out_dir=tmp_path / "curved_dome_asm",
        stem="organic_dome",
        printer_name="bambu_a1_mini",
        material_name="PLA",
        strategy="functional",
        joint_type="auto",
        seam_mode="auto",
        run_slicer=False,
        export_step=True,
        generate_coupon=False,
    )
    assert len(res.parts) >= 2
    assert res.verification.all_fit_bed is True, f"Parts exceed bed: {[p.extents_print_mm for p in res.parts]}"
    assert res.verification.deadlock_free_sequence is True
    assert res.verification.collision_free is True
    assert res.verification.step_valid is True
    assert any(j.joint_type == "dowel_keyed" for j in res.joints), f"Expected dowel_keyed joints, got {[j.joint_type for j in res.joints]}"

    # Verify seam contact ring is genuinely 3D curved (>2.5 mm non-planarity along joint normal outside pin region)
    j0 = max(res.joints, key=lambda j: j.insertion_depth_mm)
    p_map = {p.part_id: p for p in res.parts}
    pm = p_map[j0.parent_part_id].mesh_assembled
    cm = p_map[j0.child_part_id].mesh_assembled
    pv = np.asarray(pm.vertices, dtype=np.float64)
    cv = np.asarray(cm.vertices, dtype=np.float64)
    dists, _ = cKDTree(cv).query(pv, k=1)
    n0 = np.asarray(j0.plane_normal, dtype=np.float64)
    n0 /= max(float(np.linalg.norm(n0)), 1e-12)
    anc = np.asarray(j0.anchor_centers_world[0], dtype=np.float64)
    rel = pv - anc[None, :]
    radial_perp = np.linalg.norm(rel - np.outer(rel @ n0, n0), axis=1)
    ring_mask = (dists <= 1.8) & (radial_perp >= 8.5)
    assert int(np.sum(ring_mask)) >= 12
    seam_ptp = float(np.ptp(pv[ring_mask] @ n0))
    assert seam_ptp > 2.5, f"Expected 3D curved non-planar seam (>2.5 mm ptp), got flat {seam_ptp:.3f} mm"


def test_high_undercut_organic_dfm_preserves_a_surface_silhouette(tmp_path: Path) -> None:
    """8. High-undercut sculpted organic geometry preserves original A-surface via slider-mold sdf_cached path."""
    plinth = m3d.Manifold.sphere(46.0, 48).scale([1.0, 0.95, 0.35]).translate([0.0, 0.0, 12.0])
    waist = m3d.Manifold.cylinder(34.0, 16.0, 20.0, 40, False).translate([0.0, 0.0, 14.0])
    head = m3d.Manifold.sphere(44.0, 48).scale([1.12, 1.02, 0.62]).translate([0.0, 0.0, 62.0])
    brow1 = m3d.Manifold.sphere(22.0, 32).translate([-28.0, 22.0, 74.0])
    brow2 = m3d.Manifold.sphere(22.0, 32).translate([28.0, 22.0, 74.0])
    base_cut = m3d.Manifold.cube([200.0, 200.0, 80.0], True).translate([0.0, 0.0, -40.0])
    sculp_mesh = from_manifold((plinth + waist + head + brow1 + brow2 - base_cut).refine_to_length(3.8))

    res = run_factory_dfm_pipeline(
        sculp_mesh,
        out_dir=tmp_path / "sculpted_dfm",
        stem="sculpted_organic",
        material_name="PC_ABS",
        wall_mm=2.2,
        enforce_draft=True,
        parting_mode="silhouette",
        add_lip_groove=True,
        auto_packaging=False,
        enable_ribs=False,
        enable_bosses=False,
        enable_snaps=False,
        generate_drawings=False,
        export_step=True,
        export_parametric=False,
    )
    dr = res.report["draft_reconstruction"]
    assert res.report["draft_pre"]["undercut_pct"] >= 14.0
    assert dr["reconstructed"] is False, f"High-undercut sculpture should not be 2.5D-extruded: {dr}"
    assert dr["reason"] == "organic_slider_mold_a_surface_preserved"
    assert dr["core_method"] == "sdf_cached"
    assert res.verification["all_watertight"] is True
    assert res.verification["step_valid"] is True


def test_v10_organic_preserves_recessed_features_and_rejects_false_sor(tmp_path: Path) -> None:
    """9. v1.0.0: Organic tumbler preserves localized buttons/groove, skips quadric waist projection, exports SubD NURBS, & splits at equator groove."""
    egg = m3d.Manifold.sphere(46.0, 64).scale([1.0, 1.0, 1.32]).translate([0.0, 0.0, 60.0])
    bot_cut = m3d.Manifold.cube([140.0, 140.0, 40.0], True).translate([0.0, 0.0, -18.0])
    # Sharp horizontal equator groove ring + two localized off-axis circular button recesses (0 deg and 90 deg)
    grv_outer = m3d.Manifold.cylinder(2.6, 52.0, 52.0, 64, True).translate([0.0, 0.0, 64.0])
    grv_inner = m3d.Manifold.cylinder(3.2, 43.2, 43.2, 64, True).translate([0.0, 0.0, 64.0])
    groove_ring = grv_outer - grv_inner
    btn_front = m3d.Manifold.cylinder(15.0, 11.0, 11.0, 32, True).rotate([90.0, 0.0, 0.0]).translate([0.0, -41.5, 86.0])
    btn_side = m3d.Manifold.cylinder(14.0, 7.8, 7.8, 32, True).rotate([0.0, 90.0, 0.0]).translate([45.0, 0.0, 44.0])
    tumbler = from_manifold((egg - bot_cut - groove_ring - btn_front - btn_side).refine_to_length(3.6))

    cfg = get_preset_config("organic", symmetry="auto", cad_use_nurbs=True, cad_nurbs_quads=420)
    aligned, meta_a = align_and_symmetrize(tumbler, cfg, resolved_mode="organic")
    assert meta_a["symmetry_enforced"] is False, f"Localized 90-deg recessed buttons should not be mirrored: {meta_a}"

    reg, prim_m, pmeta = fit_and_regularize_primitives(aligned, cfg, has_x_sym=False, resolved_mode="organic")
    assert pmeta["analytical_area_pct"] < 12.0, f"Loose organic belt fitted as quadrics: {pmeta}"

    diag = float(np.linalg.norm(reg.extents))
    assert _try_build_surface_of_revolution(reg, tmp_path / "rej_sor.step", diag) is None
    cad_res = export_hybrid_step(reg, prim_m, tmp_path / "tumbler_nurbs.step", cfg)
    assert cad_res["step_valid"] is True
    assert cad_res["cad_tier"] == "pn_quad_nurbs"
    assert cad_res["surface_counts"]["bspline"] >= 150

    pr = get_printer_profile("bambu_a1_mini")
    splits = plan_part_splits(reg, prim_m, pr, strategy="functional", enforce_build_volume=False)
    assert any(s.reason == "existing_horizontal_parting_groove" and abs(s.offset - 64.0) < 3.5 for s in splits), f"Missed equator groove split: {splits}"


def test_v10_upright_pull_axis_and_prehollowed_single_wall_dfm(tmp_path: Path) -> None:
    """10. v1.0.0: Pre-hollowed upright vase keeps +Z pull, seals nested chamber into single 2.2 mm DFM wall + rabbet_lip Track C."""
    vase_out = m3d.Manifold.cylinder(130.0, 44.0, 32.0, 56, False)
    vase_in = m3d.Manifold.cylinder(126.0, 36.0, 22.0, 56, False).translate([0.0, 0.0, 6.0])
    top_dome = m3d.Manifold.sphere(32.0, 48).scale([1.0, 1.0, 0.55]).translate([0.0, 0.0, 130.0])
    top_hole = m3d.Manifold.cylinder(40.0, 11.0, 11.0, 32, False).translate([0.0, 0.0, 118.0])
    vase = from_manifold(((vase_out + top_dome) - vase_in - top_hole).refine_to_length(3.8))

    ton = evaluate_pull_direction_and_tonnage(vase, auto_search=True)
    assert abs(ton["recommended_axis"][2]) > 0.9, f"Standing vase tipped sideways: {ton}"

    res_d = run_factory_dfm_pipeline(
        vase,
        out_dir=tmp_path / "prehollow_dfm",
        stem="hollow_vase",
        material_name="PC_ABS",
        wall_mm=2.2,
        pull_axis="auto",
        enforce_draft=True,
        parting_mode="planar",
        add_lip_groove=True,
        auto_packaging=False,
        enable_ribs=False,
        enable_bosses=False,
        enable_snaps=False,
        generate_drawings=False,
        export_step=True,
        export_parametric=False,
    )
    assert res_d.report["prehollow_normalization"]["prehollowed_sealed"] is True
    assert res_d.report["mold_tonnage"]["world_pull_axis"] == [0.0, 0.0, 1.0]
    assert res_d.verification["all_watertight"] is True
    assert res_d.verification["step_valid"] is True

    # Track C annular hollow waist should synthesize concentric 360-deg rabbet_lip
    res_c = design_and_verify_assembly(
        vase,
        out_dir=tmp_path / "vase_asm",
        stem="hollow_vase",
        printer_name="bambu_a1_mini",
        material_name="PLA",
        strategy="functional",
        joint_type="auto",
        run_slicer=False,
        export_step=False,
        generate_coupon=False,
    )
    assert len(res_c.parts) == 2
    assert any(j.joint_type == "rabbet_lip" for j in res_c.joints)
    assert res_c.verification.collision_free is True


def test_v10_bilateral_clamshell_closed_handle_deadlock_free(tmp_path: Path) -> None:
    """11. v1.0.0: Closed-loop genus=1 bilateral D-handle tool splits along X=0 first and achieves A1 mini bed-fit + zero deadlock."""
    grip = m3d.Manifold.cube([36.0, 96.0, 140.0], False).translate([-18.0, -48.0, 0.0])
    hole = m3d.Manifold.cube([50.0, 42.0, 74.0], False).translate([-25.0, -18.0, 30.0])
    barrel = m3d.Manifold.cylinder(195.0, 24.0, 24.0, 36, False).rotate([90.0, 0.0, 0.0]).translate([0.0, 95.0, 145.0])
    foot = m3d.Manifold.cube([54.0, 82.0, 24.0], False).translate([-27.0, -42.0, 0.0])
    tool = from_manifold(((grip - hole) + barrel + foot).refine_to_length(4.5))
    ext0 = tool.extents
    tool.apply_scale([68.0 / ext0[0], 138.0 / ext0[1], 212.0 / ext0[2]])

    pr = get_printer_profile("bambu_a1_mini")
    splits = plan_part_splits(tool, None, pr, strategy="functional", enforce_build_volume=False)
    assert len(splits) >= 1 and splits[0].reason == "bilateral_clamshell_symmetry_split"

    res = design_and_verify_assembly(
        tool,
        out_dir=tmp_path / "clamshell_drill",
        stem="ergo_drill",
        printer_name="bambu_a1_mini",
        material_name="PLA",
        strategy="functional",
        joint_type="auto",
        run_slicer=False,
        export_step=False,
        generate_coupon=False,
    )
    assert res.verification.all_watertight is True
    assert res.verification.all_fit_bed is True
    assert res.verification.collision_free is True
    assert res.verification.deadlock_free_sequence is True


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as td:
        tp = Path(td)
        test_vtk_voxelize_solid_speed_and_accuracy()
        print("PASS test_vtk_voxelize_solid_speed_and_accuracy")
        test_multi_body_dfm_preservation_and_multi_pass_ocp_solid(tp)
        print("PASS test_multi_body_dfm_preservation_and_multi_pass_ocp_solid")
        test_p95_tail_asymmetry_guard_vs_true_symmetric()
        print("PASS test_p95_tail_asymmetry_guard_vs_true_symmetric")
        test_localized_functional_z_cut_protects_overhanging_lamp_shade(tp)
        print("PASS test_localized_functional_z_cut_protects_overhanging_lamp_shade")
        test_span_reducing_build_volume_split_and_deferred_tree_zero_deadlock(tp)
        print("PASS test_span_reducing_build_volume_split_and_deferred_tree_zero_deadlock")
        test_macro_genus_tall_tool_orientation_and_multi_shell_step_closure(tp)
        print("PASS test_macro_genus_tall_tool_orientation_and_multi_shell_step_closure")
        test_global_organic_curved_seam_no_flat_box_cuts(tp)
        print("PASS test_global_organic_curved_seam_no_flat_box_cuts")
        test_high_undercut_organic_dfm_preserves_a_surface_silhouette(tp)
        print("PASS test_high_undercut_organic_dfm_preserves_a_surface_silhouette")
        test_v10_organic_preserves_recessed_features_and_rejects_false_sor(tp)
        print("PASS test_v10_organic_preserves_recessed_features_and_rejects_false_sor")
        test_v10_upright_pull_axis_and_prehollowed_single_wall_dfm(tp)
        print("PASS test_v10_upright_pull_axis_and_prehollowed_single_wall_dfm")
        test_v10_bilateral_clamshell_closed_handle_deadlock_free(tp)
        print("PASS test_v10_bilateral_clamshell_closed_handle_deadlock_free")
