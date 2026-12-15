"""Unit tests for v0.7.0 High-Complexity 3D Product Engine upgrades."""

from __future__ import annotations

from pathlib import Path
import subprocess
import sys
import tempfile

import manifold3d as m3d
import numpy as np
import trimesh

from tripo_prod.assembly import (
    design_and_verify_assembly,
    detect_localized_branch_splits,
    plan_assembly_sequence,
    split_solid_localized,
)
from tripo_prod.cad_exporter import (
    _compute_shared_bezier_control_nets,
    _estimate_mesh_genus_and_sharp_ratio,
    export_hybrid_step,
)
from tripo_prod.config import get_preset_config
from tripo_prod.denoising import denoise_parts_seam_locked
from tripo_prod.draft_mold import reconstruct_drafted_solid
from tripo_prod.engineering import (
    _python_sdf_shell_fallback,
    prune_trapped_internal_cavities,
)
from tripo_prod.injection_dfm import build_inner_clip_manifold
from tripo_prod.parting_line import (
    apply_parting_lip_groove,
    apply_reveal_groove,
    extract_parting_surface,
    split_along_parting_surface,
)
from tripo_prod.preprocess import from_manifold, to_manifold
from tripo_prod.primitives import fit_and_regularize_primitives


def _make_quad_arm_drone_frame() -> trimesh.Trimesh:
    """Create a 220 mm X-cross quad-arm drone frame that overflows a 180 mm print bed."""
    hub = m3d.Manifold.cylinder(18.0, 26.0, 26.0, 48, True).translate([0.0, 0.0, 9.0])
    arm_x = m3d.Manifold.cube([220.0, 14.0, 12.0], True).translate([0.0, 0.0, 9.0])
    arm_y = m3d.Manifold.cube([14.0, 220.0, 12.0], True).translate([0.0, 0.0, 9.0])
    pod_px = m3d.Manifold.cylinder(18.0, 14.0, 14.0, 32, True).translate([106.0, 0.0, 9.0])
    pod_nx = m3d.Manifold.cylinder(18.0, 14.0, 14.0, 32, True).translate([-106.0, 0.0, 9.0])
    pod_py = m3d.Manifold.cylinder(18.0, 14.0, 14.0, 32, True).translate([0.0, 106.0, 9.0])
    pod_ny = m3d.Manifold.cylinder(18.0, 14.0, 14.0, 32, True).translate([0.0, -106.0, 9.0])
    full = hub + arm_x + arm_y + pod_px + pod_nx + pod_py + pod_ny
    m = from_manifold(full)
    m.apply_translation([0.0, 0.0, -float(m.bounds[0, 2])])
    return m


def _make_bridged_arch_housing() -> trimesh.Trimesh:
    """Create a bridged arch housing (deck + 2 pillars + upper overhead handle) creating a vertical tunnel gap."""
    deck = m3d.Manifold.cylinder(14.0, 46.0, 46.0, 64, False)
    p_l = m3d.Manifold.cylinder(42.0, 10.0, 10.0, 36, False).translate([-30.0, 0.0, 12.0])
    p_r = m3d.Manifold.cylinder(42.0, 10.0, 10.0, 36, False).translate([30.0, 0.0, 12.0])
    top_bar = m3d.Manifold.cube([80.0, 20.0, 12.0], True).translate([0.0, 0.0, 50.0])
    raw = from_manifold(deck + p_l + p_r + top_bar)
    raw.apply_translation([0.0, 0.0, -float(raw.bounds[0, 2])])
    return raw


def test_localized_branch_splitting_preserves_opposite_arm(tmp_path: Path) -> None:
    """Pillar #1: Localized Collar-Disconnect splits an arm without cutting opposite arms or central hub."""
    frame = _make_quad_arm_drone_frame()
    man = to_manifold(frame)
    assert man is not None

    planes = detect_localized_branch_splits(frame, max_branches=6)
    assert len(planes) >= 2
    assert all(sp.local_center_world is not None and sp.local_radius_mm is not None for sp in planes)

    # Single localized split must isolate one branch tip while keeping hub + other 3 arms in one piece
    pos_list, neg_list = split_solid_localized(man, planes[0])
    assert len(pos_list) == 1 and len(neg_list) == 1
    assert pos_list[0].volume() > 50.0 and neg_list[0].volume() > 50.0

    # End-to-end assembly on constrained Bambu A1 mini bed (180 mm) must split overflowing arms cleanly
    res = design_and_verify_assembly(
        frame,
        out_dir=tmp_path / "quad_arm",
        stem="quad_arm",
        printer_name="bambu_a1_mini",
        material_name="PLA",
        strategy="max_volume",
        joint_type="dowel_keyed",
        run_slicer=False,
        export_step=True,
    )
    assert len(res.parts) >= 3
    assert res.verification.collision_free
    assert res.verification.all_sweeps_pass
    assert res.verification.deadlock_free_sequence
    assert res.verification.step_valid
    assert res.verification.step_solids == len(res.parts)


def test_closed_loop_4part_frame_assembly_and_dbg_order(tmp_path: Path) -> None:
    """Pillar #1b & #2: Closed-loop 4-member frame gets 4+ multi-axis contacts & valid DBG assembly sequence."""
    bot_rail = m3d.Manifold.cube([110.0, 18.0, 16.0], True).translate([0.0, 0.0, 8.0])
    top_rail = m3d.Manifold.cube([110.0, 18.0, 16.0], True).translate([0.0, 0.0, 72.0])
    left_post = m3d.Manifold.cube([18.0, 18.0, 48.0], True).translate([-46.0, 0.0, 40.0])
    right_post = m3d.Manifold.cube([18.0, 18.0, 48.0], True).translate([46.0, 0.0, 40.0])

    parts_override = [
        ("bottom_rail", from_manifold(bot_rail)),
        ("left_pillar", from_manifold(left_post)),
        ("right_pillar", from_manifold(right_post)),
        ("top_rail", from_manifold(top_rail)),
    ]
    combined = from_manifold(bot_rail + left_post + right_post + top_rail)

    res = design_and_verify_assembly(
        combined,
        out_dir=tmp_path / "portal_loop",
        stem="portal_loop",
        native_parts=parts_override,
        joint_type="dowel_keyed",
        run_slicer=False,
        export_step=True,
    )
    assert len(res.parts) == 4
    # Closed rectangle has 4 mating seams -> must synthesize at least 4 contact joints
    assert len(res.joints) >= 4
    assert res.verification.collision_free
    assert res.verification.all_sweeps_pass
    assert res.verification.deadlock_free_sequence
    assert len(res.verification.assembly_order) == 4
    assert len(res.verification.assembly_stages) == 4
    assert res.verification.step_valid

    # Direct DBG check matches verification fields
    dl_free, seq_order, seq_stages = plan_assembly_sequence(res.parts, res.joints)
    assert dl_free is True
    assert len(seq_order) == 4
    assert len(seq_stages) == 4


def test_high_genus_shutoff_parting_and_multibridge_draft() -> None:
    """Pillar #3: Genus>=1 inner shut-off lip-groove + Multi-Layer Bridge-Preserving Draft Reconstruction."""
    # A. Genus>=1 through-window housing: outer + inner lip-groove & reveal sweep
    outer_disk = m3d.Manifold.cylinder(42.0, 42.0, 42.0, 64, False)
    inner_bore = m3d.Manifold.cylinder(50.0, 14.0, 14.0, 48, False).translate([0.0, 0.0, -4.0])
    donut_solid = from_manifold(outer_disk - inner_bore)
    donut_shell = _python_sdf_shell_fallback(donut_solid, wall_mm=2.8, voxel_mm=0.75, open_bottom=False)
    assert donut_shell.is_watertight

    ps = extract_parting_surface(donut_solid, mode="planar")
    assert len(ps.inner_contours_xyz) >= 1

    full_man = to_manifold(donut_shell)
    assert full_man is not None
    up_man, lo_man, _ = split_along_parting_surface(full_man, ps)

    inner_tongue = build_inner_clip_manifold(donut_solid, inset_mm=2.8 * 0.55)
    inner_groove = build_inner_clip_manifold(donut_solid, inset_mm=2.8 * 0.42)
    assert inner_tongue is not None and inner_groove is not None

    lo_lip, up_lip, lip_meta = apply_parting_lip_groove(
        lo_man,
        up_man,
        full_man,
        inner_tongue,
        inner_groove,
        ps,
        outer_mesh=donut_solid,
        wall_mm=2.8,
    )
    assert lip_meta["lip_groove_applied"] is True
    assert lip_meta["inner_shutoff_loops_applied"] >= 1
    assert lip_meta["post_lip_overlap_mm3"] < 1e-3

    up_rev, lo_rev, rev_meta = apply_reveal_groove(up_lip, lo_lip, donut_solid, ps, style="v_groove", wall_mm=2.8)
    assert rev_meta["reveal_applied"] is True
    assert rev_meta["inner_shutoff_loops"] >= 1
    assert up_rev.volume() > 0 and lo_rev.volume() > 0

    # B. Multi-Layer Bridge-Preserving Draft Reconstruction + Core Tunnel Erosion Clearance
    bridged = _make_bridged_arch_housing()
    ps_b = extract_parting_surface(bridged, mode="planar")
    rec, b_meta, env = reconstruct_drafted_solid(
        bridged,
        parting=ps_b,
        target_draft_deg=2.2,
        audit_draft_deg=1.5,
        grid_pitch_mm=1.0,
        return_envelope=True,
    )
    assert b_meta["reconstructed"] is True
    assert b_meta["multi_bridge_preserved"] is True
    assert rec.is_watertight
    assert env is not None

    core_man = env.erode_solid_manifold(inset_mm=2.2)
    assert core_man is not None and core_man.volume() > 500.0
    # Center of tunnel air gap [0, 0, 26] must stay strictly open (not bridged back into core)
    air_probe = m3d.Manifold.cube([16.0, 16.0, 8.0], True).translate([0.0, 0.0, 26.0])
    assert float((core_man ^ air_probe).volume()) == 0.0
    rec_man = to_manifold(rec)
    assert rec_man is not None
    assert float((rec_man ^ air_probe).volume()) == 0.0


def test_trapped_internal_cavity_pruning() -> None:
    """Pillar #4: Detect and seal trapped isolated SLA/SLS internal voids while preserving drained chambers."""
    # Dumbbell-like outer body containing a lower drained chamber + upper completely trapped isolated chamber
    outer_b = m3d.Manifold.cylinder(42.0, 24.0, 24.0, 48, False)
    neck = m3d.Manifold.cylinder(14.0, 9.0, 9.0, 32, False).translate([0.0, 0.0, 40.0])
    outer_t = m3d.Manifold.cylinder(34.0, 22.0, 22.0, 48, False).translate([0.0, 0.0, 52.0])
    outer = outer_b + neck + outer_t

    cav_bot = m3d.Manifold.cylinder(30.0, 17.0, 17.0, 40, False).translate([0.0, 0.0, 5.0])
    cav_top_trapped = m3d.Manifold.cylinder(22.0, 15.0, 15.0, 40, False).translate([0.0, 0.0, 58.0])
    drain_cyl = m3d.Manifold.cylinder(12.0, 5.0, 5.0, 32, True).translate([0.0, 0.0, 2.5])

    unshelled_with_trap = from_manifold(outer - cav_bot - cav_top_trapped - drain_cyl)
    assert unshelled_with_trap.is_watertight

    pruned, info = prune_trapped_internal_cavities(unshelled_with_trap)
    assert info["trapped_cavities_pruned"] >= 1
    assert info["pruned_volume_mm3"] > 5000.0
    assert pruned.is_watertight

    # Re-running on cleaned mesh reports zero remaining trapped voids while lower chamber stays hollow
    _, info2 = prune_trapped_internal_cavities(pruned)
    assert info2["trapped_cavities_pruned"] == 0
    assert float(pruned.volume) < float(from_manifold(outer).volume)


def test_subpatch_cylinder_bores_and_shared_edge_bezier(tmp_path: Path) -> None:
    """Pillar #5: Step 2a-cyl bore recovery + GlobFit parallel cylinder snap + C0 shared-edge Bezier nets."""
    # Part A: Dual parallel through-bore bracket with top/bottom chamfers bridging faces to freeform zone
    plate = m3d.Manifold.cube([90.0, 50.0, 26.0], True).translate([0.0, 0.0, 13.0])
    bore_l = m3d.Manifold.cylinder(40.0, 9.0, 9.0, 48, True).translate([-22.0, 0.0, 13.0])
    bore_r = m3d.Manifold.cylinder(40.0, 9.0, 9.0, 48, True).translate([22.0, 0.0, 13.0])
    bracket = from_manifold(plate - bore_l - bore_r)

    cfg = get_preset_config("hard-surface", cad_use_nurbs=False)
    m_reg, pmodel, fmeta = fit_and_regularize_primitives(bracket, cfg, has_x_sym=True)
    cyl_patches = [p for p in pmodel.patches.values() if p.ptype == "cylinder"]
    assert len(cyl_patches) >= 2
    assert fmeta.get("globfit", {}).get("parallel_cyl_axis_snaps", 0) >= 1

    cad_res = export_hybrid_step(m_reg, pmodel, tmp_path / "dual_bore.step", cfg)
    assert cad_res["write_ok"] is True
    assert cad_res["step_valid"] is True

    # Part B: Canonical shared-edge C0 Bezier control net check across smooth + sharp crease edges
    verts = np.array(
        [
            [0.0, 0.0, 0.0],
            [10.0, 0.0, 0.0],
            [10.0, 10.0, 0.0],
            [0.0, 10.0, 0.0],
            [20.0, 0.0, 4.0],
            [20.0, 10.0, 4.0],
            [10.0, 0.0, -10.0],
            [10.0, 10.0, -10.0],
        ],
        dtype=np.float64,
    )
    # Vertex normals blended softly for smooth seam on quads 0-1, angled cleanly at vertices 4,5,6,7
    normals = np.array(
        [
            [0.0, 0.0, 1.0],
            [-0.18, 0.0, 0.9836],
            [-0.18, 0.0, 0.9836],
            [0.0, 0.0, 1.0],
            [-0.35, 0.0, 0.9367],
            [-0.35, 0.0, 0.9367],
            [1.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
        ],
        dtype=np.float64,
    )
    quads = np.array(
        [
            [0, 1, 2, 3],
            [1, 4, 5, 2],  # Shares edge (1, 2) smoothly (~22 deg)
        ],
        dtype=np.int64,
    )
    nets, creases = _compute_shared_bezier_control_nets(verts, normals, quads, sharp_deg=32.0)
    assert len(nets) == 2
    assert creases == 0
    # Quad 0 right edge u=3 (v=0..3 corresponds to vertex 1 -> 2) must match Quad 1 left edge u=0 (1 -> 2) bit-for-bit
    np.testing.assert_allclose(nets[0][3, :, :], nets[1][0, :, :], atol=1e-12)

    # Sharp 90-deg fold across edge (1, 2)
    quads_sharp = np.array(
        [
            [0, 1, 2, 3],
            [1, 6, 7, 2],  # 90-deg corner > 32 deg
        ],
        dtype=np.int64,
    )
    nets_s, creases_s = _compute_shared_bezier_control_nets(verts, normals, quads_sharp, sharp_deg=32.0)
    assert creases_s >= 1
    np.testing.assert_allclose(nets_s[0][3, :, :], nets_s[1][0, :, :], atol=1e-12)

    # Verify genus estimation > 0 on a 1-hole solid
    tor = _make_bridged_arch_housing()
    genus, sharp_ratio = _estimate_mesh_genus_and_sharp_ratio(tor, sharp_deg=32.0)
    assert genus >= 1
    assert sharp_ratio > 0.0


def test_seam_locked_multipart_denoising_and_cli_benchmark() -> None:
    """Pillar #6: Multi-part seam-locked co-denoising pins boundary ring & CLI accepts --suite high-complexity."""
    bot = from_manifold(m3d.Manifold.cylinder(22.0, 24.0, 24.0, 64, False))
    top = from_manifold(m3d.Manifold.cylinder(22.0, 24.0, 20.0, 64, False).translate([0.0, 0.0, 22.0]))

    # Subdivide so bulk has interior rings away from z=22 mm mating plane
    bot = bot.subdivide()
    top = top.subdivide()

    rng = np.random.default_rng(42)
    v_top = top.vertices.copy()
    bulk_mask = v_top[:, 2] > 26.0
    v_top[bulk_mask] += rng.normal(0.0, 0.12, size=(int(np.sum(bulk_mask)), 3))
    top_noisy = trimesh.Trimesh(vertices=v_top, faces=top.faces.copy(), process=False)

    seam_top_before = top_noisy.vertices[np.abs(top_noisy.vertices[:, 2] - 22.0) < 0.25].copy()
    cfg = get_preset_config("hybrid")

    parts_out, dmeta = denoise_parts_seam_locked(
        [("bottom", bot), ("top", top_noisy)],
        cfg,
        resolved_mode="hybrid",
        seam_radius_mm=1.6,
    )
    assert dmeta["parts_count"] == 2
    assert dmeta["seam_locked_vertices_total"] > 0

    top_denoised = parts_out[1][1]
    seam_top_after = top_denoised.vertices[np.abs(top_noisy.vertices[:, 2] - 22.0) < 0.25]
    # Seam vertices within r_lock must be strictly frozen (zero drift across mating lip)
    assert float(np.max(np.linalg.norm(seam_top_after - seam_top_before, axis=1))) < 1e-8

    # CLI smoke test for --suite high-complexity
    proc = subprocess.run(
        [sys.executable, "-m", "tripo_prod.cli", "benchmark", "--help"],
        capture_output=True,
        text=True,
        timeout=30,
    )
    assert proc.returncode == 0
    assert "high-complexity" in proc.stdout


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as td:
        tp = Path(td)
        test_localized_branch_splitting_preserves_opposite_arm(tp)
        print("PASS test_localized_branch_splitting_preserves_opposite_arm")
        test_closed_loop_4part_frame_assembly_and_dbg_order(tp)
        print("PASS test_closed_loop_4part_frame_assembly_and_dbg_order")
        test_high_genus_shutoff_parting_and_multibridge_draft()
        print("PASS test_high_genus_shutoff_parting_and_multibridge_draft")
        test_trapped_internal_cavity_pruning()
        print("PASS test_trapped_internal_cavity_pruning")
        test_subpatch_cylinder_bores_and_shared_edge_bezier(tp)
        print("PASS test_subpatch_cylinder_bores_and_shared_edge_bezier")
        test_seam_locked_multipart_denoising_and_cli_benchmark()
        print("PASS test_seam_locked_multipart_denoising_and_cli_benchmark")
