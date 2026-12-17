"""Unit tests for v0.8.0 Organic & Class-A Surface Upgrades."""

from __future__ import annotations

from pathlib import Path
import subprocess
import sys
import tempfile

import manifold3d as m3d
import numpy as np
import trimesh

from tripo_prod import __version__
from tripo_prod.assembly import design_and_verify_assembly, detect_localized_branch_splits
from tripo_prod.cad_exporter import (
    _compute_catmull_clark_subd_bezier_nets,
    _compute_shared_bezier_control_nets,
    export_hybrid_step,
)
from tripo_prod.cli import _build_parser
from tripo_prod.config import get_preset_config
from tripo_prod.denoising import denoise_hybrid
from tripo_prod.engineering import shell_mesh_organic_sdf
from tripo_prod.factory_pipeline import run_factory_dfm_pipeline
from tripo_prod.overmolding import OVERMOLD_ELASTOMERS
from tripo_prod.preprocess import from_manifold, to_manifold
from tripo_prod.primitives import PrimitiveModel


def _build_deformed_quad_torus(n_u: int = 36, n_v: int = 18):
    """Build a smooth C2 deformed closed quad torus with exact analytic normals."""
    u = np.linspace(0.0, 2.0 * np.pi, n_u, endpoint=False)
    v = np.linspace(0.0, 2.0 * np.pi, n_v, endpoint=False)
    uu, vv = np.meshgrid(u, v, indexing="ij")
    R, r = 42.0, 15.0
    x = (R + r * np.cos(vv)) * np.cos(uu)
    y = (R + r * np.cos(vv)) * np.sin(uu)
    z = r * np.sin(vv) + 7.5 * np.sin(2.0 * uu) + 2.5 * np.cos(uu - vv)
    verts = np.column_stack([x.ravel(), y.ravel(), z.ravel()])

    quads = []
    for i in range(n_u):
        ni = (i + 1) % n_u
        for j in range(n_v):
            nj = (j + 1) % n_v
            quads.append([i * n_v + j, ni * n_v + j, ni * n_v + nj, i * n_v + nj])
    q_arr = np.asarray(quads, dtype=np.int64)

    tris = []
    for i0, i1, i2, i3 in q_arr:
        tris.append([i0, i1, i2])
        tris.append([i0, i2, i3])
    tm = trimesh.Trimesh(vertices=verts, faces=np.asarray(tris, dtype=np.int64), process=False)
    tm.fix_normals()
    vnorm = np.asarray(tm.vertex_normals, dtype=np.float64)
    return verts, vnorm, q_arr, tm


def test_catmull_clark_g2_subd_continuity_and_step(tmp_path: Path) -> None:
    """Pillar #1: Catmull-Clark SubD Bezier achieves zero C0 gap and significantly smoother cross-edge normals than C0 PN."""
    verts, vnorm, quads, tri_torus = _build_deformed_quad_torus(n_u=32, n_v=16)

    g2_nets, g2_info = _compute_catmull_clark_subd_bezier_nets(verts, vnorm, quads, sharp_deg=32.0)
    pn_nets, _ = _compute_shared_bezier_control_nets(verts, vnorm, quads, sharp_deg=32.0)
    from tripo_prod.cad_exporter import audit_bezier_patch_continuity

    pn_info = audit_bezier_patch_continuity(pn_nets, quads, sharp_deg=32.0)

    assert len(g2_nets) == len(quads)
    assert g2_info["max_c0_seam_gap_mm"] < 1e-6
    assert g2_info["g2_regular_quad_pct"] == 100.0
    assert g2_info["mean_cross_edge_normal_deg"] < pn_info["mean_cross_edge_normal_deg"]
    assert g2_info["mean_cross_edge_normal_deg"] < 3.0

    # End-to-end STEP export with Blender QuadriFlow -> G2 SubD Bezier closed solid
    cfg = get_preset_config("organic", cad_use_nurbs=True, cad_nurbs_quads=360, cad_nurbs_continuity="g2_subd")
    empty_prim = PrimitiveModel(face_patch_ids=np.full(len(tri_torus.faces), -1, dtype=np.int64), patches={})
    res = export_hybrid_step(tri_torus, empty_prim, tmp_path / "organic_g2_subd.step", cfg)
    assert res["step_valid"] is True
    assert res["cad_tier"] == "pn_quad_nurbs"
    assert res["is_closed_solid"] is True
    assert res["nurbs_continuity"] == "g2_catmull_clark_subd"
    assert res["nurbs_quad_stats"]["max_c0_seam_gap_mm"] < 1e-5
    assert res["nurbs_quad_stats"]["mean_cross_edge_normal_deg"] < 3.5


def test_fading_ridge_fairing_and_dual_band_micro_detail() -> None:
    """Pillar #2: Anisotropic fading-ridge protection & dual-band micro-detail preserve character lines + fine surface grain."""
    base = trimesh.creation.icosphere(subdivisions=3, radius=32.0)
    v = base.vertices.copy()
    # Elongate into ergonomic pebble grip with a directional fading ridge along +Z and micro pore relief
    v[:, 0] *= 1.55
    v[:, 1] *= 0.85
    u_fade = np.clip((v[:, 0] + 15.0) / 40.0, 0.0, 1.0)
    ridge = 5.5 * np.exp(-((v[:, 1] / 6.5) ** 2)) * np.maximum(v[:, 2], 0.0) / 32.0 * u_fade
    micro_signal = 0.42 * np.sin(0.55 * v[:, 0]) * np.cos(0.55 * v[:, 1])
    v_clean_feat = v + base.vertex_normals * (ridge[:, None] + micro_signal[:, None])

    rng = np.random.default_rng(123)
    v_noisy = v_clean_feat + rng.normal(0.0, 0.09, size=v.shape)
    m_noisy = trimesh.Trimesh(vertices=v_noisy, faces=base.faces.copy(), process=False)

    cfg_clean = get_preset_config("organic", micro_detail_strength=0.0, preserve_fading_ridges=True)
    m_out_clean, meta_clean = denoise_hybrid(m_noisy, cfg_clean, resolved_mode="organic")

    cfg_micro = get_preset_config("organic", micro_detail_strength=0.65, preserve_fading_ridges=True)
    m_out_micro, meta_micro = denoise_hybrid(m_noisy, cfg_micro, resolved_mode="organic")

    assert meta_clean["fading_ridge_protected_vertices"] > 0
    assert meta_micro["fading_ridge_protected_vertices"] > 0
    assert abs(float(meta_micro["micro_detail_strength"]) - 0.65) < 1e-6
    diff_micro = float(np.mean(np.linalg.norm(m_out_micro.vertices - m_out_clean.vertices, axis=1)))
    assert diff_micro > 0.015


def _make_articulated_organic_sculpture() -> trimesh.Trimesh:
    """Create a >255 mm organic dual-arm sculpture exceeding A1 mini bed diagonal with contoured shoulder valleys."""
    parts = []
    # Contoured central torso (along Z)
    for k in range(18):
        z = 4.0 + k * 5.0
        t = k / 17.0
        r = 16.0 + 7.0 * np.sin(np.pi * t)
        parts.append(m3d.Manifold.cylinder(8.0, r, r, 24, True).translate([0.0, 0.0, z]))
    # Left & right sculpted curved arms spanning X ~ [-128, +128] mm (> 254 mm A1 mini bed diagonal)
    for sx in (-1.0, 1.0):
        for step in range(16):
            s = step / 15.0
            cx = sx * (14.0 + s * 102.0)
            cz = 52.0 - 9.0 * np.sin(np.pi * s)
            rad = 9.0 - 2.0 * np.sin(np.pi * s) + (3.2 if step >= 13 else 0.0)
            parts.append(m3d.Manifold.sphere(rad, 20).translate([cx, 0.0, cz]))
    u = parts[0]
    for p in parts[1:]:
        u = u + p
    m = from_manifold(u)
    m.apply_translation([0.0, 0.0, -float(m.bounds[0, 2])])
    return m


def test_curved_concave_valley_saddle_seam_and_assembly(tmp_path: Path) -> None:
    """Pillar #3: 3D curved concave-valley saddle cutting tracks organic contour joints and verifies zero interference."""
    sculpture = _make_articulated_organic_sculpture()
    planes = detect_localized_branch_splits(sculpture, max_branches=4, curved_valley=True)
    assert len(planes) >= 2
    assert any(sp.curved_valley for sp in planes)
    curved = [sp for sp in planes if sp.curved_valley][0]
    assert curved.valley_harmonics is not None and len(curved.valley_harmonics) > 0
    assert curved.valley_amplitude_mm >= 0.0

    res = design_and_verify_assembly(
        sculpture,
        out_dir=tmp_path / "curved_asm",
        stem="organic_arm",
        printer_name="bambu_a1_mini",
        material_name="PLA",
        strategy="max_volume",
        joint_type="auto",
        seam_mode="curved_valley",
        run_slicer=False,
        export_step=True,
    )
    assert res.verification.all_watertight is True
    assert res.verification.collision_free is True
    assert res.verification.max_collision_mm3 < 0.05
    assert len(res.parts) >= 2
    assert any(j.joint_type == "dowel_keyed" for j in res.joints)


def test_adaptive_variable_wall_and_connected_gyroid_lattice() -> None:
    """Pillar #4: Medial-radius adaptive wall + bi-continuous Gyroid TPMS produce single-piece watertight lightweight hollowing."""
    # Ergonomic gourd: heavy base sphere + narrow waist + medium head
    base = m3d.Manifold.sphere(36.0, 36).translate([0.0, 0.0, 36.0])
    neck = m3d.Manifold.cylinder(34.0, 12.0, 14.0, 32, True).translate([0.0, 0.0, 68.0])
    cap = m3d.Manifold.sphere(22.0, 32).translate([0.0, 0.0, 88.0])
    gourd = from_manifold(base + neck + cap)
    v_solid = float(gourd.volume)

    shelled, meta = shell_mesh_organic_sdf(
        gourd,
        wall_mm=2.6,
        voxel_mm=0.95,
        open_bottom=False,
        drain_hole_mm=4.5,
        adaptive_wall=True,
        infill_lattice="gyroid",
        gyroid_period_mm=16.0,
        gyroid_wall_mm=1.6,
    )
    shelled_man = to_manifold(shelled)
    assert shelled_man is not None
    connected_comps = len([c for c in shelled_man.decompose() if c.volume() > 1.0])
    assert shelled.is_watertight is True
    assert meta["adaptive_wall"] is True
    assert meta["infill_lattice"] == "gyroid"
    assert meta["gyroid_active"] is True
    assert connected_comps == 1
    assert meta["wall_max_target_mm"] > meta["wall_min_target_mm"]
    assert float(shelled.volume) < 0.85 * v_solid


def _make_ergo_pebble_housing() -> trimesh.Trimesh:
    """Create a sculpted ergonomic palm-grip boulder housing suitable for 2K TPE overmolding."""
    sph = trimesh.creation.icosphere(subdivisions=4, radius=1.0)
    v = sph.vertices.copy()
    v[:, 0] *= 58.0
    v[:, 1] *= 34.0
    # Flat-ish ergonomic bottom & dome palm arch
    z = v[:, 2] * 22.0
    z = np.where(z < -10.0, -10.0 + 0.35 * (z + 10.0), z)
    z += 5.0 * np.exp(-((v[:, 0] / 35.0) ** 2)) * np.exp(-((v[:, 1] / 25.0) ** 2))
    v[:, 2] = z
    m = trimesh.Trimesh(vertices=v, faces=sph.faces.copy(), process=False)
    m.fix_normals()
    m.apply_translation([0.0, 0.0, -float(m.bounds[0, 2])])
    return m


def test_2k_soft_touch_tpe_overmold_grip_and_factory_dfm(tmp_path: Path) -> None:
    """Pillar #5: 2K TPE-65A overmolding recesses substrates cleanly, anchors blind studs, and exports valid STEP."""
    assert set(OVERMOLD_ELASTOMERS.keys()) >= {"TPE_65A", "TPU_85A", "TPV_70A"}
    grip = _make_ergo_pebble_housing()

    res = run_factory_dfm_pipeline(
        grip,
        out_dir=tmp_path / "overmold_dfm",
        stem="ergo_pebble",
        material_name="PC_ABS",
        wall_mm=2.5,
        pull_axis="z",
        enforce_draft=True,
        parting_mode="nonplanar",
        enable_ribs=False,
        enable_bosses=False,
        enable_snaps=False,
        enable_overmold=True,
        overmold_depth_mm=0.9,
        overmold_material="TPE_65A",
        generate_drawings=False,
        export_step=True,
        export_parametric=False,
    )
    om = res.report["overmolding"]
    assert res.report["version"] == __version__
    assert om["overmolding_applied"] is True
    assert om["elastomer"] == "TPE_65A"
    assert om["pads_count"] >= 1
    assert om["interlock_pins_added"] >= 1
    assert om["max_tpe_collision_mm3"] < 0.05
    assert res.verification["all_watertight"] is True
    assert res.verification["collision_free"] is True
    assert res.verification["step_valid"] is True
    assert res.verification["step_solids"] >= 3
    assert any(k.startswith("overmold_") for k in res.files)


def test_organic_cli_flags_and_benchmark_help() -> None:
    """Verify v0.8.0 CLI arguments parse cleanly across optimize, print-opt, assemble, factory-dfm, and benchmark."""
    parser = _build_parser()
    a_opt = parser.parse_args(
        [
            "optimize",
            "in.glb",
            "-o",
            "out_opt",
            "--preset",
            "organic",
            "--nurbs-continuity",
            "g2_subd",
            "--micro-detail",
            "0.45",
            "--adaptive-wall",
            "--infill-lattice",
            "gyroid",
        ]
    )
    assert a_opt.nurbs_continuity == "g2_subd"
    assert abs(float(a_opt.micro_detail) - 0.45) < 1e-6
    assert a_opt.adaptive_wall is True
    assert a_opt.infill_lattice == "gyroid"

    a_asm = parser.parse_args(["assemble", "in.glb", "-o", "out_asm", "--seam-mode", "curved_valley"])
    assert a_asm.seam_mode == "curved_valley"

    a_fd = parser.parse_args(["factory-dfm", "in.glb", "-o", "out_fd", "--overmold-grip", "--overmold-material", "TPU_85A"])
    assert a_fd.overmold_grip is True
    assert a_fd.overmold_material == "TPU_85A"

    proc = subprocess.run(
        [sys.executable, "-m", "tripo_prod.cli", "benchmark", "--help"],
        capture_output=True,
        text=True,
        timeout=30,
    )
    assert proc.returncode == 0
    assert "organic" in proc.stdout


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as td:
        tp = Path(td)
        test_catmull_clark_g2_subd_continuity_and_step(tp)
        print("PASS test_catmull_clark_g2_subd_continuity_and_step")
        test_fading_ridge_fairing_and_dual_band_micro_detail()
        print("PASS test_fading_ridge_fairing_and_dual_band_micro_detail")
        test_curved_concave_valley_saddle_seam_and_assembly(tp)
        print("PASS test_curved_concave_valley_saddle_seam_and_assembly")
        test_adaptive_variable_wall_and_connected_gyroid_lattice()
        print("PASS test_adaptive_variable_wall_and_connected_gyroid_lattice")
        test_2k_soft_touch_tpe_overmold_grip_and_factory_dfm(tp)
        print("PASS test_2k_soft_touch_tpe_overmold_grip_and_factory_dfm")
        test_organic_cli_flags_and_benchmark_help()
        print("PASS test_organic_cli_flags_and_benchmark_help")
