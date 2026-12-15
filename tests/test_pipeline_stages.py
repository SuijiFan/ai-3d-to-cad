"""Unit tests covering each stage of tripo_prod independently."""

from __future__ import annotations

import time
import unittest
from pathlib import Path
import numpy as np
import trimesh

from tripo_prod.alignment import align_and_symmetrize
from tripo_prod.config import get_preset_config
from tripo_prod.denoising import denoise_hybrid
from tripo_prod.diagnostics import compute_normal_noise_index, diagnose_mesh
from tripo_prod.engineering import audit_dfm, condition_for_manufacturing
from tripo_prod.preprocess import load_and_preprocess
from tripo_prod.primitives import fit_and_regularize_primitives
from tripo_prod.cad_exporter import export_hybrid_step
from tripo_prod.parts import segment_semantic_parts
from tripo_prod.primitives import PrimitiveModel


def _subdivide_clean_box(extents=(80.0, 60.0, 50.0), iters=2) -> trimesh.Trimesh:
    m = trimesh.creation.box(extents=extents)
    for _ in range(iters):
        m = m.subdivide()
    m.merge_vertices()
    m.fix_normals()
    return m


def test_preprocess_uv_weld_and_scale(tmp_path: Path):
    # Create a normalized Y-up GLB with split vertices (like Tripo) + tiny debris
    box = trimesh.creation.box(extents=(0.5, 1.0, 0.4))
    debris = trimesh.creation.icosphere(subdivisions=1, radius=0.01)
    debris.apply_translation([0.8, 0.0, 0.0])
    combined = trimesh.util.concatenate([box, debris])
    # Unmerge vertices to mimic UV seam splitting
    combined.unmerge_vertices()
    glb_path = tmp_path / "split_tripo.glb"
    combined.export(str(glb_path))

    cfg = get_preset_config("hard-surface", target_height_mm=150.0, working_faces=0)
    mesh, meta = load_and_preprocess(glb_path, cfg)

    assert mesh.is_watertight
    assert meta["rotated_y_to_z"] is True
    assert meta["debris_components_removed"] == 1
    assert abs(mesh.extents[2] - 150.0) < 1e-2


def test_alignment_yaw_and_exact_symmetry():
    # Symmetric L-shaped wedge with cylindrical top, rotated by 27 deg yaw + 4 deg tilt
    b1 = trimesh.creation.box(extents=(80.0, 40.0, 20.0))
    b1.apply_translation([0.0, 0.0, 10.0])
    b2 = trimesh.creation.box(extents=(40.0, 20.0, 30.0))
    b2.apply_translation([0.0, 10.0, 35.0])

    import manifold3d as m3d
    from tripo_prod.preprocess import from_manifold, to_manifold

    man = to_manifold(b1) + to_manifold(b2)
    sym_true = from_manifold(man)

    # Rotate 27 deg yaw + 3.5 deg tilt, then asymmetrically warp +X slightly
    R_yaw = trimesh.transformations.rotation_matrix(np.radians(27.0), [0, 0, 1])
    R_tilt = trimesh.transformations.rotation_matrix(np.radians(3.5), [1, 0, 0])
    skewed = sym_true.copy()
    v = skewed.vertices.copy()
    v[v[:, 0] > 0, 0] += 0.6  # slight Tripo asymmetry
    skewed.vertices = v
    skewed.apply_transform(R_yaw @ R_tilt)
    skewed.apply_translation([15.0, -22.0, 8.0])

    cfg = get_preset_config("hard-surface", symmetry="auto", seat_ground=True)
    aligned, meta = align_and_symmetrize(skewed, cfg)

    assert aligned.is_watertight
    assert meta["symmetry_enforced"] is True
    assert meta["post_sym_mean_dist_mm"] < 0.05
    assert abs(aligned.bounds[0, 2]) < 1e-4


def test_denoising_reduces_nni_and_preserves_sharp_creases():
    clean = _subdivide_clean_box((100.0, 80.0, 60.0), iters=3)
    rng = np.random.default_rng(123)
    noisy = clean.copy()
    noisy.vertices = noisy.vertices + rng.normal(0.0, 0.35, size=noisy.vertices.shape)
    noisy.fix_normals()

    nni_b = compute_normal_noise_index(noisy, crease_angle_deg=28.0)
    cfg = get_preset_config("hard-surface", normal_iters=10, pos_iters=18)
    denoised, meta = denoise_hybrid(noisy, cfg, resolved_mode="hard-surface")

    assert meta["nni_reduction_pct"] > 50.0
    assert meta["nni_deg_rms_after"] < nni_b["nni_deg_rms"]
    assert meta["n_crease_edges_after"] > 0


def test_primitive_fitting_globfit_and_step_roundtrip(tmp_path: Path):
    # Create stepped cylinder + box solid via CadQuery, remesh uniformly (like Tripo), and add noise
    import cadquery as cq
    from tripo_prod.preprocess import from_manifold, to_manifold

    part = (
        cq.Workplane("XY")
        .box(80.0, 60.0, 20.0, centered=(True, True, False))
        .faces(">Z")
        .workplane()
        .cylinder(30.0, 18.0, centered=(True, True, False))
    )
    stl_p = tmp_path / "gt_cad.stl"
    cq.exporters.export(part, str(stl_p), tolerance=0.05, angularTolerance=0.12)
    m = trimesh.load(str(stl_p), force="mesh")
    m.merge_vertices()
    m = from_manifold(to_manifold(m).refine_to_length(2.5))

    # Rotate 2 deg off-axis and add surface noise
    R = trimesh.transformations.rotation_matrix(np.radians(2.0), [0, 1, 0])
    m.apply_transform(R)
    rng = np.random.default_rng(7)
    m.vertices = m.vertices + rng.normal(0.0, 0.12, size=(len(m.vertices), 1)) * m.vertex_normals
    m.fix_normals()

    cfg = get_preset_config("cad-ready", snap_nominal_mm=0.5)
    aligned, _ = align_and_symmetrize(m, cfg)
    den, _ = denoise_hybrid(aligned, cfg, resolved_mode="hard-surface")
    reg, prim_model, pmeta = fit_and_regularize_primitives(den, cfg, has_x_sym=True)

    assert pmeta["counts"]["plane"] >= 4
    assert pmeta["counts"]["cylinder"] >= 1
    assert pmeta["analytical_area_pct"] > 75.0
    assert pmeta["plane_rms_after_mm"] < 0.05
    assert pmeta["cyl_rms_after_mm"] < 0.08

    step_p = tmp_path / "out.step"
    step_audit = export_hybrid_step(reg, prim_model, step_p, cfg)
    assert step_audit["write_ok"] is True
    assert step_audit["step_readable"] is True
    assert step_audit["step_valid"] is True
    assert step_audit["surface_counts"]["plane"] >= 4
    assert step_audit["surface_counts"]["cylinder"] >= 1
    assert step_audit["roundtrip_chamfer_mm"] < 0.5


def test_dfm_audit_and_shelling(tmp_path: Path):
    box = _subdivide_clean_box((60.0, 60.0, 60.0), iters=2)
    box.apply_translation([0.0, 0.0, 30.0])
    # 1. Pure-Python VTK SDF shelling fallback
    cfg_py = get_preset_config(
        "print-ready",
        shell_wall_mm=4.0,
        open_bottom=True,
        use_blender=False,
        sdf_voxel_mm=1.0,
    )
    shelled_py, meta_py = condition_for_manufacturing(box, cfg_py, work_dir=tmp_path / "py")
    assert shelled_py.is_watertight
    assert meta_py["shell"]["shelled"] is True
    assert meta_py["shell"]["material_saved_pct"] > 35.0
    assert meta_py["dfm"]["standing_stable"] is True
    assert 2.5 <= meta_py["dfm"]["wall_median_mm"] <= 5.5
    assert abs(shelled_py.extents[2] - 60.0) < 1.2

    # 2. Headless Blender 5.3 SDF shelling precision + non-destructive open_bottom check
    cfg_bl = get_preset_config(
        "print-ready",
        shell_wall_mm=4.0,
        open_bottom=True,
        use_blender=True,
        sdf_voxel_mm=0.8,
    )
    shelled_bl, meta_bl = condition_for_manufacturing(box, cfg_bl, work_dir=tmp_path / "bl")
    assert shelled_bl.is_watertight
    assert meta_bl["shell"]["backend"] == "blender_sdf"
    assert abs(meta_bl["dfm"]["wall_median_mm"] - 4.0) < 0.5
    assert abs(shelled_bl.extents[2] - 60.0) < 0.8


def test_cad_tier_a_revolution_and_tier_c_nurbs(tmp_path: Path):
    import cadquery as cq
    from tripo_prod.preprocess import from_manifold, to_manifold

    # Tier A: Axisymmetric lofted vessel
    vessel_wp = (
        cq.Workplane("XY")
        .circle(24.0)
        .workplane(offset=50.0)
        .circle(36.0)
        .workplane(offset=50.0)
        .circle(20.0)
        .loft(ruled=False)
    )
    v_stl = tmp_path / "vessel_in.stl"
    cq.exporters.export(vessel_wp, str(v_stl), tolerance=0.08, angularTolerance=0.12)
    vm = trimesh.load(str(v_stl), force="mesh")
    vm.merge_vertices()
    vm = from_manifold(to_manifold(vm).refine_to_length(3.5))
    empty_prim = PrimitiveModel(face_patch_ids=np.full(len(vm.faces), -1, dtype=np.int64), patches={})
    cfg_a = get_preset_config("hybrid", cad_use_nurbs=True)
    res_a = export_hybrid_step(vm, empty_prim, tmp_path / "vessel_sor.step", cfg_a)
    assert res_a["step_valid"] is True
    assert res_a["cad_tier"] == "surface_of_revolution"
    assert res_a["is_closed_solid"] is True
    assert res_a["total_faces"] <= 10
    assert res_a["surface_counts"]["revol"] >= 1

    # Tier C: Asymmetric organic sculpted shape -> PN-Quad bicubic NURBS closed solid
    tor = trimesh.creation.torus(major_radius=45.0, minor_radius=18.0, major_sections=48, minor_sections=24)
    v = tor.vertices.copy()
    v[:, 2] += 10.0 * np.sin(2.0 * np.arctan2(v[:, 1], v[:, 0])) + 5.0 * np.cos(0.08 * v[:, 0])
    tor.vertices = v
    tor.fix_normals()
    empty_prim_c = PrimitiveModel(face_patch_ids=np.full(len(tor.faces), -1, dtype=np.int64), patches={})
    cfg_c = get_preset_config("organic", cad_use_nurbs=True, cad_nurbs_quads=360)
    res_c = export_hybrid_step(tor, empty_prim_c, tmp_path / "organic_nurbs.step", cfg_c)
    assert res_c["step_valid"] is True
    assert res_c["cad_tier"] == "pn_quad_nurbs"
    assert res_c["is_closed_solid"] is True
    assert res_c["surface_counts"]["bspline"] >= 150


def test_semantic_part_segmentation():
    from tripo_prod.preprocess import from_manifold, to_manifold

    b1 = trimesh.creation.box(extents=(80.0, 80.0, 20.0))
    b1.apply_translation([0.0, 0.0, 10.0])
    cyl = trimesh.creation.cylinder(radius=18.0, height=45.0, sections=48)
    cyl.apply_translation([0.0, 0.0, 42.5])
    comb = from_manifold(to_manifold(b1) + to_manifold(cyl))
    _, prim, _ = fit_and_regularize_primitives(comb, get_preset_config("hard-surface"), has_x_sym=True)
    pids, pmeta = segment_semantic_parts(comb, prim, crease_angle_deg=28.0)
    assert len(pids) == len(comb.faces)
    assert pmeta["n_parts"] >= 2


def test_h35_ultra_dense_auto_cap_and_override(tmp_path: Path):
    tor = trimesh.creation.torus(major_radius=45.0, minor_radius=18.0, major_sections=80, minor_sections=64)
    glb_path = tmp_path / "h35_dense_torus.glb"
    tor.export(str(glb_path))
    raw_faces = len(tor.faces)  # 10,240 faces

    # 1. Default working_faces=0 triggers auto-cap when raw_faces > auto_max_working_faces
    cfg_cap = get_preset_config("auto", target_height_mm=100.0, working_faces=0, auto_max_working_faces=5000)
    m_cap, meta_cap = load_and_preprocess(glb_path, cfg_cap)
    assert m_cap.is_watertight
    assert meta_cap["auto_capped_h35_faces"] is True
    assert meta_cap["decimated"] is True
    assert len(m_cap.faces) < raw_faces

    # 2. working_faces=-1 disables auto-cap and preserves raw geometry
    cfg_raw = get_preset_config("auto", target_height_mm=100.0, working_faces=-1, auto_max_working_faces=5000)
    m_raw, meta_raw = load_and_preprocess(glb_path, cfg_raw)
    assert m_raw.is_watertight
    assert meta_raw["auto_capped_h35_faces"] is False
    assert meta_raw["decimated"] is False
    assert len(m_raw.faces) == raw_faces

    # 3. Normal default threshold (650k) does not touch <= 650k meshes
    cfg_norm = get_preset_config("auto", target_height_mm=100.0, working_faces=0)
    m_norm, meta_norm = load_and_preprocess(glb_path, cfg_norm)
    assert meta_norm["auto_capped_h35_faces"] is False
    assert meta_norm["decimated"] is False
    assert len(m_norm.faces) == raw_faces


def test_dense_mesh_fast_diagnostics_and_alignment_no_rtree_stall():
    dense = trimesh.creation.icosphere(subdivisions=5, radius=50.0).subdivide()  # 81,920 faces
    dense.apply_scale([1.15, 0.90, 1.30])
    t0 = time.perf_counter()
    diag = diagnose_mesh(dense, include_probes=True, max_diag_faces=20000)
    cfg = get_preset_config("organic", symmetry="auto")
    aligned, ameta = align_and_symmetrize(dense, cfg)
    dt = time.perf_counter() - t0
    assert diag["diag_sampled"] is True
    assert diag["is_watertight"] is True
    assert diag["volume"] > 4e5
    assert ameta["post_sym_mean_dist_mm"] < 0.05
    assert len(aligned.faces) > 50000
    assert dt < 15.0, f"Dense mesh diagnostics+alignment took too long: {dt:.2f}s"


if __name__ == "__main__":
    import tempfile

    with tempfile.TemporaryDirectory() as td:
        tp = Path(td)
        test_preprocess_uv_weld_and_scale(tp)
        print("PASS test_preprocess_uv_weld_and_scale")
        test_alignment_yaw_and_exact_symmetry()
        print("PASS test_alignment_yaw_and_exact_symmetry")
        test_denoising_reduces_nni_and_preserves_sharp_creases()
        print("PASS test_denoising_reduces_nni_and_preserves_sharp_creases")
        test_primitive_fitting_globfit_and_step_roundtrip(tp)
        print("PASS test_primitive_fitting_globfit_and_step_roundtrip")
        test_dfm_audit_and_shelling(tp)
        print("PASS test_dfm_audit_and_shelling")
        test_cad_tier_a_revolution_and_tier_c_nurbs(tp)
        print("PASS test_cad_tier_a_revolution_and_tier_c_nurbs")
        test_semantic_part_segmentation()
        print("PASS test_semantic_part_segmentation")
        test_h35_ultra_dense_auto_cap_and_override(tp)
        print("PASS test_h35_ultra_dense_auto_cap_and_override")
        test_dense_mesh_fast_diagnostics_and_alignment_no_rtree_stall()
        print("PASS test_dense_mesh_fast_diagnostics_and_alignment_no_rtree_stall")
