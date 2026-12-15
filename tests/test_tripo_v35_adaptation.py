"""Comprehensive offline tests for Tripo 3.5 (H3.5 / Texture v3.5 / P2) adaptation in tripo_prod."""

from __future__ import annotations

import contextlib
import io
import json
import os
from pathlib import Path
import tempfile

import numpy as np
from PIL import Image
import trimesh

from tripo_prod import cli
from tripo_prod.config import get_preset_config
from tripo_prod.denoising import _bilateral_normal_step_chunked, _build_dual_neighbors, _compute_face_geometry, _compute_guidance_normals, denoise_hybrid
from tripo_prod.diagnostics import diagnose_mesh
from tripo_prod.pipeline import optimize_tripo_model
from tripo_prod.preprocess import load_and_preprocess
from tripo_prod.tripo_v35_adapter import H35_MODEL, P2_MODEL, discover_task_json, load_tripo_scene


def _make_uv_box(extents=(0.12, 0.16, 0.12)) -> trimesh.Trimesh:
    """Create a watertight subdivided box with clean spherical-ish UV coords and striped texture."""
    m = trimesh.creation.box(extents=extents)
    for _ in range(2):
        m = m.subdivide()
    m.merge_vertices()
    v = np.asarray(m.vertices, dtype=np.float64)
    # Continuous cylindrical/planar UV mapping in [0.05, 0.95]
    u = 0.05 + 0.90 * ((v[:, 0] - v[:, 0].min()) / max(float(np.ptp(v[:, 0])), 1e-6))
    w = 0.05 + 0.90 * ((v[:, 1] - v[:, 1].min()) / max(float(np.ptp(v[:, 1])), 1e-6))
    uv = np.column_stack([u, w])

    # Vivid high-contrast horizontal color bands (red / cyan / yellow) for bake verification
    arr = np.zeros((64, 64, 3), dtype=np.uint8)
    arr[:22, :, :] = [235, 45, 45]
    arr[22:44, :, :] = [35, 200, 220]
    arr[44:, :, :] = [240, 210, 40]
    img = Image.fromarray(arr)
    mat = trimesh.visual.material.PBRMaterial(
        baseColorTexture=img,
        metallicFactor=0.0,
        roughnessFactor=0.4,
    )
    m.visual = trimesh.visual.TextureVisuals(uv=uv, material=mat)
    return m


def _make_triangulated_quad_grid_mesh(nu: int = 32, nv: int = 24) -> trimesh.Trimesh:
    """Create a closed torus built purely from flat/near-flat quad patches split along one diagonal each."""
    m = trimesh.creation.torus(major_radius=45.0, minor_radius=16.0, major_sections=nu, minor_sections=nv)
    m.merge_vertices()
    m.fix_normals()
    return m


def test_tripo_task_json_discovery_profiles_and_expiry(tmp_path: Path):
    box = trimesh.creation.box(extents=(0.5, 0.8, 0.4))
    glb1 = tmp_path / "hero_sculpt.glb"
    box.export(str(glb1))
    tj1 = tmp_path / "hero_sculpt.task.json"
    tj1.write_text(
        json.dumps(
            {
                "task_id": "t-h35-detailed",
                "endpoint": "/generation/image-to-model",
                "files_expire_at": "2020-01-01T00:00:00Z",
                "parameters": {
                    "model": H35_MODEL,
                    "geometry_quality": "detailed",
                    "face_limit": 2500000,
                    "upscale": True,
                    "texture": False,
                    "pbr": False,
                },
            }
        ),
        encoding="utf-8",
    )
    _, _, info1 = load_tripo_scene(glb1)
    assert info1.task_json_path == str(tj1)
    assert info1.source_profile == "tripo_h35_detailed"
    assert info1.cloud_asset_expired is True
    assert any("expired" in w.lower() for w in info1.warnings)
    assert info1.upscale_param is True

    # Sibling tripo-task.json matching glb_path
    sub = tmp_path / "dl"
    sub.mkdir()
    glb2 = sub / "speaker_delight.glb"
    box.export(str(glb2))
    (sub / "tripo-task.json").write_text(
        json.dumps(
            {
                "task_id": "t-h35-delight",
                "glb_path": str(glb2),
                "parameters": {
                    "model": H35_MODEL,
                    "texture_version": "v3.5-20260815",
                    "delight": True,
                },
            }
        ),
        encoding="utf-8",
    )
    _, _, info2 = load_tripo_scene(glb2)
    assert info2.source_profile == "tripo_h35_standard"
    assert info2.delight is True
    assert info2.texture_version == "v3.5-20260815"


def test_tripo_auto_size_meters_to_mm_scaling(tmp_path: Path):
    # Export Y-up box with Y height = 0.25 m (= 250 mm, within 2.5 but representing meters via auto_size)
    box = trimesh.creation.box(extents=(0.12, 0.25, 0.08))
    glb_p = tmp_path / "metric_lamp.glb"
    box.export(str(glb_p))
    (tmp_path / "metric_lamp.task.json").write_text(
        json.dumps({"task_id": "t-autosize", "parameters": {"model": H35_MODEL, "auto_size": True}}),
        encoding="utf-8",
    )

    cfg_auto = get_preset_config("tripo-h35")
    m_mm, meta_mm = load_and_preprocess(glb_p, cfg_auto)
    assert meta_mm["scale_reason"] == "tripo_auto_size_m_to_mm"
    assert abs(meta_mm["scale_factor"] - 1000.0) < 1e-6
    assert abs(m_mm.extents[2] - 250.0) < 0.2

    # Explicit target_height_mm still overrides auto_size
    cfg_ovr = get_preset_config("tripo-h35", target_height_mm=180.0)
    m_ovr, meta_ovr = load_and_preprocess(glb_p, cfg_ovr)
    assert meta_ovr["scale_reason"] == "target_height_mm"
    assert abs(m_ovr.extents[2] - 180.0) < 0.2


def test_native_multipart_glb_optimize_and_dfa_assembly(tmp_path: Path):
    # Build 3-part Tripo H3.5 generate_parts GLB with non-identity scene-graph node transforms + slight seam overlaps
    base = trimesh.creation.box(extents=(0.80, 0.60, 0.24))
    body = trimesh.creation.cylinder(radius=0.26, height=0.52, sections=36)
    cap = trimesh.creation.box(extents=(0.36, 0.36, 0.20))

    scene = trimesh.Scene()
    scene.add_geometry(base, node_name="Base_Chassis", geom_name="Base_Chassis_g", transform=trimesh.transformations.translation_matrix([0.0, 0.12, 0.0]))
    scene.add_geometry(
        body,
        node_name="Center_Housing",
        geom_name="Center_Housing_g",
        # Rotate upright along Y (since glTF Y-up) and slightly overlap Base (+0.02 m)
        transform=trimesh.transformations.translation_matrix([0.0, 0.48, 0.0]) @ trimesh.transformations.rotation_matrix(np.pi / 2.0, [1.0, 0.0, 0.0]),
    )
    scene.add_geometry(
        cap,
        node_name="Top_Cap",
        geom_name="Top_Cap_g",
        transform=trimesh.transformations.translation_matrix([0.0, 0.82, 0.0]),
    )

    glb_p = tmp_path / "speaker_parts.glb"
    scene.export(str(glb_p))
    (tmp_path / "speaker_parts.task.json").write_text(
        json.dumps(
            {
                "task_id": "t-parts",
                "endpoint": "/generation/image-to-model",
                "parameters": {"model": H35_MODEL, "generate_parts": True, "texture": False, "pbr": False},
            }
        ),
        encoding="utf-8",
    )

    # 1. optimize preserves native parts in report, GLB & multi-body 3MF
    opt_dir = tmp_path / "opt_parts"
    cfg = get_preset_config("tripo-h35-parts", target_height_mm=120.0, exports=("glb", "3mf", "stl"), qa_render=False)
    res_opt = optimize_tripo_model(glb_p, opt_dir, config=cfg, preset="tripo-h35-parts")
    assert res_opt.report["tripo_35"]["is_native_multipart"] is True
    assert res_opt.report["tripo_35"]["native_part_count"] == 3
    assert res_opt.report["tripo_35"]["source_profile"] == "tripo_h35_parts"
    assert res_opt.report["stage4_primitives"]["parts"]["source"] == "tripo_native_parts"
    assert res_opt.report["stage4_primitives"]["parts"]["n_parts"] == 3

    loaded_3mf = trimesh.load(res_opt.files["3mf"], process=False)
    assert isinstance(loaded_3mf, trimesh.Scene)
    assert len(loaded_3mf.geometry) == 3

    # 2. assemble --strategy native_parts generates zero-collision multi-part DFA with STEP & mechanical joints
    asm_dir = tmp_path / "asm_parts"
    rc = cli.main(
        [
            "assemble",
            str(glb_p),
            "-o",
            str(asm_dir),
            "--strategy",
            "native_parts",
            "--joint-type",
            "dowel_keyed",
            "--target-height-mm",
            "120",
            "--no-slice",
        ]
    )
    assert rc == 0
    bom = json.loads((asm_dir / "assembly_bom.json").read_text(encoding="utf-8"))
    assert bom["assembly_mode"] == "tripo_native_parts"
    assert bom["parts_count"] == 3
    assert bom["joints_count"] >= 2
    assert bom["verification"]["all_watertight"] is True
    assert bom["verification"]["all_single_component"] is True
    assert bom["verification"]["collision_free"] is True
    assert bom["verification"]["max_collision_mm3"] < 0.05
    assert bom["verification"]["all_sweeps_pass"] is True
    assert bom["verification"]["step_valid"] is True
    assert bom["verification"]["step_solids"] == 3
    part_names_joined = " ".join(p["name"] for p in bom["parts"])
    assert "Base_Chassis" in part_names_joined
    assert "Center_Housing" in part_names_joined
    assert "Top_Cap" in part_names_joined


def test_p2_quad_lowpoly_detection_and_gentle_denoising(tmp_path: Path):
    quad_torus = _make_triangulated_quad_grid_mesh(32, 24)
    q_glb = tmp_path / "p2_torus.glb"
    quad_torus.export(str(q_glb))
    _, _, q_info = load_tripo_scene(q_glb)
    assert q_info.detected_quad_topology is True
    assert q_info.source_profile == "tripo_p2_quad"

    # Subdivided flat CAD cube MUST NOT false-positive as quad low-poly
    cad_box = trimesh.creation.box(extents=(80.0, 60.0, 50.0))
    for _ in range(3):
        cad_box = cad_box.subdivide()
    cad_box.merge_vertices()
    cad_glb = tmp_path / "cad_box.glb"
    cad_box.export(str(cad_glb))
    _, _, c_info = load_tripo_scene(cad_glb)
    assert c_info.detected_quad_topology is False

    # Check P2 guard tunes denoising gently
    cfg = get_preset_config("hybrid")
    _, d_meta = denoise_hybrid(quad_torus, cfg, resolved_mode="hybrid", source_profile="tripo_p2_quad")
    assert d_meta["p2_lowpoly_guard"] is True
    assert d_meta["hops_used"] == 2


def test_delighted_pbr_texture_bake_preservation(tmp_path: Path):
    src_box = _make_uv_box((0.12, 0.16, 0.12))
    glb_p = tmp_path / "delighted_box.glb"
    src_box.export(str(glb_p))
    (tmp_path / "delighted_box.task.json").write_text(
        json.dumps(
            {
                "task_id": "t-delight",
                "parameters": {
                    "model": H35_MODEL,
                    "texture_version": "v3.5-20260815",
                    "delight": True,
                    "texture": True,
                    "pbr": True,
                },
            }
        ),
        encoding="utf-8",
    )

    out_dir = tmp_path / "delight_out"
    cfg = get_preset_config(
        "tripo-h35",
        target_height_mm=100.0,
        exports=("glb",),
        use_blender=True,
        qa_render=False,
        texture_bake_res=256,
    )
    res = optimize_tripo_model(glb_p, out_dir, config=cfg, preset="tripo-h35")
    assert res.report["tripo_35"]["has_pbr_textures"] is True
    assert res.report["tripo_35"]["delight"] is True
    rmeta = res.report["stage6_exports"]["render_export_meta"]
    assert rmeta["textures_preserved"] is True
    assert "BaseColor" in rmeta["baked_maps"]

    out_glb = Path(res.files["glb"])
    loaded = trimesh.load(str(out_glb), process=False)
    geoms = list(loaded.geometry.values()) if isinstance(loaded, trimesh.Scene) else [loaded]
    assert len(geoms) >= 1
    vis = geoms[0].visual
    tex = getattr(vis.material, "baseColorTexture", None) or getattr(vis.material, "image", None)
    assert tex is not None
    arr = np.asarray(tex.convert("RGB"), dtype=np.float32)
    assert arr.shape[0] >= 128 and arr.shape[1] >= 128
    # Confirm striped colors actually transferred rather than black/flat image
    assert float(np.std(arr)) > 20.0
    assert float(np.max(arr[:, :, 0])) > 120.0


def test_ultra_dense_diag_proxy_and_chunked_denoising_equivalence():
    m = trimesh.creation.icosphere(subdivisions=3, radius=40.0)
    diag_s = diagnose_mesh(m, max_diag_faces=600)
    assert diag_s["diag_sampled"] is True
    assert diag_s["diag_proxy_faces"] <= 900
    assert diag_s["n_faces"] == len(m.faces)
    assert diag_s["n_components"] == 1

    # Verify chunked bilateral aggregation matches single-shot aggregation bit-for-bit within fp64 tol
    v = np.asarray(m.vertices, dtype=np.float64)
    f = np.asarray(m.faces, dtype=np.int64)
    adj = np.asarray(m.face_adjacency, dtype=np.int64)
    src, dst = _build_dual_neighbors(f, adj, hops=2)
    centroids, normals, areas = _compute_face_geometry(v, f)
    rng = np.random.default_rng(5)
    n_cur = normals + rng.normal(0.0, 0.08, size=normals.shape)
    n_cur /= np.maximum(np.linalg.norm(n_cur, axis=1, keepdims=True), 1e-12)
    guidance = _compute_guidance_normals(len(v), f, n_cur, areas)

    inv_2ss = 1.0 / (2.0 * 12.0 * 12.0)
    inv_2sr = 1.0 / (2.0 * 0.35 * 0.35)
    full = _bilateral_normal_step_chunked(centroids, guidance, n_cur, areas, src, dst, inv_2ss, inv_2sr, chunk_size=len(src) + 1)
    chunked = _bilateral_normal_step_chunked(centroids, guidance, n_cur, areas, src, dst, inv_2ss, inv_2sr, chunk_size=311)
    assert np.allclose(full, chunked, atol=1e-12)


def test_cli_generate_dry_run_and_diagnose_tripo35(tmp_path: Path):
    img = tmp_path / "hero.png"
    img.write_bytes(b"PNGDATA")
    dummy_key = "tsk_" + "dummy_adapt_secret_42"
    old_key = os.environ.get("TRIPO_API_KEY")
    os.environ["TRIPO_API_KEY"] = dummy_key
    try:
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            rc = cli.main(["generate", "--mode", "image", "--image", str(img), "--recipe", "parts", "--dry-run"])
        assert rc == 0
        out_txt = buf.getvalue()
        assert dummy_key not in out_txt
        data = json.loads(out_txt)
        assert data["dry_run"] is True
        p = data["payload"]
        assert p["model"] == H35_MODEL
        assert p["generate_parts"] is True
        assert p["texture"] is False
        assert p["pbr"] is False
        assert p["upscale"] is True

        # Retired v2.5 must be rejected even via tripo-prod generate
        buf_err = io.StringIO()
        with contextlib.redirect_stdout(buf_err), contextlib.redirect_stderr(io.StringIO()):
            rc_bad = cli.main(["generate", "--mode", "image", "--image", str(img), "--model", "v2.5-20250123", "--dry-run"])
        assert rc_bad != 0
    finally:
        if old_key is None:
            os.environ.pop("TRIPO_API_KEY", None)
        else:
            os.environ["TRIPO_API_KEY"] = old_key

    # diagnose emits tripo_35 section + recommended_command
    glb_p = tmp_path / "diag_p2.glb"
    _make_triangulated_quad_grid_mesh(28, 20).export(str(glb_p))
    buf_d = io.StringIO()
    with contextlib.redirect_stdout(buf_d):
        rc_d = cli.main(["diagnose", str(glb_p)])
    assert rc_d == 0
    djson = json.loads(buf_d.getvalue())
    assert "tripo_35" in djson
    assert djson["tripo_35"]["source_profile"] == "tripo_p2_quad"
    assert "tripo-p2-quad" in djson["recommended_command"]


def test_discover_task_json_no_false_match_in_multifile_dir(tmp_path: Path):
    import hashlib

    d = tmp_path / "shared_dir"
    d.mkdir()
    a = d / "model_a.glb"
    b = d / "model_b.glb"
    trimesh.creation.box((0.2, 0.2, 0.2)).export(str(a))
    trimesh.creation.icosphere(radius=0.15).export(str(b))

    tj = d / "tripo-task.json"
    # No glb_path and no glb_sha256 in multi-file directory must NOT match model_a or model_b
    tj.write_text(json.dumps({"task_id": "ambiguous-task"}), encoding="utf-8")
    assert discover_task_json(a) is None
    assert discover_task_json(b) is None

    # Matching glb_sha256 MUST match model_b cleanly while still rejecting model_a
    sha_b = hashlib.sha256(b.read_bytes()).hexdigest()
    tj.write_text(json.dumps({"task_id": "sha-task-b", "glb_sha256": sha_b}), encoding="utf-8")
    assert discover_task_json(a) is None
    assert discover_task_json(b) == tj


def test_multipart_glb_load_and_preprocess_exact_boolean_union_no_voxel_blur(tmp_path: Path):
    b1 = trimesh.creation.box((0.60, 0.30, 0.60))
    b2 = trimesh.creation.box((0.35, 0.40, 0.35))
    sc = trimesh.Scene()
    sc.add_geometry(b1, node_name="Part_Alpha", transform=trimesh.transformations.translation_matrix([0.0, 0.15, 0.0]))
    sc.add_geometry(b2, node_name="Part_Beta", transform=trimesh.transformations.translation_matrix([0.0, 0.42, 0.0]))
    mp_glb = tmp_path / "mp_union.glb"
    sc.export(str(mp_glb))

    cfg = get_preset_config("tripo-h35", target_height_mm=100.0)
    mesh, meta = load_and_preprocess(mp_glb, cfg)
    assert mesh.is_watertight
    assert meta["used_voxel_fallback"] is False
    assert meta["tripo_source"]["is_native_multipart"] is True


def test_native_multipart_air_gap_bridging_pin_synthesis(tmp_path: Path):
    # Two coaxial boxes with a deliberate 1.0 mm air gap once scaled to 120 mm height
    # Total raw height = 1.20 (y in [0, 0.50] and [0.51, 1.20]) -> scale 100x -> Z in [0,50] and [51,120] -> 1.0 mm gap!
    lower = trimesh.creation.box((0.60, 0.50, 0.60))
    upper = trimesh.creation.box((0.50, 0.69, 0.50))
    sc = trimesh.Scene()
    sc.add_geometry(lower, node_name="Lower_Pod", transform=trimesh.transformations.translation_matrix([0.0, 0.25, 0.0]))
    sc.add_geometry(upper, node_name="Upper_Pod", transform=trimesh.transformations.translation_matrix([0.0, 0.855, 0.0]))
    gap_glb = tmp_path / "gapped_parts.glb"
    sc.export(str(gap_glb))

    asm_dir = tmp_path / "asm_gap"
    rc = cli.main(
        [
            "assemble",
            str(gap_glb),
            "-o",
            str(asm_dir),
            "--strategy",
            "native_parts",
            "--joint-type",
            "dowel_keyed",
            "--target-height-mm",
            "120",
            "--no-slice",
        ]
    )
    assert rc == 0
    bom = json.loads((asm_dir / "assembly_bom.json").read_text(encoding="utf-8"))
    assert bom["assembly_mode"] == "tripo_native_parts"
    assert bom["joints_count"] == 1
    assert bom["joints"][0]["joint_type"] == "dowel_keyed"
    assert bom["joints"][0]["insertion_depth_mm"] > 5.0
    assert bom["verification"]["all_watertight"] is True
    assert bom["verification"]["all_single_component"] is True
    assert bom["verification"]["collision_free"] is True
    assert bom["verification"]["all_sweeps_pass"] is True


def test_full_4channel_pbr_bake_and_over200k_render_decimation(tmp_path: Path):
    # Use a curved UV icosphere (1,280 faces) so coplanar simplification does not shrink below render_max_faces
    m = trimesh.creation.icosphere(subdivisions=3, radius=0.08)
    v = np.asarray(m.vertices, dtype=np.float64)
    u = 0.05 + 0.90 * ((v[:, 0] - v[:, 0].min()) / max(float(np.ptp(v[:, 0])), 1e-6))
    w = 0.05 + 0.90 * ((v[:, 1] - v[:, 1].min()) / max(float(np.ptp(v[:, 1])), 1e-6))
    uv = np.column_stack([u, w])
    bc_arr = np.zeros((64, 64, 3), dtype=np.uint8)
    bc_arr[:22, :, :] = [235, 45, 45]
    bc_arr[22:44, :, :] = [35, 200, 220]
    bc_arr[44:, :, :] = [240, 210, 40]

    # Build metallicRoughness (G=roughness, B=metallic) and non-flat tangent Normal map
    mr_arr = np.zeros((32, 32, 3), dtype=np.uint8)
    mr_arr[:, :16, 1] = 80
    mr_arr[:, 16:, 1] = 200
    mr_arr[:16, :, 2] = 220
    mr_arr[16:, :, 2] = 30
    nm_arr = np.tile(np.array([128, 128, 255], dtype=np.uint8), (32, 32, 1))
    nm_arr[:16, :, 0] = 180
    mat = trimesh.visual.material.PBRMaterial(
        baseColorTexture=Image.fromarray(bc_arr),
        metallicRoughnessTexture=Image.fromarray(mr_arr),
        normalTexture=Image.fromarray(nm_arr),
        metallicFactor=1.0,
        roughnessFactor=1.0,
    )
    m.visual = trimesh.visual.TextureVisuals(uv=uv, material=mat)
    glb_p = tmp_path / "pbr4_sphere.glb"
    m.export(str(glb_p))
    (tmp_path / "pbr4_sphere.task.json").write_text(
        json.dumps({"task_id": "t-pbr4", "parameters": {"model": H35_MODEL, "delight": True, "pbr": True}}),
        encoding="utf-8",
    )

    cfg = get_preset_config(
        "tripo-h35",
        target_height_mm=100.0,
        exports=("glb",),
        use_blender=True,
        qa_render=False,
        render_max_faces=400,
        texture_bake_res=128,
    )
    res = optimize_tripo_model(glb_p, tmp_path / "pbr4_out", config=cfg, preset="tripo-h35")
    rmeta = res.report["stage6_exports"]["render_export_meta"]
    assert rmeta["render_decimated_from"] >= 800
    assert rmeta["faces"] <= 460
    assert rmeta["textures_preserved"] is True
    for map_name in ("BaseColor", "Roughness", "Metallic", "Normal"):
        assert map_name in rmeta["baked_maps"], f"Missing {map_name} in {rmeta['baked_maps']}"

    loaded = trimesh.load(res.files["glb"], process=False)
    geoms = list(loaded.geometry.values()) if isinstance(loaded, trimesh.Scene) else [loaded]
    tex_bc = getattr(geoms[0].visual.material, "baseColorTexture", None)
    assert tex_bc is not None
    arr = np.asarray(tex_bc.convert("RGB"), dtype=np.float32)
    assert float(np.std(arr)) > 15.0


def test_cloud_post_dry_run_quad_recipe_and_workbench_4views(tmp_path: Path):
    img = tmp_path / "prop.png"
    img.write_bytes(b"PNGDATA")
    dummy_key = "tsk_" + "dummy_v061_secret"
    old_key = os.environ.get("TRIPO_API_KEY")
    os.environ["TRIPO_API_KEY"] = dummy_key
    try:
        # 1. quad recipe must target P2-20260801 without H3.5-only geometry_quality/delight/upscale leaks
        b1 = io.StringIO()
        with contextlib.redirect_stdout(b1):
            rc1 = cli.main(["generate", "--mode", "image", "--image", str(img), "--recipe", "quad", "--dry-run"])
        assert rc1 == 0
        assert dummy_key not in b1.getvalue()
        d1 = json.loads(b1.getvalue())
        p1 = d1["payload"]
        assert p1["model"] == P2_MODEL
        assert p1["quad"] is True
        assert "geometry_quality" not in p1
        assert "delight" not in p1
        assert "upscale" not in p1

        # 2. cloud-post convert & texture dry-run
        b2 = io.StringIO()
        with contextlib.redirect_stdout(b2):
            rc2 = cli.main([
                "cloud-post", "convert", "--task-id", "uuid-post-1",
                "--format", "3MF", "--flatten-bottom", "--pivot-to-center-bottom", "--dry-run"
            ])
        assert rc2 == 0
        d2 = json.loads(b2.getvalue())
        assert d2["url"].endswith("/v3/models/convert")
        assert d2["payload"]["format"] == "3MF"
        assert d2["payload"]["flatten_bottom"] is True
        assert d2["payload"]["pivot_to_center_bottom"] is True

        b3 = io.StringIO()
        with contextlib.redirect_stdout(b3):
            rc3 = cli.main([
                "cloud-post", "texture", "--task-id", "uuid-post-1",
                "--delight", "--texture-quality", "extreme", "--dry-run"
            ])
        assert rc3 == 0
        d3 = json.loads(b3.getvalue())
        assert d3["url"].endswith("/v3/models/texture")
        assert d3["payload"]["delight"] is True
        assert d3["payload"]["texture_version"] == "v3.5-20260815"
        assert d3["payload"]["texture_quality"] == "extreme"
    finally:
        if old_key is None:
            os.environ.pop("TRIPO_API_KEY", None)
        else:
            os.environ["TRIPO_API_KEY"] = old_key

    # 3. preview command renders 4 views + Workbench Clay+Cavity contact sheet
    pv_glb = tmp_path / "pv_box.glb"
    trimesh.creation.box((0.5, 0.8, 0.4)).export(str(pv_glb))
    pv_out = tmp_path / "preview_out"
    b4 = io.StringIO()
    with contextlib.redirect_stdout(b4):
        rc4 = cli.main(["preview", str(pv_glb), "-o", str(pv_out), "--width", "320", "--height", "240"])
    assert rc4 == 0
    pv_res = json.loads(b4.getvalue())
    assert len(pv_res["views"]) == 4
    sheet = Path(pv_res["contact_sheet_png"])
    assert sheet.is_file() and sheet.stat().st_size > 1000


def test_vertex_color_glb_cycles_bake_preservation(tmp_path: Path):
    m = trimesh.creation.icosphere(subdivisions=3, radius=0.08)
    v = np.asarray(m.vertices, dtype=np.float64)
    cols = np.zeros((len(v), 4), dtype=np.uint8)
    cols[:, 3] = 255
    cols[v[:, 2] >= 0.0, 0] = 240
    cols[v[:, 2] >= 0.0, 1] = 35
    cols[v[:, 2] >= 0.0, 2] = 35
    cols[v[:, 2] < 0.0, 0] = 35
    cols[v[:, 2] < 0.0, 1] = 90
    cols[v[:, 2] < 0.0, 2] = 240
    m.visual = trimesh.visual.ColorVisuals(mesh=m, vertex_colors=cols)

    glb_p = tmp_path / "vcol_sphere.glb"
    m.export(str(glb_p))
    cfg = get_preset_config(
        "tripo-h35",
        target_height_mm=100.0,
        exports=("glb",),
        use_blender=True,
        qa_render=False,
        render_max_faces=400,
        texture_bake_res=128,
    )
    res = optimize_tripo_model(glb_p, tmp_path / "vcol_out", config=cfg, preset="tripo-h35")
    rmeta = res.report["stage6_exports"]["render_export_meta"]
    assert rmeta["textures_preserved"] is True
    assert "BaseColor" in rmeta["baked_maps"]
    assert rmeta["texture_bake_note"] == "baked_from_vertex_colors"

    loaded = trimesh.load(res.files["glb"], process=False)
    geoms = list(loaded.geometry.values()) if isinstance(loaded, trimesh.Scene) else [loaded]
    tex_bc = getattr(geoms[0].visual.material, "baseColorTexture", None)
    assert tex_bc is not None
    arr = np.asarray(tex_bc.convert("RGB"), dtype=np.float32)
    assert float(np.std(arr)) > 15.0


def test_cli_task_subcommand_and_multipart_3mf_workbench_preview(tmp_path: Path):
    # 1. Mock headless tripo_v35.py to verify `tripo-prod task download ... --then diagnose` + cloud-post sidecar
    mock_cli = tmp_path / "mock_tripo_v35.py"
    mock_cli.write_text(
        '''import json, sys, pathlib
import trimesh
args = sys.argv[1:]
op = args[0]
out_p = pathlib.Path(args[args.index("--out") + 1]) if "--out" in args else pathlib.Path(".") / "out.glb"
out_p.parent.mkdir(parents=True, exist_ok=True)
if op in ("download", "post"):
    trimesh.creation.box((0.08, 0.08, 0.10)).export(str(out_p))
    print(json.dumps({"code": 0, "task_id": "t-mock-062", "glb_path": str(out_p.resolve()), "glb_sha256": "abc123"}))
else:
    print(json.dumps({"code": 0, "op": op, "task_id": args[1]}))
''',
        encoding="utf-8",
    )
    dl_glb = tmp_path / "dl_prop.glb"
    b1 = io.StringIO()
    with contextlib.redirect_stdout(b1):
        rc1 = cli.main(
            [
                "task",
                "download",
                "t-mock-062",
                "-o",
                str(dl_glb),
                "--cli-path",
                str(mock_cli),
                "--then",
                "diagnose",
            ]
        )
    assert rc1 == 0
    diag_out = json.loads(b1.getvalue())
    assert diag_out["n_faces"] == 12

    post_glb = tmp_path / "post_delight.glb"
    b2 = io.StringIO()
    with contextlib.redirect_stdout(b2):
        rc2 = cli.main(
            [
                "cloud-post",
                "texture",
                "--task-id",
                "t-mock-062",
                "--delight",
                "-o",
                str(post_glb),
                "--cli-path",
                str(mock_cli),
            ]
        )
    assert rc2 == 0
    post_json = json.loads(b2.getvalue())
    sidecar_p = Path(post_json["task_json"])
    assert sidecar_p.is_file()
    assert json.loads(sidecar_p.read_text(encoding="utf-8"))["parameters"]["delight"] is True

    # 2. Multi-part .3mf Scene.graph transforms must be honored by `preview` Workbench 4-view render
    sc = trimesh.Scene()
    m1 = trimesh.creation.box((40.0, 40.0, 30.0))
    m2 = trimesh.creation.cylinder(radius=14.0, height=35.0, sections=24)
    tf2 = trimesh.transformations.translation_matrix([45.0, 0.0, 15.0])
    sc.add_geometry(m1, node_name="PartA", geom_name="PartA")
    sc.add_geometry(m2, node_name="PartB", geom_name="PartB", transform=tf2)
    tmf_p = tmp_path / "scene_parts.3mf"
    sc.export(str(tmf_p), file_type="3mf")

    pv3_out = tmp_path / "preview_3mf_out"
    b3 = io.StringIO()
    with contextlib.redirect_stdout(b3):
        rc3 = cli.main(["preview", str(tmf_p), "-o", str(pv3_out), "--width", "320", "--height", "240"])
    assert rc3 == 0
    pv3_res = json.loads(b3.getvalue())
    assert len(pv3_res["views"]) == 4
    sheet3 = Path(pv3_res["contact_sheet_png"])
    assert sheet3.is_file() and sheet3.stat().st_size > 1000


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as td:
        tp = Path(td)
        test_tripo_task_json_discovery_profiles_and_expiry(tp)
        print("PASS test_tripo_task_json_discovery_profiles_and_expiry")
        test_tripo_auto_size_meters_to_mm_scaling(tp)
        print("PASS test_tripo_auto_size_meters_to_mm_scaling")
        test_native_multipart_glb_optimize_and_dfa_assembly(tp)
        print("PASS test_native_multipart_glb_optimize_and_dfa_assembly")
        test_p2_quad_lowpoly_detection_and_gentle_denoising(tp)
        print("PASS test_p2_quad_lowpoly_detection_and_gentle_denoising")
        test_delighted_pbr_texture_bake_preservation(tp)
        print("PASS test_delighted_pbr_texture_bake_preservation")
        test_ultra_dense_diag_proxy_and_chunked_denoising_equivalence()
        print("PASS test_ultra_dense_diag_proxy_and_chunked_denoising_equivalence")
        test_cli_generate_dry_run_and_diagnose_tripo35(tp)
        print("PASS test_cli_generate_dry_run_and_diagnose_tripo35")
        test_discover_task_json_no_false_match_in_multifile_dir(tp)
        print("PASS test_discover_task_json_no_false_match_in_multifile_dir")
        test_multipart_glb_load_and_preprocess_exact_boolean_union_no_voxel_blur(tp)
        print("PASS test_multipart_glb_load_and_preprocess_exact_boolean_union_no_voxel_blur")
        test_native_multipart_air_gap_bridging_pin_synthesis(tp)
        print("PASS test_native_multipart_air_gap_bridging_pin_synthesis")
        test_full_4channel_pbr_bake_and_over200k_render_decimation(tp)
        print("PASS test_full_4channel_pbr_bake_and_over200k_render_decimation")
        test_cloud_post_dry_run_quad_recipe_and_workbench_4views(tp)
        print("PASS test_cloud_post_dry_run_quad_recipe_and_workbench_4views")
        test_vertex_color_glb_cycles_bake_preservation(tp)
        print("PASS test_vertex_color_glb_cycles_bake_preservation")
        test_cli_task_subcommand_and_multipart_3mf_workbench_preview(tp)
        print("PASS test_cli_task_subcommand_and_multipart_3mf_workbench_preview")
