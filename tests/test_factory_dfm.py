"""Unit tests covering v0.4 Factory DFM capabilities (#1, #2, #3, #5, #6)."""

from __future__ import annotations

from pathlib import Path
import subprocess
import sys
import tempfile

import ezdxf
import manifold3d as m3d
import numpy as np
import trimesh

from tripo_prod import (
    __version__,
    InternalComponent,
    PackagingSpec,
    PortCutout,
    analyze_draft_and_undercuts,
    apply_reveal_groove,
    audit_packaging,
    compute_snap_fit_mechanics,
    evaluate_pull_direction_and_tonnage,
    export_parametric_cad_script,
    extract_parting_surface,
    generate_engineering_drawing,
    get_injection_material,
    reconstruct_drafted_solid,
    run_factory_dfm_pipeline,
    split_along_parting_surface,
)
from tripo_prod.draft_mold import split_draft_by_surface
from tripo_prod.engineering import _python_sdf_shell_fallback
from tripo_prod.injection_dfm import (
    build_inner_clip_manifold,
    build_port_keepout_manifold,
    synthesize_cantilever_snap_fits,
    synthesize_injection_bosses,
    synthesize_stiffening_ribs,
)
from tripo_prod.parting_line import apply_parting_lip_groove
from tripo_prod.packaging import apply_packaging_features, build_component_manifolds
from tripo_prod.preprocess import from_manifold, to_manifold


def _make_curved_organic_pod(sx: float = 110.0, sy: float = 72.0, sz: float = 52.0) -> trimesh.Trimesh:
    """Create a curved non-planar asymmetric organic controller/pod with wavy waist/equator."""
    ico = trimesh.creation.icosphere(subdivisions=4, radius=1.0)
    v = np.asarray(ico.vertices, dtype=np.float64)
    # Asymmetric curved bean/handheld warping + waist curve in Z
    ang = np.arctan2(v[:, 1], v[:, 0])
    wave_z = 5.5 * np.sin(2.0 * ang) + 3.0 * v[:, 0]
    x = v[:, 0] * (0.5 * sx) * (1.0 + 0.12 * v[:, 1])
    y = v[:, 1] * (0.5 * sy) + 8.0 * np.cos(0.9 * np.pi * v[:, 0])
    z = (v[:, 2] + 1.0) * (0.5 * sz) + wave_z * (1.0 - np.abs(v[:, 2]))
    z -= float(np.min(z))
    m = trimesh.Trimesh(vertices=np.column_stack([x, y, z]), faces=ico.faces.copy(), process=False)
    m.fix_normals()
    return m


def test_draft_audit_and_envelope_reconstruction() -> None:
    """#1: Detect vertical zero-draft & side undercut pocket; reconstruct straight-pull drafted envelope."""
    # Vertical cylinder + side horizontal blind undercut pocket
    cyl = m3d.Manifold.cylinder(60.0, 35.0, 35.0, 64, False)
    pocket = m3d.Manifold.cylinder(16.0, 7.0, 7.0, 32, True).rotate([0.0, 90.0, 0.0]).translate([31.0, 0.0, 30.0])
    raw = from_manifold(cyl - pocket)

    pre = analyze_draft_and_undercuts(raw, min_draft_deg=1.5)
    assert pre.zero_draft_pct > 25.0
    assert pre.undercut_pct > 0.5
    assert any(s.mechanism_type == "side_slider" for s in pre.sliders)

    parting = extract_parting_surface(raw, mode="planar")
    rec, meta = reconstruct_drafted_solid(raw, parting=parting, target_draft_deg=2.2, audit_draft_deg=1.5)
    assert meta["reconstructed"] is True
    assert rec.is_watertight

    post = analyze_draft_and_undercuts(rec, min_draft_deg=1.5)
    assert post.zero_draft_pct < 5.0
    assert post.undercut_pct < 1.0


def test_packaging_standoffs_ports_and_zero_collision() -> None:
    """#3: Synthesize PCB standoffs, battery cradle & beveled USB-C port with 0.0 mm3 collision."""
    # Rounded stadium/cylindrical enclosure 120 x 80 x 54 mm
    box_man = m3d.Manifold.cylinder(54.0, 52.0, 48.0, 64, False).scale([1.15, 0.80, 1.0])
    outer = from_manifold(box_man)
    shell = _python_sdf_shell_fallback(outer, wall_mm=2.2, voxel_mm=0.65, open_bottom=False)
    shell_man = to_manifold(shell)
    assert shell_man is not None

    parting = extract_parting_surface(outer, mode="planar", custom_z_mm=27.0)
    upper_m, lower_m, _ = split_along_parting_surface(shell_man, parting)
    inner_clip = build_inner_clip_manifold(outer, inset_mm=1.2)
    mat = get_injection_material("PC_ABS")

    spec = PackagingSpec(
        product_name="test_pod",
        components=[
            InternalComponent(
                name="main_pcb",
                kind="pcb",
                center_mm=[0.0, 0.0, 9.5],
                size_mm=[52.0, 36.0, 1.6],
                keepout_top_mm=4.0,
                mount_holes_xy=[[-20.0, -12.0], [20.0, -12.0], [20.0, 12.0], [-20.0, 12.0]],
                mount_screw_size="M2.5",
                target_shell="lower",
            ),
            InternalComponent(
                name="battery_pouch",
                kind="battery_pouch",
                center_mm=[0.0, 0.0, 19.0],
                size_mm=[36.0, 22.0, 6.0],
                target_shell="lower",
                retention_cradle=True,
            ),
        ],
        ports=[
            PortCutout(
                name="usb_c_port",
                shape="stadium",
                center_mm=[0.0, -37.5, 11.2],
                normal=[0.0, -1.0, 0.0],
                width_mm=9.2,
                height_mm=3.4,
                depth_mm=16.0,
                bevel_mm=0.5,
            )
        ],
    )

    lower_out, upper_out, feat = apply_packaging_features(
        lower_m, upper_m, inner_clip, spec, wall_mm=2.2, material=mat, outer_mesh=outer
    )
    assert feat["standoffs_built"] == 4
    assert feat["retention_cradles_built"] >= 1
    assert len(feat["ports_cut"]) == 1

    # Verify USB-C port physically opens through lower shell wall (no wall blocking ray along -Y)
    l_mesh = from_manifold(lower_out)
    hits = l_mesh.ray.intersects_any(
        ray_origins=np.array([[0.0, -25.0, 11.2]]),
        ray_directions=np.array([[0.0, -1.0, 0.0]]),
    )
    assert bool(hits[0]) is False, "USB-C port must pierce cleanly through -Y wall"

    audit = audit_packaging({"Upper_Housing": upper_out, "Lower_Housing": lower_out}, spec)
    assert audit["all_hard_collision_free"] is True
    assert audit["max_hard_collision_mm3"] < 1e-3


def test_nonplanar_parting_and_reveal_groove() -> None:
    """#5: Contoured non-planar silhouette parting line + anti-mismatch V-groove reveal."""
    pod = _make_curved_organic_pod()
    parting = extract_parting_surface(pod, mode="silhouette", fourier_harmonics=3)
    assert parting.z_amplitude_mm > 0.5

    shell = _python_sdf_shell_fallback(pod, wall_mm=2.2, voxel_mm=0.65, open_bottom=False)
    shell_man = to_manifold(shell)
    assert shell_man is not None

    u_m, l_m, sp_meta = split_along_parting_surface(shell_man, parting)
    assert sp_meta["post_split_overlap_mm3"] < 1e-4

    u_rev, l_rev, rev_meta = apply_reveal_groove(u_m, l_m, pod, parting, style="v_groove", width_mm=0.5, depth_mm=0.5, wall_mm=2.2)
    assert rev_meta["reveal_applied"] is True
    assert rev_meta["volume_removed_mm3"] > 1.0
    assert (u_rev ^ l_rev).volume() < 1e-4
    assert from_manifold(u_rev).is_watertight and from_manifold(l_rev).is_watertight


def test_injection_ribs_volcano_bosses_and_snap_strain() -> None:
    """#2: Anti-sink ribs <= 60% wall, volcano-relief screw bosses, & snap-fit bending strain guard."""
    # Mechanics strain guard must auto-clamp excessive deflection on ABS while allowing higher deflection on PP
    mat_abs = get_injection_material("ABS")
    mat_pp = get_injection_material("PP")
    mech_abs = compute_snap_fit_mechanics(mat_abs, wall_mm=2.2, undercut_y_mm=1.8, available_length_mm=8.5)
    mech_pp = compute_snap_fit_mechanics(mat_pp, wall_mm=2.2, undercut_y_mm=1.8, available_length_mm=8.5)
    assert mech_abs["strain_compliant"] is True
    assert mech_abs["bending_strain_pct"] <= mat_abs.allowable_strain_pct + 1e-6
    assert mech_abs["auto_adjusted"] is True
    assert mech_pp["bending_strain_pct"] <= mat_pp.allowable_strain_pct + 1e-6
    assert mech_pp["undercut_y_mm"] >= mech_abs["undercut_y_mm"]

    # Geometry check: cylinder enclosure + ribs + bosses + snaps
    cyl = from_manifold(m3d.Manifold.cylinder(52.0, 48.0, 44.0, 64, False))
    shell = _python_sdf_shell_fallback(cyl, wall_mm=2.2, voxel_mm=0.65, open_bottom=False)
    shell_man = to_manifold(shell)
    parting = extract_parting_surface(cyl, mode="planar", custom_z_mm=26.0)
    u_m, l_m, _ = split_along_parting_surface(shell_man, parting)
    clip = build_inner_clip_manifold(cyl, inset_mm=1.2)

    l_m, r_lo = synthesize_stiffening_ribs(l_m, cyl, clip, None, parting, is_upper=False, wall_mm=2.2, material=mat_abs)
    u_m, r_up = synthesize_stiffening_ribs(u_m, cyl, clip, None, parting, is_upper=True, wall_mm=2.2, material=mat_abs)
    assert r_lo["rib_wall_ratio"] <= 0.60 + 1e-6
    assert r_lo["sink_mark_compliant"] is True
    assert r_lo["ribs_added"] > 0 or r_up["ribs_added"] > 0

    l_m, u_m, b_meta = synthesize_injection_bosses(
        l_m, u_m, cyl, clip, None, parting, wall_mm=2.2, material=mat_abs, screw_size="M2.5", n_bosses=4
    )
    assert b_meta["bosses_placed"] >= 2
    assert b_meta["volcano_root_relief"] is True

    l_m, u_m, s_meta = synthesize_cantilever_snap_fits(
        l_m, u_m, cyl, clip, None, parting, wall_mm=2.2, material=mat_abs, boss_xy=b_meta["boss_xy_locations"], n_snaps=4
    )
    assert s_meta["snaps_placed"] >= 2
    assert s_meta["mechanics"]["strain_compliant"] is True
    assert (l_m ^ u_m).volume() < 0.05


def test_engineering_drawing_pdf_svg_dxf_and_parametric_script(tmp_path: Path) -> None:
    """#6: Full PDF + SVG + R2010 DXF layer verification + executable parametric CadQuery script."""
    # The revolved CAD concept omits the added lip and reveal. Use the finished mesh for the drawing.
    ves_prof = m3d.CrossSection([[[0.0, 0.0], [32.0, 0.0], [38.0, 35.0], [30.0, 75.0], [0.0, 75.0]]])
    ves_mesh = from_manifold(m3d.Manifold.revolve(ves_prof, 64))

    res = run_factory_dfm_pipeline(
        ves_mesh,
        out_dir=tmp_path / "ves_dfm",
        stem="test_vessel",
        material_name="PP",
        wall_mm=2.4,
        enforce_draft=False,
        parting_mode="planar",
        reveal_style="v_groove",
        auto_packaging=False,
        enable_ribs=False,
        enable_bosses=False,
        enable_snaps=False,
        generate_drawings=True,
        export_step=True,
        export_parametric=True,
    )

    assert res.verification["all_watertight"] is True
    assert res.verification["collision_free"] is True
    assert res.verification["step_valid"] is True
    assert res.report["ready_for_production"] is False and res.report["ready_for_tooling"] is False
    assert res.verification["step_solids"] == res.verification["step_expected_solids"] == 2
    assert res.verification["step_representation"] == "faceted_mesh_proxy"
    assert set(res.verification["step_volume_comparison"]) == {"Upper_Housing", "Lower_Housing"}
    assert res.verification["max_abs_step_volume_delta_pct"] is not None
    assert res.drawing_files["upper_housing"]["projection_method"] != "ocp_hlr"
    assert "SUPPLIER REVIEW ONLY" in Path(res.files["report_md"]).read_text(encoding="utf-8")

    # Verify PDF, SVG, DXF exist and ezdxf reads named layers cleanly
    up_dwg = res.drawing_files["upper_housing"]
    for key in ("pdf", "svg", "dxf", "preview_png"):
        p = Path(up_dwg[key])
        assert p.exists() and p.stat().st_size > 1000

    doc = ezdxf.readfile(up_dwg["dxf"])
    msp = doc.modelspace()
    layers_found = {e.dxf.layer for e in msp}
    for req_layer in ("VISIBLE", "SECTION_HATCH", "DIMENSIONS", "TITLEBLOCK"):
        assert req_layer in layers_found

    # Execute generated standalone parametric CadQuery script
    script_p = Path(res.files["parametric_script"])
    assert res.parametric_meta["parametric_tier"] == "native_analytical_revolved"
    proc = subprocess.run([sys.executable, str(script_p)], capture_output=True, text=True, check=False)
    assert proc.returncode == 0, f"Parametric script failed:\n{proc.stderr}"
    gen_step = script_p.parent / "test_vessel_parametric.step"
    assert gen_step.exists() and gen_step.stat().st_size > 2000


def test_review_drawing_labels(tmp_path: Path) -> None:
    from tripo_prod.drawing_2d import generate_engineering_drawing

    mesh = from_manifold(m3d.Manifold.cube([48, 40, 35], True) - m3d.Manifold.cube([42, 34, 29], True))
    result = generate_engineering_drawing(
        mesh, out_prefix=tmp_path / "review", part_name="shell", part_number="SH1",
        material=get_injection_material("ABS"), wall_mm=2.2,
        dfm_summary={"lip_groove_applied": False, "snap_strain_pct": 4.2},
    )
    texts = [e.dxf.text for e in ezdxf.readfile(result["dxf"]).modelspace().query("TEXT")]
    assert any("X WALL t=3.00" in t for t in texts)
    assert any("SNAP STRAIN=4.20% > 2.5%" in t for t in texts)
    assert not any("DETAIL B" in t for t in texts)
    assert any("SUPPLIER REVIEW ONLY" in t for t in texts)
    assert "SUPPLIER REVIEW ONLY" in Path(result["svg"]).read_text(encoding="utf-8")


def test_dual_cone_b_side_draft_and_physical_slider_merging(tmp_path: Path) -> None:
    """v0.5: Dual-cone spherical erosion keeps both A-surface and B-side zero-draft < 10%, and merges side sliders."""
    # Stepped cylinder + twin closely spaced pockets on +X side
    cyl = m3d.Manifold.cylinder(84.0, 40.0, 40.0, 64, False)
    raw = from_manifold(cyl)
    res = run_factory_dfm_pipeline(
        raw,
        out_dir=tmp_path / "dual_cone_cyl",
        stem="dual_cone_cyl",
        material_name="PC_ABS",
        wall_mm=2.2,
        draft_deg=2.2,
        enforce_draft=True,
        parting_mode="planar",
        reveal_style="v_groove",
        add_lip_groove=True,
        auto_packaging=False,
        enable_ribs=False,
        enable_bosses=False,
        enable_snaps=False,
        generate_drawings=False,
        export_step=False,
        export_parametric=False,
    )
    assert res.report["draft_reconstruction"]["core_method"] == "dual_cone_drafted_core"
    assert res.report["parting"]["lip_groove"]["lip_groove_applied"] is True
    assert res.report["draft_post_upper"]["surface_split"]["a_surface_zero_draft_pct"] < 5.0
    assert res.report["draft_post_upper"]["surface_split"]["b_side_zero_draft_pct"] < 10.0
    assert res.report["draft_post_lower"]["surface_split"]["b_side_zero_draft_pct"] < 10.0

    # Side undercut pocket slider clustering check (should merge cleanly into 1..2 physical sliders)
    pocket = m3d.Manifold.cylinder(14.0, 6.5, 6.5, 32, True).rotate([0.0, 90.0, 0.0]).translate([36.0, 0.0, 42.0])
    m_uc = from_manifold(cyl - pocket)
    aud_uc = analyze_draft_and_undercuts(m_uc, min_draft_deg=1.5)
    assert 1 <= len(aud_uc.sliders) <= 2


def test_nonconvex_l_shape_parting_and_swept_lip_groove(tmp_path: Path) -> None:
    """v0.5: True non-convex L-shaped housing splits along exterior contour loop with 100% swept lip-groove."""
    bar_x = m3d.Manifold.cube([110.0, 40.0, 46.0], False).translate([-55.0, -45.0, 0.0])
    bar_y = m3d.Manifold.cube([40.0, 95.0, 46.0], False).translate([-55.0, -45.0, 0.0])
    l_solid = from_manifold(bar_x + bar_y)

    res = run_factory_dfm_pipeline(
        l_solid,
        out_dir=tmp_path / "l_shape_dfm",
        stem="l_shape_dfm",
        material_name="ABS",
        wall_mm=2.2,
        draft_deg=2.0,
        enforce_draft=True,
        parting_mode="silhouette",
        reveal_style="v_groove",
        add_lip_groove=True,
        auto_packaging=False,
        enable_ribs=True,
        enable_bosses=True,
        enable_snaps=False,
        generate_drawings=False,
        export_step=False,
        export_parametric=False,
    )
    assert res.verification["all_watertight"] is True
    assert res.verification["all_single_component"] is True
    assert res.verification["collision_free"] is True
    assert res.report["parting"]["lip_groove"]["lip_groove_applied"] is True
    assert res.report["parting"]["reveal"]["reveal_applied"] is True
    assert res.report["injection_dfm"]["ribs_lower"].get("intersection_coring_nodes", 0) >= 1


def test_free_beam_snap_dynamic_port_avoidance_tonnage_and_jis_drawing(tmp_path: Path) -> None:
    """v0.5: Verify free-beam snap relief slot, +X dynamic port avoidance, clamping tonnage & JIS 3rd-angle Detail B."""
    cyl = from_manifold(m3d.Manifold.cylinder(60.0, 48.0, 44.0, 64, False))
    spec = PackagingSpec(
        product_name="port_avoid_test",
        components=[
            InternalComponent(
                name="main_pcb",
                kind="pcb",
                center_mm=[0.0, 0.0, 10.0],
                size_mm=[44.0, 32.0, 1.6],
                keepout_top_mm=3.5,
                mount_holes_xy=[[-16.0, -10.0], [16.0, -10.0], [16.0, 10.0], [-16.0, 10.0]],
            )
        ],
        ports=[
            PortCutout(
                name="east_usb_c",
                shape="stadium",
                center_mm=[46.0, 0.0, 12.0],
                normal=[1.0, 0.0, 0.0],
                width_mm=9.2,
                height_mm=3.4,
                depth_mm=18.0,
                bevel_mm=0.5,
            )
        ],
    )
    res = run_factory_dfm_pipeline(
        cyl,
        out_dir=tmp_path / "jis_ton_test",
        stem="jis_ton_test",
        material_name="PC_ABS",
        wall_mm=2.2,
        enforce_draft=True,
        parting_mode="planar",
        reveal_style="v_groove",
        add_lip_groove=True,
        packaging_spec=spec,
        enable_ribs=True,
        enable_bosses=True,
        enable_snaps=True,
        generate_drawings=True,
        export_step=False,
        export_parametric=False,
        projection_angle="third_angle",
    )
    snaps = res.report["injection_dfm"]["snaps"]
    assert snaps["snaps_placed"] >= 2
    assert snaps["free_beam_verified"] is True
    assert snaps["port_avoidance_mode"] == "dynamic_3d"
    # None of placed snaps should sit directly inside the +X east_usb_c zone
    for sx, sy in snaps["snap_xy_locations"]:
        assert not (sx > 34.0 and abs(sy) < 8.0), f"Snap collided with +X port at ({sx}, {sy})"

    ton = res.report["mold_tonnage"]
    assert ton["clamping_tonnage_t"] > 10.0
    dwg_lo = res.drawing_files["lower_housing"]
    assert dwg_lo["projection_angle"] == "third_angle"
    doc = ezdxf.readfile(dwg_lo["dxf"])
    texts = [e.dxf.text for e in doc.modelspace() if e.dxftype() == "TEXT"]
    assert any("DETAIL B" in t for t in texts)
    assert any("THIRD ANGLE" in t for t in texts)
    assert any("TON" in t for t in texts)


def test_elongated_pcb_xy_orientation_and_non_z_pull_axis_packaging_sync(tmp_path: Path) -> None:
    """v0.6.2: Verify +Z PCB placement keeps X/Y alignment and explicit PackagingSpec transforms with pull_axis."""
    from tripo_prod.packaging import auto_generate_packaging_spec

    # 1. Elongated X-wide enclosure (112 x 48 x 42 mm)
    wide_box = from_manifold(m3d.Manifold.cube([112.0, 48.0, 42.0], False).translate([-56.0, -24.0, 0.0]))
    spec_auto = auto_generate_packaging_spec(wide_box, wall_mm=2.2, product_name="wide_box")
    comp_mans = build_component_manifolds(spec_auto)
    pcb_ext = from_manifold(comp_mans["main_pcb"][0]).extents
    assert pcb_ext[0] > pcb_ext[1], f"PCB was rotated 90 deg in XY: extents={pcb_ext.tolist()}"

    res1 = run_factory_dfm_pipeline(
        wide_box,
        out_dir=tmp_path / "wide_box_dfm",
        stem="wide_box",
        material_name="PC_ABS",
        wall_mm=2.2,
        enforce_draft=False,
        parting_mode="planar",
        auto_packaging=True,
        enable_ribs=False,
        enable_bosses=False,
        enable_snaps=False,
        generate_drawings=False,
        export_step=False,
        export_parametric=False,
    )
    assert res1.packaging_audit["all_hard_collision_free"] is True
    assert res1.report["injection_dfm"]["packaging_features"]["standoffs_built"] == 4

    # 2. Non-Z pull_axis="x" with explicit product-frame PackagingSpec must sync into mold coordinates
    side_box = from_manifold(m3d.Manifold.cube([44.0, 62.0, 96.0], False).translate([-22.0, -31.0, 0.0]))
    spec_explicit = PackagingSpec(
        product_name="side_pull_box",
        components=[
            InternalComponent(
                name="core_module",
                kind="box",
                center_mm=[0.0, 0.0, 48.0],
                size_mm=[24.0, 32.0, 36.0],
                clearance_mm=1.0,
            )
        ],
        ports=[
            PortCutout(
                name="front_y_port",
                shape="stadium",
                center_mm=[0.0, 31.0, 48.0],
                normal=[0.0, 1.0, 0.0],
                width_mm=10.0,
                height_mm=4.0,
                depth_mm=16.0,
                bevel_mm=0.4,
            )
        ],
    )
    res2 = run_factory_dfm_pipeline(
        side_box,
        out_dir=tmp_path / "side_pull_dfm",
        stem="side_pull",
        material_name="ABS",
        wall_mm=2.2,
        pull_axis="x",
        enforce_draft=False,
        parting_mode="planar",
        packaging_spec=spec_explicit,
        enable_ribs=False,
        enable_bosses=False,
        enable_snaps=False,
        generate_drawings=False,
        export_step=False,
        export_parametric=False,
    )
    assert res2.report["version"] == __version__
    assert "world_to_mold_matrix" in res2.report["mold_tonnage"]
    assert res2.packaging_audit["component_count"] == 1
    assert res2.packaging_audit["all_hard_collision_free"] is True
    assert len(res2.report["injection_dfm"]["packaging_features"]["ports_cut"]) == 1


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as td:
        tp = Path(td)
        test_review_drawing_labels(tp)
        print("PASS test_review_drawing_labels")
        test_draft_audit_and_envelope_reconstruction()
        print("PASS test_draft_audit_and_envelope_reconstruction")
        test_packaging_standoffs_ports_and_zero_collision()
        print("PASS test_packaging_standoffs_ports_and_zero_collision")
        test_nonplanar_parting_and_reveal_groove()
        print("PASS test_nonplanar_parting_and_reveal_groove")
        test_injection_ribs_volcano_bosses_and_snap_strain()
        print("PASS test_injection_ribs_volcano_bosses_and_snap_strain")
        test_engineering_drawing_pdf_svg_dxf_and_parametric_script(tp)
        print("PASS test_engineering_drawing_pdf_svg_dxf_and_parametric_script")
        test_dual_cone_b_side_draft_and_physical_slider_merging(tp)
        print("PASS test_dual_cone_b_side_draft_and_physical_slider_merging")
        test_nonconvex_l_shape_parting_and_swept_lip_groove(tp)
        print("PASS test_nonconvex_l_shape_parting_and_swept_lip_groove")
        test_free_beam_snap_dynamic_port_avoidance_tonnage_and_jis_drawing(tp)
        print("PASS test_free_beam_snap_dynamic_port_avoidance_tonnage_and_jis_drawing")
        test_elongated_pcb_xy_orientation_and_non_z_pull_axis_packaging_sync(tp)
        print("PASS test_elongated_pcb_xy_orientation_and_non_z_pull_axis_packaging_sync")

