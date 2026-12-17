"""Unit tests covering v1.2 Product-Semantic BOM Splitting & Track C/D routing."""

from __future__ import annotations

from pathlib import Path
import tempfile
from typing import List

import manifold3d as m3d
import numpy as np
import trimesh

from tripo_prod.assembly import design_and_verify_assembly
from tripo_prod.factory_pipeline import run_factory_dfm_pipeline
from tripo_prod.preprocess import from_manifold
from tripo_prod.product_split import PRODUCT_TYPES, segment_production_parts


def _make_synthetic_headphones(tilted: bool = False) -> trimesh.Trimesh:
    """Synthetic canonical headphones: arched headband + left/right earcups + yoke arms."""
    parts: List[m3d.Manifold] = []
    # Arch band above Z=85 up to Z=185 across X in [-76, +76]
    thetas = np.linspace(0.0, np.pi, 22)
    pts = np.column_stack([74.0 * np.cos(thetas), np.zeros_like(thetas), 92.0 + 88.0 * np.sin(thetas)])
    for i in range(len(pts) - 1):
        p0, p1 = pts[i], pts[i + 1]
        d = p1 - p0
        seg_len = float(np.linalg.norm(d))
        mid = 0.5 * (p0 + p1)
        cyl = m3d.Manifold.cylinder(seg_len + 8.0, 9.0, 9.0, 20, center=True)
        axis = d / max(seg_len, 1e-9)
        z_ax = np.array([0.0, 0.0, 1.0])
        v = np.cross(z_ax, axis)
        c = float(np.dot(z_ax, axis))
        if np.linalg.norm(v) < 1e-6:
            rot = np.eye(3) if c > 0 else np.diag([1.0, -1.0, -1.0])
        else:
            vx = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]], dtype=np.float64)
            rot = np.eye(3) + vx + (vx @ vx) * (1.0 / (1.0 + c))
        mat = np.zeros((3, 4), dtype=np.float64)
        mat[:, :3] = rot
        mat[:, 3] = mid
        parts.append(cyl.transform(mat.tolist()))

    # Left and right earcup assemblies (cup cylinders centered around |x|=56, Z=45, oriented along X, plus outer yoke stub)
    for sx in (-1.0, 1.0):
        # Rotate cylinder Z axis -> +X (cup spanning ~[-72, -32] / [+32, +72], Z=15..75)
        cup = (
            m3d.Manifold.cylinder(42.0, 30.0, 28.0, 36, center=True)
            .rotate([0.0, 90.0, 0.0])
            .translate([sx * 52.0, 0.0, 45.0])
        )
        if tilted:
            # A 14 mm deep ear opening on the inward face, with the entire cup tilted.
            blank = m3d.Manifold.cylinder(40, 33, 33, 48, center=True)
            recess = m3d.Manifold.cylinder(18, 18, 18, 48, center=True).translate([0, 0, 15])
            cup = (blank - recess).rotate([0, -sx * 65, 0]).translate([sx * 52, 0, 45])
        # Outer yoke bridging outer face of cup (|x|=72) up to arch base (Z=94, |x|=74)
        yoke = m3d.Manifold.cube([11.0, 16.0, 46.0], center=True).translate([sx * 72.5, 0.0, 74.0])
        parts.extend([cup, yoke])

    acc = parts[0]
    for p in parts[1:]:
        acc = acc + p
    tm = from_manifold(acc)
    tm.apply_translation([0.0, 0.0, -float(tm.bounds[0, 2])])
    return tm


def _make_synthetic_perforated_lamp() -> trimesh.Trimesh:
    """Synthetic Voronoi-like perforated lamp: pedestal + lower dish + hollow perforated dome + central socket stem."""
    # Pedestal + flared dish Z=0..50
    base = m3d.Manifold.cylinder(22.0, 38.0, 26.0, 48, center=False)
    flare = m3d.Manifold.cylinder(32.0, 26.0, 52.0, 48, center=False).translate([0.0, 0.0, 20.0])
    # Inner central bulb stem from Z=20..116 (radius 8mm)
    stem = m3d.Manifold.cylinder(96.0, 8.0, 8.0, 24, center=False).translate([0.0, 0.0, 20.0])
    # Outer thick-walled perforated dome shell Z=48..160
    outer = m3d.Manifold.cylinder(112.0, 52.0, 38.0, 48, center=False).translate([0.0, 0.0, 48.0])
    inner = m3d.Manifold.cylinder(108.0, 45.0, 31.0, 48, center=False).translate([0.0, 0.0, 46.0])
    dome = outer - inner
    # Punch >= 6 radial perforation holes cleanly above Z=64mm (leaving lower Z=48..60 solid collar)
    for k in range(8):
        ang_deg = k * 45.0
        hole = (
            m3d.Manifold.cylinder(120.0, 11.0, 11.0, 20, center=True)
            .rotate([0.0, 90.0, ang_deg])
            .translate([0.0, 0.0, 96.0 + (k % 2) * 20.0])
        )
        dome = dome - hole
    # Cap dome top softly
    top_cap = m3d.Manifold.cylinder(8.0, 38.0, 28.0, 48, center=False).translate([0.0, 0.0, 152.0])
    full = base + flare + stem + dome + top_cap
    return from_manifold(full)


def _make_synthetic_kettle() -> trimesh.Trimesh:
    """Synthetic electric kettle: power_base + frustum kettle_body + spout (-X) + D-handle (+X) + stepped lid."""
    pbase = m3d.Manifold.cylinder(22.0, 62.0, 58.0, 48, center=False)
    neck_ring = m3d.Manifold.cylinder(4.0, 50.0, 54.0, 48, center=False).translate([0.0, 0.0, 20.0])
    body = m3d.Manifold.cylinder(130.0, 58.0, 42.0, 48, center=False).translate([0.0, 0.0, 23.0])
    lid = m3d.Manifold.cylinder(12.0, 35.0, 30.0, 48, center=False).translate([0.0, 0.0, 152.0])
    knob = m3d.Manifold.cylinder(12.0, 9.0, 11.0, 24, center=False).translate([0.0, 0.0, 163.0])

    # D-handle strictly on +X side between Z=62..135
    h_arm_lo = m3d.Manifold.cube([34.0, 14.0, 12.0], center=False).translate([48.0, -7.0, 62.0])
    h_arm_hi = m3d.Manifold.cube([40.0, 14.0, 12.0], center=False).translate([42.0, -7.0, 126.0])
    h_grip = m3d.Manifold.cube([14.0, 14.0, 76.0], center=False).translate([72.0, -7.0, 62.0])

    # Gooseneck spout strictly on -X side extending to -108mm
    sp1 = m3d.Manifold.cylinder(52.0, 8.0, 7.0, 24, center=True).rotate([0.0, -52.0, 0.0]).translate([-66.0, 0.0, 72.0])
    sp2 = m3d.Manifold.cylinder(56.0, 7.0, 6.0, 24, center=True).rotate([0.0, -18.0, 0.0]).translate([-92.0, 0.0, 114.0])
    sp3 = m3d.Manifold.cylinder(22.0, 6.0, 5.5, 24, center=True).rotate([0.0, -45.0, 0.0]).translate([-102.0, 0.0, 144.0])

    full = pbase + neck_ring + body + lid + knob + h_arm_lo + h_arm_hi + h_grip + sp1 + sp2 + sp3
    return from_manifold(full)


def test_1_headphones_semantic_bom() -> None:
    mesh = _make_synthetic_headphones()
    res = segment_production_parts(mesh, "over_ear_headphones")
    assert not res.fallback, f"Headphones fell back unexpectedly: {res.notes}"
    names = [p.name for p in res.parts]
    assert set(names) == {
        "headband",
        "earcup_shell_L",
        "earcup_shell_R",
        "ear_cushion_L",
        "ear_cushion_R",
    }, f"Unexpected parts: {names}"
    hb = next(p for p in res.parts if p.name == "headband")
    assert hb.mesh.is_watertight
    assert len(hb.mesh.split(only_watertight=False)) == 1
    # Headband must span BOTH sides across X=0 intact (never cut at crown!)
    assert hb.mesh.bounds[0, 0] < -40.0 and hb.mesh.bounds[1, 0] > 40.0
    # Cushions smaller than rigid outer shells & ineligible for rigid tooling
    sh_l = next(p for p in res.parts if p.name == "earcup_shell_L")
    cu_l = next(p for p in res.parts if p.name == "ear_cushion_L")
    assert cu_l.mesh.volume < sh_l.mesh.volume
    assert cu_l.track_d_eligible is False


def test_2_perforated_lamp_genus_preserved() -> None:
    mesh = _make_synthetic_perforated_lamp()
    res = segment_production_parts(mesh, "perforated_lamp")
    assert not res.fallback
    names = [p.name for p in res.parts]
    assert set(names) == {"lamp_base", "lattice_shade"}, f"Expected 2 parts, got {names}"
    base = next(p for p in res.parts if p.name == "lamp_base")
    shade = next(p for p in res.parts if p.name == "lattice_shade")
    assert np.isclose(base.mesh.volume + shade.mesh.volume, mesh.volume, rtol=1e-6)
    assert len(shade.mesh.split(only_watertight=False)) == 1
    assert len(base.mesh.split(only_watertight=False)) == 1
    # Stem stays inside lamp_base (upper extent inside hollow shade exceeds shade bottom!)
    assert base.mesh.bounds[1, 2] > shade.mesh.bounds[0, 2] + 15.0
    # Shade genus check via Euler characteristic: V - E + F = 2*(1 - g) -> g = 1 - chi/2
    v = len(shade.mesh.vertices)
    e = len(shade.mesh.edges_unique)
    f = len(shade.mesh.faces)
    genus = int(round(1.0 - (v - e + f) / 2.0))
    assert genus >= 6, f"Perforated shade lost holes: genus={genus}"


def test_3_kettle_keeps_spout_on_body() -> None:
    mesh = _make_synthetic_kettle()
    res = segment_production_parts(mesh, "electric_kettle")
    assert not res.fallback
    names = [p.name for p in res.parts]
    assert set(names) == {"power_base", "kettle_body", "kettle_lid", "kettle_handle"}, f"Got {names}"
    body = next(p for p in res.parts if p.name == "kettle_body")
    # Spout tip (-X extreme) must belong intact to kettle_body!
    assert abs(float(body.mesh.bounds[0, 0]) - float(mesh.bounds[0, 0])) < 1.5


def test_4_handheld_console_clamshell_and_track_d(tmp_path: Path) -> None:
    # Wide rounded slab (220mm wide X, 34mm deep Y, 90mm high Z)
    slab = m3d.Manifold.cube([220.0, 34.0, 90.0], center=True).translate([0.0, 0.0, 45.0])
    mesh = from_manifold(slab)
    res_s = segment_production_parts(mesh, "handheld_console")
    assert not res_s.fallback
    assert [p.name for p in res_s.parts] == ["console_front_shell", "console_rear_shell"]

    res_d = run_factory_dfm_pipeline(
        mesh,
        out_dir=tmp_path / "console_d",
        stem="console",
        product_type="handheld_console",
        generate_drawings=True,
        export_step=True,
        export_parametric=False,
        auto_packaging=False,
    )
    assert res_d.report["factory_mode"] == "enclosure_groups"
    assert res_d.verification["step_valid"] is True
    grp0 = res_d.report["enclosure_groups"][0]
    assert tuple(round(v, 2) for v in grp0["pull_axis"]) == (0.0, 1.0, 0.0)


def test_5_helmet_monolithic_and_track_d_solid_mode(tmp_path: Path) -> None:
    outer = m3d.Manifold.sphere(95.0, 36)
    inner = m3d.Manifold.sphere(88.0, 36)
    cut_bot = m3d.Manifold.cube([240.0, 240.0, 120.0], center=True).translate([0.0, 0.0, -60.0])
    dome = (outer - inner) - cut_bot
    mesh = from_manifold(dome)
    mesh.apply_translation([0.0, 0.0, -float(mesh.bounds[0, 2])])

    res_c = design_and_verify_assembly(
        mesh,
        out_dir=tmp_path / "helmet_c",
        stem="helmet",
        product_type="safety_helmet",
        split_intent="production",
        run_slicer=False,
        export_step=True,
        generate_coupon=False,
    )
    assert len(res_c.parts) == 1
    assert res_c.parts[0].role == "helmet_shell"
    assert res_c.bom["assembly_mode"] == "product_semantic_single_part"

    res_d = run_factory_dfm_pipeline(
        mesh,
        out_dir=tmp_path / "helmet_d",
        stem="helmet",
        product_type="safety_helmet",
        generate_drawings=True,
        export_step=True,
        export_parametric=False,
    )
    assert res_d.report["factory_mode"] == "solid_part_mold_analysis"
    assert res_d.verification["step_valid"] is True
    upper_lower = [p.name for p in (tmp_path / "helmet_d").rglob("*") if "Upper_Housing" in p.name or "Lower_Housing" in p.name]
    assert not upper_lower, f"Solid mode must never create Upper/Lower housing files: {upper_lower}"


def test_6_figurine_two_islands_uncut() -> None:
    s1 = m3d.Manifold.sphere(28.0, 28).translate([0.0, -30.0, 32.0])
    s2 = m3d.Manifold.sphere(22.0, 28).translate([0.0, 25.0, 24.0])
    mesh = from_manifold(s1 + s2)
    res = segment_production_parts(mesh, "figurine")
    assert not res.fallback
    assert [p.name for p in res.parts] == ["figure_island_1", "figure_island_2"]
    tot = float(sum(p.mesh.volume for p in res.parts))
    assert abs(tot - float(mesh.volume)) <= 0.01 * float(mesh.volume)
    assert all(p.track_d_eligible is False for p in res.parts)


def test_7_product_types_registry_and_print_intent(tmp_path: Path) -> None:
    assert "generic" in PRODUCT_TYPES and "figurine" in PRODUCT_TYPES and "toy_tumbler" in PRODUCT_TYPES
    outer = m3d.Manifold.sphere(105.0, 32)
    inner = m3d.Manifold.sphere(98.0, 32)
    cut_bot = m3d.Manifold.cube([260.0, 260.0, 140.0], center=True).translate([0.0, 0.0, -70.0])
    mesh = from_manifold((outer - inner) - cut_bot)
    mesh.apply_translation([0.0, 0.0, -float(mesh.bounds[0, 2])])
    # Exceeds bambu_a1_mini 180mm bed -> split_intent="print" triggers print_only_seams
    res_p = design_and_verify_assembly(
        mesh,
        out_dir=tmp_path / "helmet_print",
        stem="helmet_print",
        printer_name="bambu_a1_mini",
        product_type="safety_helmet",
        split_intent="print",
        run_slicer=False,
        export_step=False,
        generate_coupon=False,
    )
    assert len(res_p.parts) >= 2
    assert all("_print_" in p.role for p in res_p.parts)


def test_8_figurine_preserves_voids_and_small_solids() -> None:
    shell = m3d.Manifold.cube([100.0] * 3, center=True) - m3d.Manifold.cube([90.0] * 3, center=True)
    small = m3d.Manifold.cube([10.0] * 3).translate([80.0, 0.0, 0.0])
    tetra = m3d.Manifold.tetrahedron().scale([20.0] * 3).translate([-90.0, 0.0, 0.0])
    res = segment_production_parts(from_manifold(shell + small + tetra), "figurine")
    assert not res.fallback and len(res.parts) == 3, res.notes
    assert np.allclose([p.mesh.volume for p in res.parts], [shell.volume(), tetra.volume(), small.volume()])
    assert all(p.mesh.is_volume for p in res.parts)
    helmet = segment_production_parts(from_manifold(shell), "safety_helmet")
    assert not helmet.fallback and np.isclose(helmet.parts[0].mesh.volume, shell.volume())


def test_9_ambiguous_cut_does_not_drop_islands() -> None:
    slab = m3d.Manifold.cube([100.0] * 3, center=True)
    other = m3d.Manifold.cube([80.0] * 3, center=True).translate([130.0, 0.0, 0.0])
    res = segment_production_parts(from_manifold(slab + other), "handheld_console")
    assert res.fallback and not res.parts and res.notes


def test_10_dock_repeated_roles_have_unique_names() -> None:
    tower = m3d.Manifold.cube([10.0, 15.0, 90.0], center=True)
    dock = tower.translate([-45, 0, 45]) + tower.translate([25, 0, 45]) + tower.translate([45, 0, 45])
    res = segment_production_parts(from_manifold(dock), "docking_station")
    assert not res.fallback and len({p.name for p in res.parts}) == 3
    assert len({p.part_id for p in res.parts}) == 3


def test_11_tilted_ear_cushions_are_rings(tmp_path: Path) -> None:
    mesh = _make_synthetic_headphones(tilted=True)
    res = segment_production_parts(mesh, "over_ear_headphones")
    assert not res.fallback, res.notes
    pads = [p.mesh for p in res.parts if p.role == "foam_cushion"]
    assert len(pads) == 2
    assert all(p.euler_number == 0 for p in pads), [p.euler_number for p in pads]
    assert np.isclose(pads[0].volume, pads[1].volume, rtol=0.02)
    assembly = design_and_verify_assembly(
        mesh, tmp_path / "tilted", product_type="over_ear_headphones",
        run_slicer=False, export_step=False, generate_coupon=False,
    )
    assert assembly.verification.deadlock_free_sequence and assembly.verification.all_sweeps_pass
    pad_ids = {p.part_id for p in assembly.parts if p.role.startswith("ear_cushion_")}
    mounts = [j for j in assembly.joints if j.child_part_id in pad_ids]
    assert len(mounts) == 2 and all(j.joint_type == "flush_seam" for j in mounts)
    assert all(abs(j.insertion_axis[1]) > 0.9 for j in mounts)


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as td:
        tp = Path(td)
        test_1_headphones_semantic_bom()
        print("PASS test_1_headphones_semantic_bom")
        test_2_perforated_lamp_genus_preserved()
        print("PASS test_2_perforated_lamp_genus_preserved")
        test_3_kettle_keeps_spout_on_body()
        print("PASS test_3_kettle_keeps_spout_on_body")
        test_4_handheld_console_clamshell_and_track_d(tp)
        print("PASS test_4_handheld_console_clamshell_and_track_d")
        test_5_helmet_monolithic_and_track_d_solid_mode(tp)
        print("PASS test_5_helmet_monolithic_and_track_d_solid_mode")
        test_6_figurine_two_islands_uncut()
        print("PASS test_6_figurine_two_islands_uncut")
        test_7_product_types_registry_and_print_intent(tp)
        print("PASS test_7_product_types_registry_and_print_intent")
        test_8_figurine_preserves_voids_and_small_solids()
        print("PASS test_8_figurine_preserves_voids_and_small_solids")
        test_9_ambiguous_cut_does_not_drop_islands()
        print("PASS test_9_ambiguous_cut_does_not_drop_islands")
        test_10_dock_repeated_roles_have_unique_names()
        print("PASS test_10_dock_repeated_roles_have_unique_names")
        test_11_tilted_ear_cushions_are_rings(tp)
        print("PASS test_11_tilted_ear_cushions_are_rings")
