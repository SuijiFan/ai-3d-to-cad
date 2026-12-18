"""Regression checks for optional outputs in product-semantic DFM."""

import json
from pathlib import Path
import tempfile
from types import SimpleNamespace

import cadquery as cq
import ezdxf
import manifold3d as m3d
import trimesh

from tripo_prod import factory_pipeline as dfm


def test_product_no_step() -> None:
    mesh = trimesh.creation.box([110, 24, 54])
    mesh.apply_translation([0, 0, 27])
    with tempfile.TemporaryDirectory() as td:
        for product in ("handheld_console", "figurine"):
            out_dir = Path(td) / product
            result = dfm.run_factory_dfm_pipeline(
                mesh, out_dir, stem=product, product_type=product, export_step=False,
                generate_drawings=False, export_parametric=False,
            )
            report = json.loads((out_dir / "factory_dfm_report.json").read_text(encoding="utf-8"))
            assert report["verification"] == result.verification
            assert report["ready_for_production"] is False and report["ready_for_tooling"] is False
            assert "SUPPLIER REVIEW ONLY" in (out_dir / "factory_dfm_report.md").read_text(encoding="utf-8")
            assert result.verification["step_expected_solids"] is None
            assert result.verification["step_representation"] is None
            assert result.verification["step_valid"] is None
            assert result.verification["step_solids"] is None
            assert result.verification["packaging_collision_free"] is None
            assert result.verification["drawings_count"] == 0
            assert not list(out_dir.rglob("*.step"))
            if product == "figurine":
                assert report["production_parts"][0]["tonnage_t"] is None
                assert report["verification"]["collision_free"] is None
            else:
                assert report["enclosure_groups"][0]["step_solids"] is None
                assert report["verification"]["collision_free"] is True


def test_missing_step_and_secondary_group_failure() -> None:
    checks = dict(
        all_watertight=True, all_single_component=True, has_hollow_cavity=True, overmold_pads=0,
        base_body_count=1, upper_body_count=1, lower_body_count=1,
        max_collision_mm3=0.0, collision_free=True, step_valid=True, step_solids=2, drawings_count=2,
    )
    first = SimpleNamespace(verification=checks, packaging_audit={})
    second = SimpleNamespace(
        verification=dict(checks, max_collision_mm3=0.6, collision_free=False, packaging_collision_free=False),
        packaging_audit={"component_count": 1},
    )
    merged = dfm._production_verification([first, second], [], True)
    assert merged["upper_body_count"] == 2 and merged["lower_body_count"] == 2
    assert merged["collision_free"] is False and merged["max_collision_mm3"] == 0.6
    assert merged["packaging_collision_free"] is False
    assert merged["step_valid"] is False  # STEP missing the internal component
    assert merged["step_expected_solids"] == 5
    second.verification["step_solids"] = 4
    assert dfm._production_verification([second], [], True)["step_valid"] is False
    single = dict(watertight=True, single_component=True, drawing={}, step_valid=None, step_solids=None)
    assert dfm._production_verification([first], [single], True)["step_valid"] is False
    single.update(step_valid=True, step_solids=1)
    complete = dfm._production_verification([first], [single], True)
    assert complete["step_valid"] is True and complete["step_solids"] == 3


def test_step_proxy_reports_drift_and_incomplete_export() -> None:
    with tempfile.TemporaryDirectory() as td:
        path = Path(td) / "check.step"
        assembly = cq.Assembly(name="sample")
        assembly.add(cq.Solid.makeBox(10, 10, 10), name="base")
        assembly.export(str(path), exportType="STEP")
        sources = {"base": trimesh.creation.box([10, 10, 5])}
        valid, count, rows = dfm._step_readback(path, assembly, sources)
        assert valid and count == 1
        assert abs(rows["base"]["delta_pct"] - 100) < 1e-6
        sources["missing"] = trimesh.creation.box([4, 4, 4])
        valid, count, rows = dfm._step_readback(path, assembly, sources)
        assert not valid and count == 1 and "missing" not in rows


def test_semantic_process_requires_matching_resin() -> None:
    mat = dfm.get_injection_material("PC_ABS")
    for process, material, match in (
        ("injection_molding", "ABS_PC", True),
        ("injection_molding", "SUS304_PP", False),
        ("injection_molding", "PP", False),
        ("cnc_or_molding", "Aluminum_or_ABS", False),
        ("ceramic_slip_cast_or_injection", "Ceramic_or_PP", False),
        ("machined_insert_and_molding", "PC_ABS", False),
    ):
        part = SimpleNamespace(process=process, material=material)
        assert dfm._matches_resin(part, mat) is match


def test_tonnage_matches_recommended_axis() -> None:
    mesh = trimesh.creation.box([24, 110, 80])
    mat = dfm.get_injection_material("PC_ABS")
    with tempfile.TemporaryDirectory() as td:
        part = dfm.analyze_single_part_mold(mesh, mat, Path(td), "part", export_step=False)
        texts = [e.dxf.text for e in ezdxf.readfile(part["files"]["drawing_dxf"]).modelspace().query("TEXT")]
        assert any("MOLD PULL AXIS: +X / -X" in t and "CLAMP >=" in t for t in texts)
    assert part["pull_axis"] == [1, 0, 0]
    expected = dfm.evaluate_pull_direction_and_tonnage(
        mesh, pull_axis=part["pull_axis"], cavity_pressure_mpa=mat.cavity_pressure_mpa,
    )
    assert part["tonnage_t"] == expected["clamping_tonnage_t"]
    assert part["projected_area_cm2"] == expected["projected_area_cm2"]


def test_hollow_figure_step_and_horizontal_drawing() -> None:
    outer = m3d.Manifold.cube([24, 110, 80], center=True)
    inner = m3d.Manifold.cube([14, 100, 70], center=True)
    mesh = dfm.from_manifold(outer - inner)
    with tempfile.TemporaryDirectory() as td:
        result = dfm.run_factory_dfm_pipeline(
            mesh, Path(td), stem="hollow", product_type="figurine", export_parametric=False,
        )
        part = result.report["production_parts"][0]
        assert result.verification["all_single_component"] is True
        assert result.verification["step_valid"] is True
        assert result.verification["step_expected_solids"] == 1
        assert result.verification["step_representation"] == "faceted_mesh_proxy"
        assert result.verification["max_abs_step_volume_delta_pct"] < .001
        assert part["step_volume_comparison"][part["name"]]["step_mm3"] > 0
        assert part["analysis_scope"] == "geometry_only"
        assert part["slider_count"] is None
        solid = cq.importers.importStep(part["files"]["step"]).val()
        assert len(solid.Solids()) == 1 and len(solid.Shells()) == 2
        assert abs(solid.Volume() - mesh.volume) < 1e-4
        texts = [e.dxf.text for e in ezdxf.readfile(part["files"]["drawing_dxf"]).modelspace().query("TEXT")]
        assert part["pull_axis"] == [0, 1, 0]
        assert any("+Y / -Y" in t for t in texts)
        assert any("REFERENCE ONLY" in t for t in texts)
        assert any("SUPPLIER REVIEW ONLY" in t for t in texts)
        assert not any("ISO 2768" in t or "SLIDERS" in t for t in texts)
        assert not any("CLAMP >=" in t or "SHRINKAGE COMP" in t or "DETAIL B" in t for t in texts)


def test_enclosure_union_retains_all_material_or_declines() -> None:
    block = m3d.Manifold.cube([40, 40, 40], center=True)
    hollow = block - m3d.Manifold.cube([20, 20, 20], center=True)
    members = [SimpleNamespace(mesh=dfm.from_manifold(s)) for s in (block, hollow, block.translate([55, 0, 0]))]
    assert dfm._union_production_group(members[1:2]) is None
    assert dfm._union_production_group(members[::2]) is None
    halves = [SimpleNamespace(mesh=dfm.from_manifold(h)) for h in block.split_by_plane([0, 1, 0], 0)]
    assert abs(dfm._union_production_group(halves).volume - block.volume()) < 1e-6


if __name__ == "__main__":
    test_step_proxy_reports_drift_and_incomplete_export()
    print("PASS test_step_proxy_reports_drift_and_incomplete_export")
    test_semantic_process_requires_matching_resin()
    print("PASS test_semantic_process_requires_matching_resin")
    test_product_no_step()
    print("PASS test_product_no_step")
    test_missing_step_and_secondary_group_failure()
    print("PASS test_missing_step_and_secondary_group_failure")
    test_tonnage_matches_recommended_axis()
    print("PASS test_tonnage_matches_recommended_axis")
    test_hollow_figure_step_and_horizontal_drawing()
    print("PASS test_hollow_figure_step_and_horizontal_drawing")
    test_enclosure_union_retains_all_material_or_declines()
    print("PASS test_enclosure_union_retains_all_material_or_declines")
