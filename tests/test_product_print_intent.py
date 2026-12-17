"""Offline regression tests for print-only cuts on production BOM parts."""

from contextlib import redirect_stdout
from io import StringIO
import json
from pathlib import Path
import tempfile
from unittest.mock import patch

import cadquery as cq
import manifold3d as m3d
import trimesh

from tripo_prod import cli
from tripo_prod.assembly import _export_production_stl, design_and_verify_assembly
from tripo_prod.preprocess import from_manifold


def _assemble(mesh, product_type, intent="print", **options):
    with tempfile.TemporaryDirectory() as td, patch("tripo_prod.assembly._render_assembly_qa"):
        return design_and_verify_assembly(
            mesh, Path(td), printer_name="bambu_a1_mini", product_type=product_type,
            split_intent=intent, run_slicer=False, export_step=False, generate_coupon=False, **options,
        )


def test_bed_margins_and_semantic_priority():
    # Inside the nominal 180 mm box, outside the A1 mini's usable XY dimensions.
    mesh = trimesh.creation.box([176, 176, 100])
    native = [("left", mesh.copy()), ("right", mesh.copy())]
    production = _assemble(mesh, "safety_helmet", "production", native_parts=native)
    disabled = _assemble(mesh, "safety_helmet", enforce_build_volume=False)
    for result in (production, disabled):
        assert [p.role for p in result.parts] == ["helmet_shell"]
        assert not result.verification.all_fit_bed
        assert result.bom["recommended_printer"] == "bambu_x1c"
    printed = _assemble(mesh, "safety_helmet")
    assert printed.verification.all_fit_bed
    assert printed.bom["recommended_printer"] == "bambu_a1_mini"
    assert all(p.role.startswith("helmet_shell_print_") for p in printed.parts)


def test_print_cuts_without_recipe_and_undersized_recipe():
    for dims, product, names in [
        ([290, 34, 90], "handheld_console", {"console_front_shell", "console_rear_shell"}),
        ([440, 130, 100], "figurine", {"figure_body"}),
    ]:
        mesh = trimesh.creation.box(dims)
        result = _assemble(mesh, product)
        assert result.verification.all_fit_bed
        assert result.verification.all_watertight and result.verification.collision_free
        assert {p.role.rsplit("_print_", 1)[0] for p in result.parts} == names
        assert all(p["process"] != "additive_or_generic" for p in result.bom["parts"])
        assert abs(sum(p.volume_mm3 for p in result.parts) - mesh.volume) < mesh.volume * 0.01


def test_part_budget_preserves_oversized_parts():
    mesh = trimesh.creation.box([440, 130, 100])
    result = _assemble(mesh, "figurine", max_parts=2)
    assert len(result.parts) == 2
    assert not result.verification.all_fit_bed
    assert abs(sum(p.volume_mm3 for p in result.parts) - mesh.volume) < mesh.volume * 0.01


def test_oblique_fit_avoids_unnecessary_cut():
    result = _assemble(trimesh.creation.box([220, 20, 20]), "figurine")
    assert result.verification.all_fit_bed
    assert [p.role for p in result.parts] == ["figure_body"]


def test_enclosed_void_preserved_in_assembly_and_step():
    body = m3d.Manifold.cube([140, 60, 70], center=True)
    cavity = m3d.Manifold.cube([40, 12, 30], center=True).translate([0, 18, 0])
    mesh = from_manifold(body - cavity)
    for product, count in [("safety_helmet", 1), ("handheld_console", 2)]:
        with tempfile.TemporaryDirectory() as td, patch("tripo_prod.assembly._render_assembly_qa"):
            result = design_and_verify_assembly(
                mesh, Path(td), product_type=product, run_slicer=False, generate_coupon=False,
            )
            assert result.verification.all_single_component
            assert result.verification.step_valid and result.verification.step_solids == count
            assert abs(sum(p.volume_mm3 for p in result.parts) - mesh.volume) < 0.01
            shape = cq.importers.importStep(result.files["step"]).val()
            assert len(shape.Shells()) == count + 1
            assert abs(shape.Volume() - mesh.volume) < 0.01


def test_default_cli_outputs_json():
    output = StringIO()
    with patch.object(cli, "_prepare_clean_mesh_and_parts", return_value=(None, None, None)), \
            patch.object(cli, "design_and_verify_assembly") as assemble, redirect_stdout(output):
        assemble.return_value.bom = {"parts_count": 1}
        assert cli.main(["assemble", "sample.stl", "-o", "out"]) == 0
    assert json.loads(output.getvalue()) == {"parts_count": 1}


def test_stl_precision_preserves_touching_branches():
    block = m3d.Manifold.cube([10, 10, 10])
    # Two branches share an edge. The back bridge connects them into one part.
    bridge = m3d.Manifold.cube([10, 10, 5]).translate([5, 5, 8])
    mesh = from_manifold(block + block.translate([10, 10, 0]) + bridge)
    with tempfile.TemporaryDirectory() as td:
        path = Path(td) / "part.stl"
        mesh.export(path)
        assert not trimesh.load_mesh(path).is_watertight
        _export_production_stl(mesh, path)
        restored = trimesh.load_mesh(path)
        assert restored.is_volume and restored.body_count == 1
        assert abs(restored.volume - mesh.volume) < 0.01


def test_print_ground_trim_cannot_open_a_blind_hole():
    stock = m3d.Manifold.cube([20, 20, 10])
    bore = m3d.Manifold.cube([6, 6, 10]).translate([7, 7, 0.1])
    body = stock - bore
    trimmed = body.trim_by_plane([0, 0, 1], 0.2)
    assert from_manifold(trimmed).euler_number == 0
    with patch("tripo_prod.print_optimizer._ensure_flat_ground_contact", return_value=from_manifold(trimmed)):
        result = _assemble(from_manifold(body), "figurine")
    part, = result.parts
    assert part.mesh_print.euler_number == part.mesh_assembled.euler_number == 2
    assert abs(part.mesh_print.volume - body.volume()) < 0.01


if __name__ == "__main__":
    test_bed_margins_and_semantic_priority()
    test_print_cuts_without_recipe_and_undersized_recipe()
    test_part_budget_preserves_oversized_parts()
    test_oblique_fit_avoids_unnecessary_cut()
    test_enclosed_void_preserved_in_assembly_and_step()
    test_default_cli_outputs_json()
    test_stl_precision_preserves_touching_branches()
    test_print_ground_trim_cannot_open_a_blind_hole()
    print("PASS product print intent")
