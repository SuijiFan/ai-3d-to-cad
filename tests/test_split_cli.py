"""Round-trip tests for automatic split exports, without hardware or slicing."""

import json
from pathlib import Path

import numpy as np
import trimesh

from tripo_prod.cli import main
from tripo_prod.config import get_preset_config
from tripo_prod.preprocess import from_manifold, load_and_preprocess, load_and_preprocess_parts
from tripo_prod.product_split import segment_production_parts
from tests.test_auto_split_holdout import cases, run_holdout


def test_structural_seam_regressions():
    assert run_holdout()


def test_blind_bore_is_not_an_external_shoulder():
    import manifold3d as m3d

    body = m3d.Manifold.cylinder(60, 20, 20, 64)
    recess = m3d.Manifold.cylinder(40, 12, 12, 64).translate([0, 0, 25])
    result = segment_production_parts(from_manifold(body - recess))
    assert not result.fallback and len(result.parts) == 1
    assert result.auto_plan["source"] == "single_solid"


def test_auto_assembly_and_factory_agree_on_oblique_seam(tmp_path: Path):
    mesh = next(mesh for name, mesh, _, _ in cases() if name == "tilted_box")
    path = tmp_path / "unlabelled.stl"
    mesh.export(path)
    assert main(["assemble", str(path), "-o", str(tmp_path / "assembly"), "--no-step", "--no-slice"]) == 0
    assert main(["factory-dfm", str(path), "-o", str(tmp_path / "factory"), "--product-type", "auto",
                 "--no-step", "--no-drawings", "--no-parametric"]) == 0
    bom = json.loads((tmp_path / "assembly/assembly_bom.json").read_text(encoding="utf8"))
    dfm = json.loads((tmp_path / "factory/factory_dfm_report.json").read_text(encoding="utf8"))
    assert bom["parts_count"] == len(dfm["production_parts"]) == 2
    assert bom["auto_plan"]["source"] == dfm["auto_plan"]["source"] == "inferred_seams"
    assert not bom["semantic_fallback"] and bom["verification"]["all_watertight"]
    assert sorted(p["role"] for p in bom["parts"]) == sorted(p["name"] for p in dfm["production_parts"])


def test_batch_preserves_solids_and_native_nodes(tmp_path: Path):
    left = trimesh.creation.box([12, 20, 8]).apply_translation([-10, 0, 1])
    right = trimesh.creation.box([8, 10, 5]).apply_translation([6, 0, 1])
    stl = tmp_path / "01.stl"
    trimesh.util.concatenate([left, right]).export(stl)
    scene = trimesh.Scene()
    scene.add_geometry(left, node_name="a")
    scene.add_geometry(right, node_name="b")
    glb = tmp_path / "02.glb"
    scene.export(glb)
    out = tmp_path / "out"
    assert main(["split", str(stl), str(glb), "-o", str(out), "--input-units", "mm"]) == 0
    batch = json.loads((out / "batch_report.json").read_text(encoding="utf-8"))
    assert batch["succeeded"] == 2 and batch["failed"] == 0
    for stem, source in [("01", "disconnected_solids"), ("02", "native_parts")]:
        folder = out / stem
        info = json.loads((folder / "split.json").read_text(encoding="utf-8"))
        assert info["auto_plan"]["source"] == source
        prep = info["auto_plan"]["preprocess"]
        assert prep["scale_factor"] == 1 and not prep["used_voxel_fallback"]
        assert prep["debris_components_removed"] == 0
        assert info["parts_count"] == 2 and abs(info["volume_delta_mm3"]) < 0.01
        parts = [trimesh.load_mesh(folder / p["stl"]) for p in info["parts"]]
        assert sorted(p.volume for p in parts) == [400, 1920]
        assembled = folder / info["assembled_glb"]
        scene = trimesh.load(assembled, force="scene")
        assert len({tuple(m.visual.vertex_colors[0]) for m in scene.geometry.values()}) == 2
        restored, _, _ = load_and_preprocess_parts(assembled, get_preset_config("auto", input_units="meters"))
        assert len(restored) == 2
        for p, (_, m) in zip(sorted(parts, key=lambda p: p.volume), sorted(restored, key=lambda t: t[1].volume)):
            assert np.allclose(p.bounds, m.bounds, atol=1e-5)


def test_requested_count_and_batch_failure_isolation(tmp_path: Path):
    path = tmp_path / "fixture.stl"
    trimesh.creation.box([20, 10, 8]).export(path)
    out = tmp_path / "out"
    args = ["split", str(path), "-o", str(out), "--target-max-dim-mm", "40", "--working-faces", "-1"]
    assert main(args + ["--target-parts", "3", "--max-parts", "3"]) == 0
    first = out / "fixture"
    info = json.loads((first / "split.json").read_text(encoding="utf-8"))
    assert info["auto_plan"]["target_met"] and info["parts_count"] == 3
    assert np.isclose(sum(p["volume_mm3"] for p in info["parts"]), 12800)
    assert main(["split", str(tmp_path / "missing.stl"), *args[1:], "--target-parts", "1"]) != 0
    batch = json.loads((out / "batch_report.json").read_text(encoding="utf-8"))
    assert batch["succeeded"] == batch["failed"] == 1
    assert "missing.stl" in batch["files"][0]["error"]
    second = Path(batch["files"][1]["out_dir"])
    assert second != first and len(list(second.glob("*.stl"))) == 1
    assert len(list(first.glob("*.stl"))) == 3


def test_unmet_target_keeps_existing_solids(tmp_path: Path):
    block = trimesh.creation.box([10, 10, 10])
    path = tmp_path / "pair.stl"
    trimesh.util.concatenate([block, block.copy().apply_translation([20, 0, 0])]).export(path)
    out = tmp_path / "out"
    assert main(["split", str(path), "-o", str(out), "--target-parts", "1"]) != 0
    info = json.loads((out / "pair" / "split.json").read_text(encoding="utf-8"))
    assert not info["auto_plan"]["target_met"] and info["parts_count"] == 2
    assert len(list((out / "pair").glob("*.stl"))) == 2


def test_overlapping_shells_reach_splitter_before_union(tmp_path: Path):
    base = trimesh.creation.box([100, 100, 10])
    boss = trimesh.creation.box([20, 20, 10]).apply_translation([12, 5, 8])
    path = tmp_path / "overlay.stl"
    trimesh.util.concatenate([base, boss]).export(path)
    cfg = get_preset_config(input_units="mm")
    merged, _ = load_and_preprocess(path, cfg)
    separate, _ = load_and_preprocess(path, cfg, preserve_solids=True)
    assert len(merged.split()) == 1 and np.isclose(merged.volume, 103200)
    assert sorted(p.volume for p in separate.split()) == [4000, 100000]

    out = tmp_path / "out"
    assert main(["split", str(path), "-o", str(out), "--input-units", "mm"]) == 0
    info = json.loads((out / "overlay" / "split.json").read_text(encoding="utf-8"))
    assert not info["auto_plan"]["cuts"]
    assert np.isclose(info["auto_plan"]["overlap_removed_mm3"], 800)
    assert np.allclose(sorted(p["volume_mm3"] for p in info["parts"]), [3200, 100000])
    assert abs(info["volume_delta_mm3"]) < 0.01


def test_native_node_with_multiple_intersecting_shells(tmp_path: Path):
    base = trimesh.creation.box([30, 20, 10])
    tube = trimesh.creation.box([12, 10, 8]).apply_translation([16, 0, 0])
    scene = trimesh.Scene()
    scene.add_geometry(trimesh.util.concatenate([base, tube]), node_name="case")
    scene.add_geometry(trimesh.creation.box([6, 6, 6]).apply_translation([-25, 0, 0]), node_name="dial")
    path = tmp_path / "mixed.glb"
    scene.export(path)
    out = tmp_path / "out"
    assert main(["split", str(path), "-o", str(out), "--input-units", "mm"]) == 0
    info = json.loads((out / "mixed" / "split.json").read_text(encoding="utf-8"))
    assert info["auto_plan"]["source"] == "native_parts"
    assert info["auto_plan"]["preprocess"]["working_faces"] == 36
    assert np.isclose(info["auto_plan"]["overlap_removed_mm3"], 400)
    assert np.allclose(sorted(p["volume_mm3"] for p in info["parts"]), [216, 560, 6000])
