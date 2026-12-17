"""Regression tests for low-poly solids, cavities and native scene nodes."""

from pathlib import Path

import numpy as np
import trimesh

from tripo_prod.config import get_preset_config
from tripo_prod.preprocess import load_and_preprocess, load_and_preprocess_parts
from tripo_prod.tripo_v35_adapter import load_tripo_scene


def test_separate_box_solids_survive_stl_cleanup(tmp_path: Path):
    base = trimesh.creation.box([100, 50, 10])
    other = trimesh.creation.box([50, 50, 50]).apply_translation([100, 0, 0])
    path = tmp_path / "two_boxes.stl"
    trimesh.util.concatenate([base, other]).export(path)
    mesh, info = load_and_preprocess(path, get_preset_config("auto", input_units="mm"))
    assert info["debris_components_removed"] == 0
    assert sorted(p.volume for p in mesh.split()) == [50000, 125000]


def test_buried_sliver_is_removed_but_nearby_part_survives():
    from tripo_prod.preprocess import _prune_small_components
    main = trimesh.creation.box([100, 100, 10])
    hidden = trimesh.creation.box([.02, .02, .02])
    near = hidden.copy().apply_translation([0, 0, 5.02])
    source = trimesh.util.concatenate([main, hidden, near])
    mesh, removed = _prune_small_components(source)
    assert removed == 1
    assert mesh.body_count == 2
    assert np.isclose(mesh.bounds[1, 2], 5.03)
    assert _prune_small_components(source, preserve_solids=True)[0].body_count == 3


def test_tetrahedron_cleanup_requires_proof_of_new_component():
    from tripo_prod.preprocess import _prune_small_components
    main = trimesh.creation.box([100, 100, 10])
    tetra = trimesh.convex.convex_hull(np.array([[0., 0., 0.], [.04, 0., 0.], [0., .04, 0.], [0., 0., .04]]))
    tetra.invert()
    reduced = trimesh.util.concatenate([main, tetra])
    assert _prune_small_components(reduced, before_decimation=main)[0].body_count == 1
    assert _prune_small_components(reduced, before_decimation=reduced)[0].body_count == 2


def test_small_inward_shell_is_not_a_dust_particle(tmp_path: Path):
    outer = trimesh.creation.box([100, 100, 100])
    inner = trimesh.creation.box([2, 2, 2])
    inner.invert()
    dust = trimesh.creation.icosphere(subdivisions=1, radius=1).apply_translation([80, 0, 0])
    path = tmp_path / "hollow.stl"
    trimesh.util.concatenate([outer, inner, dust]).export(path)
    mesh, info = load_and_preprocess(path, get_preset_config("auto", input_units="mm"))
    assert info["debris_components_removed"] == 1
    assert sorted(p.volume for p in mesh.split()) == [-8, 1000000]


def test_nearby_small_fitting_survives_cleanup(tmp_path: Path):
    base = trimesh.creation.box([100, 100, 10])
    button = trimesh.creation.box([2, 2, 2]).apply_translation([0, 0, 6.3])
    path = tmp_path / "fitting.stl"
    trimesh.util.concatenate([base, button]).export(path)
    mesh, _ = load_and_preprocess(path, get_preset_config("auto", input_units="mm"))
    assert len(mesh.split()) == 2
    assert np.isclose(mesh.volume, 100008)


def test_overlapping_stl_shells_do_not_double_count_material(tmp_path: Path):
    base = trimesh.creation.box([100, 100, 10])
    boss = trimesh.creation.box([20, 20, 10]).apply_translation([0, 0, 8])
    path = tmp_path / "overlap.stl"
    trimesh.util.concatenate([base, boss]).export(path)
    mesh, _ = load_and_preprocess(path, get_preset_config("auto", input_units="mm"))
    assert len(mesh.split()) == 1
    assert np.isclose(mesh.volume, 103200)


def test_mixed_resolution_glb_preserves_weldable_nodes(tmp_path: Path):
    scene = trimesh.Scene()
    base = trimesh.creation.box([0.1, 0.01, 0.05])
    base.unmerge_vertices()
    scene.add_geometry(base, node_name="base")
    for name, x in [("left", -0.03), ("right", 0.03)]:
        scene.add_geometry(
            trimesh.creation.icosphere(subdivisions=4, radius=0.01),
            node_name=name,
            transform=trimesh.transformations.translation_matrix([x, 0.02, 0]),
        )
    path = tmp_path / "mixed.glb"
    scene.export(path)
    loaded = load_tripo_scene(path)
    assert set(loaded[2].native_part_names) == {"left", "right", "base"}
    cfg = get_preset_config("auto", input_units="meters")
    parts, combined, _ = load_and_preprocess_parts(path, cfg, preloaded_scene=loaded)
    assert np.isclose(dict(parts)["base"].volume, 50000)
    assert len(combined.split()) == 3
    assert np.isclose(combined.volume, sum(p.volume for _, p in parts))
