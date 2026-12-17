"""Check rendered geometry, camera conventions, hole preservation, and offsets."""
from pathlib import Path

import numpy as np
from PIL import Image
import trimesh

from tripo_prod.model_views import PART_COLORS, render_section, render_views


def _pixels(path):
    with Image.open(path) as img:
        assert img.format == "PNG"
        return np.array(img.convert("RGB"), dtype=int)


def test_orthographic_views_and_explosion(tmp_path: Path):
    parts = {
        "Housing": trimesh.creation.box([160, 80, 12]),
        "Left dial": trimesh.creation.cylinder(13, 14).apply_translation([-48, 10, 13]),
        "Rear insert": trimesh.creation.box([80, 50, 6]).apply_translation([0, 0, -9]),
    }
    before = [m.vertices.copy() for m in parts.values()]
    path = tmp_path / "review.png"
    assert render_views(parts, path) == path
    raw = _pixels(path)
    moved = _pixels(render_views(parts, tmp_path / "exploded.png", explode={"Left dial": [0, 0, 55]}))
    for m, original in zip(parts.values(), before):
        np.testing.assert_array_equal(m.vertices, original)
    h, w = raw.shape[:2]
    assert np.array_equal(raw[:h//2], moved[:h//2])
    assert np.array_equal(raw[:, :w//2], moved[:, :w//2])
    assert np.count_nonzero(raw != moved) > 1000
    r, g, b = np.moveaxis(raw[:h//2], 2, 0)
    y, x = np.where((r-g > 60) & (g-b > 30))
    assert len(x) > 500 and x.max() < w//4  # Orange dial only on the left of +Z.
    assert np.count_nonzero((g-r > 50) & (b-r > 30)) > 1000  # Rear insert visible from -Z.


def test_section_plane_and_cavity(tmp_path: Path):
    parts = {"Hollow sleeve": trimesh.creation.annulus(r_min=12, r_max=26, height=8, sections=64)}
    section = _pixels(render_section(parts, tmp_path / "hollow.png", axis="z"))
    outside = _pixels(render_section(parts, tmp_path / "outside.png", axis="Z", offset_mm=5))
    color = np.array(PART_COLORS[0])
    mask = (section == color).all(axis=2)
    mask[int(.85*len(mask)):] = False  # Exclude the legend.
    y, x = np.where(mask)
    assert len(x) > 5000
    line = mask[(y.min()+y.max())//2]
    center = (x.min()+x.max())//2
    assert not line[center] and line[center+(x.max()-center)*3//4]
    assert np.count_nonzero((outside == color).all(axis=2)) < 1000


if __name__ == "__main__":
    output = Path(__file__).resolve().parents[1] / "benchmark_out/design_v2/view_test"
    test_orthographic_views_and_explosion(output)
    test_section_plane_and_cavity(output)
    print("PASS model views and plane sections")
