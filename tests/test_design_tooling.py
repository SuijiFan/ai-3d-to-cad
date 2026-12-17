"""Offline synthetic checks for cavity containment and directional mold access."""

import json
import math

import manifold3d as m3d
import numpy as np

from tripo_prod.design_tooling import hollow, tooling_review


def _cube(x, y, z):
    return m3d.Manifold.cube((x, y, z), center=True)


def test_hollow_preserves_skin_and_inner_void():
    body = _cube(36, 22, 14)
    shell, report = hollow(body, 2, 0.5)
    assert np.allclose(shell.bounding_box(), body.bounding_box())
    assert (shell - body).is_empty()
    assert sorted(np.sign(p.volume()) for p in shell.decompose()) == [-1, 1]
    assert math.isclose(body.volume() - shell.volume(), report["cavity_volume_mm3"], rel_tol=1e-6)
    lo, hi = report["estimated_wall_range_mm"]
    assert 1.75 <= lo <= report["thinnest_sample_mm"] <= hi < 3.0
    assert len(report["thinnest_point_mm"]) == 3 and report["sample_count"] > 0
    for half in shell.split_by_plane((0, 0, 1), 0):
        assert len(half.decompose()) == 1 and half.volume() > 0
    json.dumps(report, allow_nan=False)


def test_hollow_rejects_invalid_or_disconnected_cavity():
    body = _cube(16, 16, 16)
    neck = body + _cube(24, 2, 2) + body.translate((19, 0, 0))
    for obj, wall, pitch in (
        (neck, 2, 0.5), (body, 9, 0.5), (body, 0, 0.5), (body, 2, 0),
        (body, 1, 1), (body, math.nan, 0.5), (body - _cube(8, 8, 8), 2, 0.5),
    ):
        try:
            hollow(obj, wall, pitch)
        except ValueError:
            continue
        raise AssertionError("expected cavity rejection")


def test_directional_review():
    cube = _cube(20, 20, 20)
    cap = _cube(20, 20, 4)
    reel = cap.translate((0, 0, -8)) + _cube(8, 8, 14) + cap.translate((0, 0, 8))
    result = tooling_review({"cube": cube, "reel": reel}, 1.5)
    assert result["ready_for_tooling"] is False and result["unverified"]
    for label in ("+Z", "-Z"):
        flat = result["parts"]["cube"][label]
        assert flat["undercut_pct"] == 0 and 75 < flat["insufficient_draft_pct"] < 85
        assert result["parts"]["reel"][label]["undercut_pct"] > 0
    json.dumps(result, allow_nan=False)


if __name__ == "__main__":
    test_hollow_preserves_skin_and_inner_void()
    test_hollow_rejects_invalid_or_disconnected_cavity()
    test_directional_review()
    print("PASS design tooling")
