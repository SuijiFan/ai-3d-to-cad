"""Quota-based plane selection independent of names and global pose."""

import manifold3d as m3d
import numpy as np

from tripo_prod.auto_split import _directions
from tripo_prod.functional_cuts import preferred_cuts
from tripo_prod.preprocess import from_manifold
from tripo_prod.product_split import _solid_components


def _proposals(body, budget):
    mesh = from_manifold(body)
    return preferred_cuts(mesh, body, _directions(mesh), budget)


def test_recessed_face_survives_oblique_cut():
    cube = m3d.Manifold.cube
    slab = cube((120, 64, 16), center=True)
    recess = cube((76, 42, 5), center=True).translate((4, 0, 9))
    body = (slab - recess).rotate((0, 31, 0)).translate((-10, 18, 22))
    score, kind, n, h, _, _ = _proposals(body, 2)[0]
    angle = np.radians(31)
    assert kind == "requested_panel" and 0 < score <= 1
    assert abs(n @ [np.sin(angle), 0, np.cos(angle)]) > 0.9999
    parts = body.split_by_plane(n, h)
    assert all(len(_solid_components(p)) == 1 and p.volume() > 0.35 * body.volume() for p in parts)


def test_balanced_branches_keep_the_connecting_bar_intact():
    cube = m3d.Manifold.cube
    bridge = cube((108, 10, 10), center=True).translate((0, 0, 90))
    body = bridge
    for x in (-50, 50):
        body += cube((32, 32, 40), center=True).translate((x, 0, 20))
        body += cube((8, 10, 56), center=True).translate((x, 0, 63))
    body = body.rotate((24, -29, 12))
    bridge = bridge.rotate((24, -29, 12))
    assert not any(c[1] == "requested_bridge" for c in _proposals(body, 2))
    score, kind, n, h, _, _ = _proposals(body, 3)[0]
    assert kind == "requested_bridge" and 0 < score <= 1
    parts = [p for half in body.split_by_plane(n, h) for p in _solid_components(half)]
    assert len(parts) == 3
    assert np.isclose(max((p ^ bridge).volume() for p in parts), bridge.volume())
    assert np.isclose(sum(p.volume() for p in parts), body.volume())


def test_plain_stock_has_no_preferred_cut():
    assert not _proposals(m3d.Manifold.cube((90, 40, 10)), 3)
