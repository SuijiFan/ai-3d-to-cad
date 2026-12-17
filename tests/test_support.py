"""Analytic support checks in the pose of the table, not in the source mesh."""

import json
import math

import manifold3d as m3d
import numpy as np

from tripo_prod.support import audit_support


def _case(margin=1, masses=()):
    return dict(density_g_cm3=1, masses=list(masses), min_margin_mm=margin)


def _foot(x, y, z=0):
    return m3d.Manifold.cylinder(4, 0, 2, circular_segments=8).translate((x, y, z))


def test_tripod_contact_band_and_diagonal_margin():
    tripod = dict(a=_foot(0, 0), b=_foot(12, 0), c=_foot(0, 12, 0.01))
    row = audit_support(tripod, {}, _case())
    assert row["passed"] and row["contact_parts"] == ["a", "b", "c"]
    assert len(row["hull_xy_mm"]) == 3 and row["ground_z_mm"] == 0
    assert math.isclose(row["margin_mm"], 4 / math.sqrt(2))
    json.dumps(row, allow_nan=False)

    # Still within the XY bounding box, but beyond the diagonal support edge.
    load = dict(part="a", point_mm=[10, 10, 20], mass_g=row["mass_g"])
    tipped = audit_support(tripod, {}, _case(masses=[load]))
    assert not tipped["passed"] and tipped["failure"]
    assert math.isclose(tipped["margin_mm"], -math.sqrt(2))


def test_transformed_link_and_point_mass_move_together():
    box = m3d.Manifold.cube([10] * 3, center=True)
    parts = dict(base=box, head=box.translate((10, 0, 10)))
    turn = np.array([[0, -1, 0, 0], [1, 0, 0, -10], [0, 0, 1, 0], [0, 0, 0, 1]])
    load = dict(part="head", point_mm=[14, 0, 10], mass_g=2)
    row = audit_support(parts, {"head": turn}, _case(2.9, [load]))
    assert row["passed"] and row["contact_parts"] == ["base"]
    assert math.isclose(row["mass_g"], 4) and math.isclose(row["margin_mm"], 3)
    assert np.allclose(row["com_mm"], [0, 2, 7.5])
    assert not audit_support(parts, {"head": turn}, _case(3.1, [load]))["passed"]


def test_turning_a_link_changes_the_ground_and_footprint():
    block = m3d.Manifold.cube([6, 8, 20], center=True)
    tilt = np.array([[0, 0, 1, 10], [0, 1, 0, 0], [-1, 0, 0, 2], [0, 0, 0, 1]])
    row = audit_support({"block": block}, {"block": tilt}, _case(4))
    assert row["passed"] and row["ground_z_mm"] == -1
    assert sorted(row["hull_xy_mm"]) == [[0, -4], [0, 4], [20, -4], [20, 4]]


def test_point_line_and_lifted_third_contact_fail():
    for parts in [dict(a=_foot(0, 0)),
                  dict(a=_foot(0, 0), b=_foot(12, 0), c=_foot(24, 0)),
                  dict(a=_foot(0, 0), b=_foot(12, 0), c=_foot(0, 12, 0.011))]:
        row = audit_support(parts, {}, _case())
        assert not row["passed"] and row["margin_mm"] is None and row["failure"]
        assert not row["hull_xy_mm"]
        json.dumps(row, allow_nan=False)


def test_invalid_support_input_is_rejected():
    parts = dict(a=_foot(0, 0))
    unknown = dict(part="absent", point_mm=[0, 0, 0], mass_g=1)
    for models, case in [({}, _case()), (parts, _case(0)), (parts, _case(masses=[unknown])),
                         (parts, dict(_case(), density_g_cm3=-1))]:
        try:
            audit_support(models, {}, case)
        except ValueError:
            continue
        raise AssertionError("Invalid support case was accepted")
