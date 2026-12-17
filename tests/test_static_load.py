"""Analytic checks on mass moments, interpolated poses and nested links."""

import json
import math

import manifold3d as m3d

from tripo_prod.static_load import audit_loads


def _cube(x=0, z=0, size=10):
    return m3d.Manifold.cube([size] * 3, center=True).translate((x, 0, z))


def _hinge():
    return dict(name="turn", parent="base", child="arm", kind="revolute",
                axis=[0, 1, 0], origin_mm=[0, 0, 0], limits=[0, 180])


def _spec():
    return dict(density_g_cm3=1, gravity=[0, 0, -10], masses=[], capacities={"turn": 1.2}, factor=1.5)


def test_worst_torque_is_between_endpoints():
    # 1 kg at 100 mm. Both endpoints have zero torque, horizontal is 1 N m.
    hinge = dict(_hinge(), origin_mm=[50, 0, 0])
    spec = _spec()
    spec["masses"] = [dict(part="arm", point_mm=[50, 0, 100], mass_g=999)]
    result = audit_loads({"base": _cube(50), "arm": _cube(50, 100)}, [hinge], [{"turn": 180}], spec)
    assert result["samples"] == 91 and not result["passed"]
    assert math.isclose(result["total_mass_g"], 1001)
    assert math.isclose(result["center_of_mass_mm"][2], 100000 / 1001)
    row = result["joints"]["turn"]
    assert row["unit"] == "N·m" and math.isclose(row["peak"], 1)
    assert math.isclose(row["margin"], -0.3) and math.isclose(row["required"], 1.5)
    assert result["failures"][0]["peak_pose"] == {"turn": 90}
    json.dumps(result, allow_nan=False)


def test_nested_slide_rotates_with_parent_and_carries_fixed_tool():
    parts = {"base": _cube(), "arm": _cube(10), "carriage": _cube(20), "tool": _cube(30)}
    slide = dict(name="slide", parent="arm", child="carriage", kind="prismatic",
                 axis=[1, 0, 0], origin_mm=[20, 0, 0], limits=[0, 50])
    fixed = dict(name="mount", parent="carriage", child="tool", kind="fixed",
                 axis=[0, 0, 1], origin_mm=[30, 0, 0], limits=[0, 0])
    spec = _spec()
    spec["masses"] = [dict(part="tool", point_mm=[30, 0, 0], mass_g=998)]
    spec["capacities"] = {"slide": 16, "turn": 2}
    poses = [dict(turn=0, slide=50), dict(turn=90, slide=50)]
    result = audit_loads(parts, [fixed, slide, _hinge()], poses, spec)
    assert result["passed"] and result["samples"] == 71
    assert math.isclose(result["joints"]["turn"]["peak"], 0.8)
    axis = result["joints"]["slide"]
    assert axis["unit"] == "N" and math.isclose(axis["peak"], 10)
    assert axis["peak_pose"] == poses[-1] and math.isclose(axis["margin"], 1)
    # Command the same final pose synchronously. The moving arm no longer
    # reaches its maximum extension while horizontal.
    together = audit_loads(parts, [fixed, slide, _hinge()], poses[-1:], spec)
    turn = together["joints"]["turn"]
    assert together["samples"] == 46 and turn["peak"] < 0.8
    assert 0 < turn["peak_pose"]["turn"] < 90
    assert math.isclose(turn["peak_pose"]["turn"] / 90, turn["peak_pose"]["slide"] / 50)


def test_eccentric_void_is_not_solid_mass():
    parts = {"base": _cube(-25), "arm": _cube(size=20) - _cube(4)}
    result = audit_loads(parts, [_hinge()], [{"turn": 2}], _spec())
    assert result["passed"] and math.isclose(result["total_mass_g"], 8)
    assert math.isclose(result["joints"]["turn"]["peak"], 4e-5)


def test_loads_fail_closed():
    parts = {"base": _cube(), "arm": _cube(15)}
    valid = _spec()
    for models, poses, spec in (
        (parts, [{"turn": 90}], dict(valid, capacities={})),
        (parts, [{"turn": 90}], dict(valid, factor=0.5)),
        (parts, [{"turn": 90}], dict(valid, gravity=[0, 0, 0])),
        (parts, [{"turn": 90}], dict(valid, masses=[dict(part="other", point_mm=[0, 0, 0], mass_g=1)])),
        (parts, [{"turn": math.inf}], valid), (parts, [{}], valid), (parts, [{"turn": 181}], valid),
        (parts, [], valid), (parts, [{"turn": 0}], valid),
        (dict(parts, loose=_cube(-25)), [{"turn": 90}], valid),
    ):
        try:
            audit_loads(models, [_hinge()], poses, spec)
        except ValueError:
            continue
        raise AssertionError("incomplete or invalid load case was accepted")


if __name__ == "__main__":
    test_worst_torque_is_between_endpoints()
    test_nested_slide_rotates_with_parent_and_carries_fixed_tool()
    test_eccentric_void_is_not_solid_mass()
    test_loads_fail_closed()
    print("PASS static loads")
