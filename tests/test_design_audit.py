"""Offline checks for part, clearance and sampled disassembly reports."""

import json
import math

import manifold3d as m3d

from tripo_prod.design_audit import audit_parts


def _cube(size, x=0):
    return m3d.Manifold.cube((size,) * 3, center=True).translate((x, 0, 0))


def _move(name, distance=10, step=1):
    return {"part": name, "direction": [2, 0, 0], "distance_mm": distance, "step_mm": step}


def _box(lo=-2, hi=2):
    return {"name": "pcb", "min_mm": [lo] * 3, "max_mm": [hi] * 3}


def test_void_and_keepout():
    plain = _cube(20) - _cube(12)
    assert audit_parts({"case": plain}, removals=[], keepouts=[])["passed"]
    inner = min(plain.decompose(), key=lambda p: p.volume())
    detached = m3d.Manifold.compose([_cube(20), inner.translate((30, 0, 0))])
    invalid = audit_parts({"case": detached}, removals=[], keepouts=[])
    assert not invalid["passed"] and "outside" in invalid["parts"]["case"]["reason"]
    shell = plain.calculate_normals(0)
    result = audit_parts({"case": shell}, removals=[], keepouts=[_box()])
    assert result["passed"] and result["removals"] is None
    case = result["parts"]["case"]
    assert case["watertight"] and case["positive_solids"] == 1 and case["negative_shells"] == 1
    assert math.isclose(case["volume_mm3"], 20**3 - 12**3)
    hit = audit_parts({"case": shell}, removals=[], keepouts=[_box(-7, 7)])
    assert not hit["passed"]
    assert math.isclose(hit["keepouts"]["boxes"][0]["intersections"][0]["intersection_mm3"], 14**3 - 12**3)
    json.dumps(hit, allow_nan=False)


def test_assembly_and_disassembly_order():
    parts = {"base": _cube(2), "insert": _cube(2, 2), "cover": _cube(2, 7)}
    good = audit_parts(parts, removals=[_move("cover"), _move("insert")], keepouts=[])
    assert good["passed"] and len(good["assembly"]["pairs"]) == 3
    assert good["keepouts"] is None and good["removals"]["method"] == "discrete"
    bad = audit_parts(parts, removals=[_move("insert")], keepouts=[])
    step = bad["removals"]["steps"][0]
    assert not bad["passed"] and step["endpoint_clear"]
    assert step["collisions"][0]["other"] == "cover"
    assert math.isclose(step["collisions"][0]["intersection_mm3"], 8)
    short = audit_parts(parts, removals=[_move("insert", 0.5)], keepouts=[])
    assert not short["passed"] and not short["removals"]["steps"][0]["endpoint_clear"]
    initial = audit_parts({"a": _cube(2), "b": _cube(2, 1.5)}, removals=[], keepouts=[])
    assert not initial["passed"]
    assert math.isclose(initial["assembly"]["pairs"][0]["intersection_mm3"], 2)


def test_invalid_inputs_do_not_pass():
    parts = {"base": _cube(2), "front": _cube(2, 2)}
    move = _move("front")
    for invalid in ({}, {"part": _cube(2) + _cube(2, 5)}, {"part": m3d.Manifold()}, {"": _cube(2)}):
        assert not audit_parts(invalid, removals=[], keepouts=[])["passed"]
    for plan, boxes in (
        (None, []), ([{}], []), ([_move("missing")], []), ([move, move], []),
        ([move, _move("base")], []), ([dict(move, direction=[0, 0, 0])], []),
        ([dict(move, direction=[1, 0, float("nan")])], []), ([_move("front", 0)], []),
        ([_move("front", step=-1)], []), ([_move("front", step=True)], []),
        ([_move("front", step=1e-100)], []), ([], None), ([], [_box(2, 1)]),
        ([], [_box(), _box()]), ([], [_box(-1, float("inf"))]),
    ):
        result = audit_parts(parts, removals=plan, keepouts=boxes)
        assert not result["passed"] and result["failures"], (plan, boxes)
        json.dumps(result, allow_nan=False)


if __name__ == "__main__":
    test_void_and_keepout()
    test_assembly_and_disassembly_order()
    test_invalid_inputs_do_not_pass()
    print("PASS design audit")
