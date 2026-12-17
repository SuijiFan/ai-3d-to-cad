"""Print-only sectioning retains the product BOM and rejects unsafe cuts."""

import json
import math

import manifold3d as m3d
import trimesh

from tripo_prod.design_plan import DesignPlan
from tripo_prod.preprocess import from_manifold
from tripo_prod.print_sections import section_for_print


def _plan(cuts):
    return DesignPlan.model_validate(dict(
        mesh_sha256="a" * 64, title="Enclosure", use_case="fit", process="fdm",
        printer="bambu_a1_mini", material="PLA", assumptions=[],
        protected=[dict(owner="front", name="window", min_mm=[-5, -4, 2], max_mm=[5, 4, 5])],
        operations=[
            dict(op="parting", part="body", positive="front", negative="rear", z_mm=0),
            dict(op="locators", base="rear", mate="front", centers_mm=[[-20, 0]], z_mm=0,
                 radius_mm=2, height_mm=3, clearance_mm=0.35, wall_mm=1.6),
            dict(op="button", part="front", name="key", center_mm=[20, 0], radius_mm=3,
                 clearance_mm=0.3, inner_z_mm=5, lip_radius_mm=5, lip_height_mm=1,
                 axial_gap_mm=0.3, travel_mm=1),
        ],
        keepouts=[], removals=[
            dict(part=n, direction=[0, 0, -1], distance_mm=20, step_mm=1) for n in ("rear", "key")
        ],
        print_sections=[dict(part="front", cuts_x_mm=cuts)] if cuts else [],
    ))


def test_print_only_sections():
    front = from_manifold(m3d.Manifold.cube((100, 22, 10), center=True)
                          - m3d.Manifold.cube((110, 12, 5), center=True))
    original = {"front": front, "key": trimesh.creation.box([5, 5, 8])}
    pieces, report = section_for_print(original, _plan([-35, 35]))
    assert list(pieces) == ["front_1", "front_2", "front_3", "key"]
    assert list(original) == ["front", "key"] and pieces["key"] is original["key"]
    assert all(m.is_volume and m.body_count == 1 for m in pieces.values())
    detail = report["parts"]["front"]
    assert detail["volume_error_mm3"] < 1e-5
    assert all(math.isclose(s["contact_area_mm2"], 160) for s in detail["seams"])
    assert detail["sections"][1]["bounds_mm"][0][0] == -35
    assert section_for_print(original, _plan([]))[0] == original
    json.dumps(report, allow_nan=False)


def test_reject_unsafe_sections():
    box = trimesh.creation.box([100, 22, 10])
    for cuts in ([0], [-23], [24], [35, -35], [35, 35], [50]):
        try:
            section_for_print({"front": box}, _plan(cuts))
        except ValueError:
            continue
        raise AssertionError(f"unsafe section accepted: {cuts}")


if __name__ == "__main__":
    test_print_only_sections()
    test_reject_unsafe_sections()
    print("PASS print sections")
