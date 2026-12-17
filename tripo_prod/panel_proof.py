"""Produce a flat-backed appearance sample if a curved coupon cannot stand on the bed."""

import argparse
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import cadquery as cq
import numpy as np
import trimesh
from OCP.BRepPrimAPI import BRepPrimAPI_MakePrism
from OCP.gp import gp_Vec

from .panel_step import _verify_panel
from .patch_tool import digest


def build(folder, out):
    check = json.loads((folder/"audit.json").read_bytes())
    if not check["passed"] or any(digest(folder/file) != check["sha256"][file]
                                  for file in ["controls.json", "panel.step"]):
        raise ValueError("Panel failed review or has changed")
    data = json.loads((folder/"controls.json").read_bytes())
    p = np.array(data["poles"])
    n = np.array(data["normal"])
    h = data["thickness_mm"]
    face = cq.importers.importStep(str(folder/"panel.step")).val().Faces()[0]
    middle = p.mean(axis=(0,1))
    heights = (p-middle) @ n
    # The control hull bounds the entire surface, including its unsampled edges.
    bottom = middle + (heights.min()-h)*n
    reach = np.ptp(heights) + 2*h
    span = 3*np.linalg.norm(np.ptp(p, axis=(0,1)))
    prism = cq.Shape.cast(BRepPrimAPI_MakePrism(face.wrapped, gp_Vec(*(-reach*n))).Shape())
    plane = cq.Plane(origin=tuple(bottom), normal=tuple(n))
    block = cq.Workplane(plane).box(span, span, reach, centered=(True,True,False)).val()
    solid = prism.intersect(block)
    out.mkdir(parents=True, exist_ok=False)
    with TemporaryDirectory(dir=out) as temp:
        work = Path(temp)
        step = work/"proof.step"
        cq.exporters.export(solid, str(step))
        model = cq.importers.importStep(str(step)).val()
        if not model.isValid() or len(model.Solids()) != 1:
            raise ValueError("Invalid proof block")
        top, = [f for f in model.Faces() if f.geomType() == "BSPLINE"]
        witness = work/"top.step"
        cq.exporters.export(top, str(witness))
        surface = _verify_panel(witness, p, np.array(data["knots_u"]), np.array(data["knots_v"]))
        floor, = [f for f in model.Faces() if f.geomType() == "PLANE" and np.dot(f.normalAt().toTuple(), n) < -.999999]
        if abs((np.array(floor.Center().toTuple())-bottom) @ n) > 1e-5:
            raise ValueError("Proof datum has moved")
        stl = work/"proof.stl"
        model.exportStl(str(stl), tolerance=.015, angularTolerance=.06, relative=False)
        mesh = trimesh.load_mesh(stl)
        if not mesh.is_volume or mesh.euler_number != 2 or mesh.body_count != 1 or abs(mesh.volume/model.Volume(1e-7)-1) > .005:
            raise ValueError("Invalid proof STL")
        (out/"parts").mkdir()
        step.rename(out/step.name)
        stl.rename(out/"parts"/stl.name)
    report = dict(passed=True, ready_for_production=False, top=surface, source_sha256=check["sha256"]["panel.step"],
                  minimum_axial_depth_mm=h, flat_area_mm2=floor.Area(), volume_mm3=model.Volume(1e-7),
                  sha256={key:digest(out/key) for key in ["proof.step","parts/proof.stl"]})
    (out/"audit.json").write_text(json.dumps(report, indent=2, allow_nan=False), encoding="utf8")
    return report


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("folder", type=Path)
    cli.add_argument("out", type=Path)
    print(json.dumps(build(**vars(cli.parse_args())), indent=2))
