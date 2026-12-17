"""Export a bicubic height field and a separate, axially extruded sample coupon."""

import argparse
import hashlib
import json
from numbers import Real
from pathlib import Path
from tempfile import TemporaryDirectory

import cadquery as cq
import numpy as np
import trimesh
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace
from OCP.BRepPrimAPI import BRepPrimAPI_MakePrism
from OCP.Geom import Geom_BSplineSurface
from OCP.gp import gp_Pnt, gp_Vec
from OCP.TColgp import TColgp_Array2OfPnt
from OCP.TColStd import TColStd_Array1OfInteger, TColStd_Array1OfReal
from scipy.interpolate import BSpline


def _knots(t, count):
    if (t.shape != (count+4,) or not np.isfinite(t).all() or np.any(t[:4] != 0)
            or np.any(t[-4:] != 1) or np.any(np.diff(t[3:-3]) <= 0)):
        raise ValueError("Expected a clamped cubic knot vector with simple interior knots")
    values, mults = np.unique(t, return_counts=True)
    knots = TColStd_Array1OfReal(1, len(values))
    multiples = TColStd_Array1OfInteger(1, len(values))
    for i, (v, m) in enumerate(zip(values, mults), 1):
        knots.SetValue(i, float(v))
        multiples.SetValue(i, int(m))
    return knots, multiples


def _unit(v):
    if v.shape != (3,) or not np.isfinite(v).all() or np.linalg.norm(v) < 1e-10:
        raise ValueError("Invalid panel normal or degenerate boundary")
    return v / np.linalg.norm(v)


def _axis(p, normal):
    u = (p[-1, 0]-p[0, 0]) + (p[-1, -1]-p[0, -1])
    v = (p[0, -1]-p[0, 0]) + (p[-1, -1]-p[-1, 0])
    n = _unit(np.cross(u, v) if normal is None else np.asarray(normal, float))
    y = _unit(np.cross(n, u))
    x = np.cross(y, n)
    # In projection each derivative lies in the positive cone of its pole
    # differences. Require two disjoint cones so the prism cannot fold over.
    du, dv = np.diff(p, axis=0), np.diff(p, axis=1)
    if (np.any(du @ x <= 0) or np.any(dv @ y <= 0)
            or np.max(abs((du @ y)/(du @ x))) * np.max(abs((dv @ x)/(dv @ y))) >= 1):
        raise ValueError("Folded or reversed panel projection")
    return n


def _verify_panel(path, p, tu, tv):
    readback = cq.importers.importStep(str(path)).val()
    faces = readback.Faces()
    if not readback.isValid() or len(faces) != 1 or faces[0].geomType() != "BSPLINE":
        raise ValueError("Expected a single STEP spline face")
    surface = BRepAdaptor_Surface(faces[0].wrapped)

    def samples(t):
        # Four samples per knot span including its two boundaries.
        return np.r_[np.linspace(t[3:-4], t[4:-3], 3, endpoint=False).T.ravel(), 1.]

    u, v = samples(tu), samples(tv)
    expected = BSpline(tu, p, 3)(u)
    expected = BSpline(tv, expected, 3, axis=1)(v)
    actual = np.array([[surface.Value(a, b).Coord() for b in v] for a in u])
    error = float(np.linalg.norm(actual-expected, axis=2).max())
    if not np.isfinite(error) or error > 1e-5:
        raise ValueError("STEP surface disagrees with the control net")
    return dict(valid=True, faces=1, control_shape=list(p.shape[:2]),
                samples=len(u)*len(v), max_error_mm=error)


def spline_face(p, tu, tv):
    nu, nv = p.shape[:2]
    uk, um = _knots(tu, nu)
    vk, vm = _knots(tv, nv)
    points = TColgp_Array2OfPnt(1, nu, 1, nv)
    for i, j in np.ndindex(nu, nv):
        points.SetValue(i+1, j+1, gp_Pnt(*p[i, j]))
    geometry = Geom_BSplineSurface(points, uk, vk, um, vm, 3, 3)
    return BRepBuilderAPI_MakeFace(geometry, 1e-7).Face()


def export_panel(out: Path, poles, knots_u, knots_v, thickness_mm: float, *, normal=None) -> dict:
    """Use world mm and an outward reference normal. The coupon translates inward."""
    p, tu, tv = (np.asarray(data, float) for data in (poles, knots_u, knots_v))
    if p.ndim != 3 or min(p.shape[:2]) < 4 or p.shape[2] != 3 or not np.isfinite(p).all():
        raise ValueError("Expected a finite (nu, nv, 3) cubic control net")
    if (isinstance(thickness_mm, bool) or not isinstance(thickness_mm, Real)
            or not np.isfinite(thickness_mm) or thickness_mm <= 0):
        raise ValueError("Coupon thickness must be positive")
    n = _axis(p, normal)
    controls = dict(poles=p.tolist(), knots_u=tu.tolist(), knots_v=tv.tolist(),
                    thickness_mm=float(thickness_mm), normal=n.tolist())
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=out) as folder:
        work = Path(folder)
        (work/"controls.json").write_text(json.dumps(controls, indent=2), encoding="utf8")
        try:
            face = spline_face(p, tu, tv)
            cq.exporters.export(cq.Face(face), str(work/"panel.step"))
            panel = _verify_panel(work/"panel.step", p, tu, tv)
            solid = BRepPrimAPI_MakePrism(face, gp_Vec(*(-thickness_mm*n))).Shape()
            cq.exporters.export(cq.Shape.cast(solid), str(work/"coupon.step"))
            model = cq.importers.importStep(str(work/"coupon.step")).val()
            if not model.isValid() or len(model.Solids()) != 1 or model.Volume() <= 0:
                raise ValueError("Invalid STEP coupon")
            path = work/"coupon.stl"
            model.exportStl(str(path), tolerance=.015, angularTolerance=.06, relative=False)
            mesh = trimesh.load_mesh(path)
            volume = float(model.Volume(1e-7))
            if (not mesh.is_volume or mesh.body_count != 1 or mesh.euler_number != 2
                    or abs(mesh.volume / volume - 1) > .005):
                raise ValueError("Invalid STL coupon or volume mismatch")
        except Exception as exc:
            raise ValueError(f"Panel export failed: {exc}") from exc
        coupon = dict(valid=True, solids=1, axis=(-n).tolist(), thickness_mm=float(thickness_mm),
                      thickness_mode="axial_translation", volume_mm3=volume, stl_closed=True,
                      stl_faces=len(mesh.faces), stl_volume_mm3=float(mesh.volume))
        hashes = {f.name: hashlib.sha256(f.read_bytes()).hexdigest() for f in work.iterdir()}
        for name in hashes:
            (work/name).replace(out/name)
    return dict(panel=panel, coupon=coupon, sha256=hashes)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("controls", type=Path)
    parser.add_argument("out", type=Path)
    args = parser.parse_args()
    print(json.dumps(export_panel(args.out, **json.loads(args.controls.read_bytes())), indent=2))
