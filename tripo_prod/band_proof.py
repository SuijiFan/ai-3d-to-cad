"""Make a flat-ended, open-bore proof from the local, Z-aligned band controls."""
from pathlib import Path
from tempfile import TemporaryDirectory

import cadquery as cq
import numpy as np
import trimesh
from OCP.TopAbs import TopAbs_FORWARD, TopAbs_REVERSED

from .band_step import verify_band_faces
from .panel_step import spline_face
from .skin_fit import basis, greville


def _radial_range(p, ku, kv):
    # Include both free rims. The radius bounds are sampled, not certified.
    def sample(t):
        x = np.r_[np.linspace(t[3:-4], t[4:-3], 16, endpoint=False).T.ravel(), 1.]
        return basis(x, t)

    u, v = sample(ku), sample(kv)
    x, y = u @ p[..., :2].transpose(3, 0, 1, 2) @ v.T
    angle = np.unwrap(np.arctan2(y, x), axis=1)
    if (np.any(np.diff(angle, axis=1) <= 0)
            or np.max(abs((angle[:, -1]-angle[:, 0]).sum(axis=0)-2*np.pi)) > 1e-6):
        raise ValueError("Proof requires a single turn around the local Z axis")
    r = np.hypot(x, y)
    if r.min() <= 2.4:
        raise ValueError("Insufficient radius for an open bore")
    return float(r.min()), float(r.max())


def _make_solid(outer, inner, ku, kv, height):
    def ring(faces, z):
        return cq.Wire.assembleEdges([e for f in faces for e in f.Edges()
                                      if abs(e.startPoint().z-z) < 1e-7 and abs(e.endPoint().z-z) < 1e-7])

    a, b = [[cq.Face(spline_face(net, ku, kv)) for net in wall] for wall in (outer, inner)]
    caps = [cq.Face.makeFromWires(ring(a, z), [ring(b, z)]) for z in (0., height)]
    return cq.Solid.makeSolid(cq.Shell.makeShell(a+b+caps))


def _check_step(step, p, inner, ku, kv, height):
    model = cq.importers.importStep(str(step))
    solid = model.val()
    if (model.size() != 1 or not isinstance(solid, cq.Solid) or not solid.isValid()
            or len(solid.Shells()) != 1 or len(solid.Faces()) != 2*len(p)+2):
        raise ValueError("Invalid proof STEP solid")
    caps = sorted((f for f in solid.Faces() if f.geomType() == "PLANE"), key=lambda f: f.Center().z)
    if len(caps) != 2 or any(len(f.Wires()) != 2 or abs(f.Center().z-z) > 1e-6 or
                             abs(f.normalAt().z-sign) > 1e-7
                             for f, z, sign in zip(caps, (0., height), (-1., 1.))):
        raise ValueError("Expected two level annular caps")
    errors = []
    for net, side in [(p, TopAbs_FORWARD), (inner, TopAbs_REVERSED)]:
        faces = [f for f in solid.Faces() if f.geomType() == "BSPLINE" and f.wrapped.Orientation() == side]
        errors.append(verify_band_faces(faces, net, ku, kv, side)["max_pole_error_mm"])
    return solid, float(caps[0].Area()), max(errors)


def export_proof(work: Path, panels, ku, kv) -> dict:
    """Scale XY about the local axis, preserving the spline outer faces and both Z limits."""
    p, ku, kv = (np.asarray(data, float) for data in (panels, ku, kv))
    if (p.ndim != 4 or len(p) < 2 or min(p.shape[1:3]) < 4 or p.shape[-1] != 3
            or ku.shape != (p.shape[1]+4,) or kv.shape != (p.shape[2]+4,)):
        raise ValueError("Expected a ring of bicubic control nets")
    height = float(p[0, 0, -1, 2])
    if (height <= 0 or not np.isfinite(p).all()
            or not np.allclose(p[..., 2], height*greville(kv), atol=1e-7, rtol=0)):
        raise ValueError("Expected local linear Z coordinates from 0 to height")
    low, high = _radial_range(p, ku, kv)
    scale = 1-2.4/low
    inner = p*[scale, scale, 1.]
    work = Path(work)
    work.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=work) as temp:
        step, stl = Path(temp)/"proof.step", Path(temp)/"proof.stl"
        try:
            cq.exporters.export(_make_solid(p, inner, ku, kv, height), str(step))
            solid, area, error = _check_step(step, p, inner, ku, kv, height)
            volume = float(solid.Volume(1e-7))
            solid.exportStl(str(stl), tolerance=.015, angularTolerance=.06, relative=False)
            mesh = trimesh.load_mesh(stl)
            if (not mesh.is_volume or mesh.body_count != 1 or mesh.euler_number != 0
                    or not np.allclose(mesh.bounds[:, 2], [0., height], atol=1e-5, rtol=0)
                    or not volume > 0 or abs(mesh.volume/volume-1) > .005):
                raise ValueError("Invalid proof STL topology, height or volume")
        except Exception as exc:
            raise ValueError(f"Proof export failed: {exc}") from exc
        (work/"parts").mkdir(exist_ok=True)
        step.replace(work/step.name)
        stl.replace(work/"parts"/stl.name)
    return dict(valid=True, solids=1, height_mm=height, inner_scale_xy=scale,
                sampled_min_radius_mm=low, sampled_min_radial_mm=low*(1-scale),
                sampled_max_radial_mm=high*(1-scale), max_pole_error_mm=error,
                volume_mm3=volume, flat_area_mm2=area, stl_closed=True, stl_euler=0,
                stl_faces=len(mesh.faces), stl_volume_mm3=float(mesh.volume))
