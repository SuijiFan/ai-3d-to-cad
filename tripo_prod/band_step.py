"""Sew a ring of C2 bicubic panels and verify the exported, uncapped STEP shell."""
from pathlib import Path
from tempfile import TemporaryDirectory

import cadquery as cq
import numpy as np
from OCP.BRepAdaptor import BRepAdaptor_Curve2d, BRepAdaptor_Surface
from OCP.gp import gp_Pnt, gp_Vec
from OCP.TopAbs import TopAbs_FORWARD

from .panel_step import spline_face


def _side_edges(face):
    # Sharing some edge is insufficient. Identify the actual U=0 and U=1 edges.
    sides = {}
    for edge in face.Edges():
        c = BRepAdaptor_Curve2d(edge.wrapped, face.wrapped)
        uv = np.array([c.Value(t).Coord() for t in (c.FirstParameter(), c.LastParameter())])
        for u in (0, 1):
            if np.max(abs(uv[:, 0]-u)) < 1e-7 and np.allclose(sorted(uv[:, 1]), [0, 1]):
                sides[u] = edge
    if len(sides) != 2:
        raise ValueError("Missing band boundary")
    return sides


def _boundary(surface, u, samples):
    jet = [gp_Pnt()] + [gp_Vec() for _ in range(5)]
    data = []
    for v in samples:
        surface.D2(u, v, *jet)
        data.append([x.Coord() for x in jet])
    data = np.array(data)
    normal = np.cross(data[:, 1], data[:, 2])
    length = np.linalg.norm(normal, axis=1)
    if not np.isfinite(data).all() or np.min(length) < 1e-10:
        raise ValueError("Singular band seam")
    return data, normal / length[:, None]


def _seam(a, b, samples):
    # D2 supplies P, Su, Sv, Suu, Svv, Suv. Both panels use the same UV scale.
    x, n = _boundary(a, 1., samples)
    y, m = _boundary(b, 0., samples)
    delta = np.linalg.norm(x-y, axis=-1)
    angle = np.arctan2(np.linalg.norm(np.cross(n, m), axis=1), np.sum(n*m, axis=1))
    return dict(max_gap_mm=float(delta[:, 0].max()), max_normal_deg=float(np.degrees(angle.max())),
                max_d1_mm=float(delta[:, 1:3].max()), max_d2_mm=float(delta[:, 3:].max()))


def _verify(path, p, ku, kv):
    model = cq.importers.importStep(str(path))
    shape = model.val()
    n = len(p)
    if (model.size() != 1 or not isinstance(shape, cq.Shell) or not shape.isValid()
            or len(shape.Faces()) != n or len(shape.Edges()) != 3*n):
        raise ValueError("Expected one uncapped STEP shell")
    return dict(shells=1, solids=0, **verify_band_faces(shape.Faces(), p, ku, kv, TopAbs_FORWARD))


def verify_band_faces(faces, p, ku, kv, orientation):
    n, nu, nv = p.shape[:3]
    if len(faces) != n:
        raise ValueError("Unexpected number of band faces")
    # STEP does not guarantee face order. Match corners, then check all poles.
    surfaces, edges = {}, {}
    error = 0.
    for face in faces:
        if (face.geomType() != "BSPLINE" or len(face.Edges()) != 4
                or face.wrapped.Orientation() != orientation):
            raise ValueError("Expected a four-sided STEP spline face")
        s = BRepAdaptor_Surface(face.wrapped)
        k = int(np.linalg.norm(p[:, 0, 0]-s.Value(0., 0.).Coord(), axis=1).argmin())
        g = s.BSpline()
        if (k in surfaces or g.UDegree() != 3 or g.VDegree() != 3
                or g.IsURational() or g.IsVRational()
                or (g.NbUPoles(), g.NbVPoles()) != (nu, nv)
                or not np.allclose(list(g.UKnotSequence()), ku, atol=1e-10, rtol=0)
                or not np.allclose(list(g.VKnotSequence()), kv, atol=1e-10, rtol=0)):
            raise ValueError("Unexpected band spline representation")
        q = np.array([g.Pole(i+1, j+1).Coord() for i, j in np.ndindex(nu, nv)])
        diff = np.linalg.norm(q.reshape(nu, nv, 3)-p[k], axis=-1).max()
        if not np.isfinite(diff) or diff > 1e-6:
            raise ValueError("STEP band differs from supplied poles")
        error = max(error, float(diff))
        surfaces[k], edges[k] = s, _side_edges(face)

    # Four intervals per axial span, including knots and both free ends.
    samples = np.r_[np.linspace(kv[3:-4], kv[4:-3], 4, endpoint=False).T.ravel(), 1.]
    seams = []
    for i in range(n):
        j = (i+1) % n
        if not edges[i][1].isSame(edges[j][0]):
            raise ValueError("Missing shared STEP edge")
        seams.append(_seam(surfaces[i], surfaces[j], samples))
    limits = dict(max_gap_mm=1e-6, max_normal_deg=1e-5, max_d1_mm=1e-5, max_d2_mm=1e-4)
    maxima = {key: max(s[key] for s in seams) for key in limits}
    if any(maxima[k] > limit for k, limit in limits.items()):
        raise ValueError(f"Band seam fails C2 check: {maxima}")
    return dict(valid=True, faces=n, seams=n, samples_per_seam=len(samples),
                max_pole_error_mm=error, seam_metrics=seams, limits=limits, **maxima)


def export_band(work: Path, panels, ku, kv) -> dict:
    """World mm, clamped [0,1] knots. Panel i ends where panel i+1 starts in U."""
    p, ku, kv = (np.asarray(x, float) for x in (panels, ku, kv))
    if (p.ndim != 4 or len(p) < 2 or min(p.shape[1:3]) < 4 or p.shape[-1] != 3
            or not np.isfinite(p).all()):
        raise ValueError("Expected at least two finite cubic control nets")
    work = Path(work)
    work.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=work) as temp:
        path = Path(temp)/"band.step"
        try:
            shell = cq.Shell.makeShell([cq.Face(spline_face(net, ku, kv)) for net in p])
            cq.exporters.export(shell, str(path))
            report = _verify(path, p, ku, kv)
        except Exception as exc:
            raise ValueError(f"Band export failed: {exc}") from exc
        path.replace(work/path.name)
    return report
