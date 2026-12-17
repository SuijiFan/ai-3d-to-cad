"""Inspect a Z-axis lathe hypothesis, then fit periodic skins to a vented body.

The fallback requires a single shell, a flat pierced foot, through-ports visible
from the cavity, and skins star-shaped around that viewpoint. Input is Z-up in mm.
"""

from __future__ import annotations

from collections import Counter
from pathlib import Path
from tempfile import TemporaryDirectory

import cadquery as cq
import numpy as np
import trimesh
import vtk
from OCP.BRep import BRep_Builder, BRep_Tool
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeFace
from OCP.Geom import Geom_BSplineSurface
from OCP.gp import gp_Pnt
from OCP.TColgp import TColgp_Array2OfPnt
from OCP.TColStd import TColStd_Array1OfInteger, TColStd_Array1OfReal
from OCP.TopoDS import TopoDS_Shell
from scipy.interpolate import UnivariateSpline, make_interp_spline
from scipy.ndimage import binary_dilation, gaussian_filter, label
from scipy.sparse import diags, eye, kron
from scipy.sparse.linalg import spsolve

from .preprocess import to_manifold
from .port_refine import PortRule, _tree, _distances, contour_candidate, inspect_port, passes_rule, validate_rules
from .port_roundover import round_flat_port


def _norm(x):
    return np.linalg.norm(x, axis=-1)


def _unit(x):
    return x / _norm(x)


def _circle(xy):
    if len(xy) < 6:
        raise ValueError("Not enough points for a bore fit")
    x, y, c = np.linalg.lstsq(np.c_[xy, np.ones(len(xy))], (xy ** 2).sum(axis=1), rcond=None)[0]
    return np.array([x, y]) / 2, np.sqrt(c + (x*x + y*y)/4)


def rotation_profile(mesh: trimesh.Trimesh, tolerance_mm: float = .5) -> dict:
    """Check a common vertical axis over the main body, excluding the ported crown."""
    body = to_manifold(mesh)
    if body is None:
        raise ValueError("Rotation analysis requires a closed manifold")
    levels = mesh.bounds[0, 2] + mesh.extents[2] * np.linspace(.05, .86, 64)
    rings = []
    for z in levels:
        loops = body.slice(z).to_polygons()
        if not loops:
            raise ValueError("No section at sample height")
        loop = max(loops, key=lambda x: np.linalg.norm(np.ptp(x, axis=0)))
        # Equal arc length avoids weighting dense features more heavily.
        xy = np.vstack([loop, loop[0]])
        s = np.r_[0., _norm(np.diff(xy, axis=0)).cumsum()]
        ticks = np.linspace(0., s[-1], 180, endpoint=False)
        rings.append(np.stack([np.interp(ticks, s, col) for col in xy.T], axis=1))
    center = np.median([_circle(xy)[0] for xy in rings], axis=0)
    radii = _norm(np.array(rings)-center)
    radius = np.median(radii, axis=1)
    curve = UnivariateSpline(levels, radius, s=.04**2 * len(radius))
    k = curve(levels, 2) / (1+curve(levels, 1)**2)**1.5
    residual = abs(radii - curve(levels)[:, None])
    p95 = float(np.percentile(residual, 95))
    peak = float(residual.max())
    return {"center_xy_mm": center.tolist(), "tolerance_mm": tolerance_mm, "p95_mm": p95,
            "peak_mm": peak, "accepted": p95 <= tolerance_mm and peak <= 3*tolerance_mm,
            "columns": ["z_mm", "fitted_radius_mm", "signed_curvature_per_mm", "max_error_mm"],
            "stations": np.column_stack([levels, curve(levels), k, residual.max(axis=1)]).tolist()}


def _scan(mesh, origin):
    tree = _tree(mesh)
    t, i, j = vtk.reference(0.), vtk.reference(0), vtk.reference(0)
    x, pc = [0.] * 3, [0.] * 3

    def query(a, b):
        if tree.IntersectWithLine(a, b, 1e-7, t, x, pc, i, j):
            return x[:]
        return [np.nan]*3

    a = np.deg2rad(np.arange(360))
    b = np.deg2rad(np.arange(-90, 91))[:, None]
    u = np.stack(np.broadcast_arrays(np.cos(b)*np.cos(a), np.cos(b)*np.sin(a), np.sin(b)), axis=2)
    ends = origin + u.reshape(-1, 3) * mesh.scale
    outer = np.array([query(v, origin) for v in ends]).reshape(u.shape)
    inner = np.array([query(origin, v) for v in ends]).reshape(u.shape)
    return outer, inner, u


def _ports(pts, u, origin, mesh):
    # Choose a seam through the least interrupted meridian. The axial foot
    # spans all azimuths at the south pole and remains a single component.
    shift = -np.argmin(np.isnan(pts[:, :, 0]).sum(axis=0))
    data = np.roll(pts, shift, axis=1)
    dirs = np.roll(u, shift, axis=1)
    holes, num = label(np.isnan(data[:, :, 0]))
    for idx in range(1, num+1):
        mask = holes == idx
        if mask.sum() < 20:
            continue
        rim = data[binary_dilation(mask) & ~mask]
        axis = _unit(dirs[mask].mean(axis=0))
        center = origin + axis * _norm(rim-origin).mean()
        r = _norm(rim-center).mean()
        choose = _norm(mesh.vertices-center) < r*2
        pick = mesh.vertices[choose]
        nor = mesh.vertex_normals[choose]
        foot = mask[0].any()
        # Alternate fitting a circular section to points and a cylinder
        # direction perpendicular to normals of inward-facing bore walls.
        for _ in range(4):
            if foot:
                axis = np.array([0., 0., -1.])
            a = _unit(np.cross(axis, np.eye(3)[np.argmin(abs(axis))]))
            frame = np.stack([a, np.cross(axis, a), axis], axis=1)
            pp = (pick-center) @ frame
            nn = nor @ frame
            use = ((np.abs(nn[:, 2]) < .45) & (np.sum(pp[:, :2]*nn[:, :2], axis=1) < 0)
                   & (_norm(pp[:, :2]) < r*1.45))
            offset, r = _circle(pp[use, :2])
            center += frame[:, :2] @ offset
            if not foot:
                w = nn[use]
                axis = _unit(axis + frame[:, :2] @ np.linalg.lstsq(w[:, :2], -w[:, 2], rcond=None)[0])
        yield center, axis, float(round(2*r, 1))


def _continuation(outer, inner, u, origin):
    a, b = _norm(outer-origin), _norm(inner-origin)
    # Replace only the flat foot and ambiguous samples along port walls.
    floor_z = float(np.nanmedian(inner[16:24, :, 2]))
    if not np.isfinite(floor_z) or floor_z <= 0:
        raise ValueError("Missing floor inside the pierced foot")
    floor = np.arange(a.shape[0])[:, None] < 25
    mask = ~floor & (~np.isfinite(a-b) | (a-b < .775*floor_z))
    downward = np.maximum(1e-3, -u[:, :, 2])
    a = np.where(floor, (origin[2]+.12)/downward, a)
    b = np.where(floor, (origin[2]-floor_z)/downward, b)
    # Fill gaps by minimizing squared Laplacian, wrapping in azimuth.
    m, n = a.shape
    horizontal = diags([1., -2, 1, 1, 1], [-1, 0, 1, n-1, 1-n], shape=(n, n))
    vertical = diags([1., -2, 1], [-1, 0, 1], shape=(m, m))
    lap = kron(eye(m), horizontal) + kron(vertical, eye(n))
    op = (lap.T @ lap).tocsr()
    known = ~mask.ravel()
    y = np.stack([a.ravel(), b.ravel()], axis=1)
    y[~known] = spsolve(op[~known][:, ~known], -op[~known][:, known] @ y[known])
    smooth = gaussian_filter(y.reshape(m, n, 2), (.95, 1.8, 0), mode=['nearest', 'wrap', 'nearest'])
    smooth[[0, -1]] = np.mean(smooth[[0, -1]], axis=1, keepdims=True)
    return origin[:, None] + u[:, :, :, None]*smooth[:, :, None, :], floor_z


def _surface(samples):
    nu, nv, _ = samples.shape
    # Periodic uniform cubic in azimuth, not-a-knot cubic in elevation.
    identity = np.eye(nu)
    basis = (4*identity+np.roll(identity, 1, axis=0)+np.roll(identity, -1, axis=0))/6
    poles = np.linalg.solve(basis, samples.reshape(nu, -1)).reshape(nu, nv, 3)
    spline = make_interp_spline(np.arange(nv), poles, axis=1)
    p = TColgp_Array2OfPnt(1, nu, 1, nv)
    for i in range(nu):
        for j in range(nv):
            p.SetValue(i+1, j+1, gp_Pnt(*spline.c[j, i]))

    def array(values, integers=False):
        kind = TColStd_Array1OfInteger if integers else TColStd_Array1OfReal
        x = kind(1, len(values))
        for i, v in enumerate(values):
            x.SetValue(i+1, int(v) if integers else float(v))
        return x

    knots, mults = np.unique(spline.t, return_counts=True)
    geo = Geom_BSplineSurface(p, array(range(nu+1)), array(knots), array([1]*(nu+1), True),
                              array(mults, True), 3, 3, True, False)
    return _solid(geo)


def _solid(geo):
    face = BRepBuilderAPI_MakeFace(geo, 1e-6).Face()
    shell = TopoDS_Shell()
    builder = BRep_Builder()
    builder.MakeShell(shell)
    builder.Add(shell, face)
    shape = cq.Solid.makeSolid(cq.Shell(shell))
    if not shape.isValid():
        raise ValueError("Invalid periodic skin")
    return shape


def _distance(a, b):
    tree = _tree(b)
    samples = trimesh.sample.sample_surface(a, 50000, seed=631)[0]
    d = _distances(samples, tree)
    stats = dict(zip(["min_mm", "p50_mm", "p95_mm", "p99_mm", "max_mm"], np.percentile(d, [0, 50, 95, 99, 100])))
    return dict(stats, max_at_mm=samples[d.argmax()].tolist(), samples=len(d))


def _mesh(shape, path):
    shape.exportStl(str(path), tolerance=.025, angularTolerance=.07, relative=False)
    mesh = trimesh.load_mesh(path)
    # OCCT sometimes tessellates a collapsed pole into a zero-area triangle.
    mesh.update_faces(mesh.nondegenerate_faces(height=1e-8))
    mesh.remove_unreferenced_vertices()
    mesh.export(path)
    return trimesh.load_mesh(path)


def _bore(skin, cavity, ports, mesh, origin):
    model = skin.cut(cavity)
    for c, n, d in ports:
        reach = mesh.extents[2]*.15
        model = model.cut(cq.Solid.makeCylinder(d/2, 2*reach, tuple(c-n*reach), tuple(n)))
    model = model.cut(cq.Solid.makeCylinder(mesh.scale, 5, (*origin[:2], -5)))
    if not model.isValid() or len(model.Solids()) != 1:
        raise ValueError("Invalid shell after bore trims")
    return model


def _refine_ports(skin, cavity, model, raw, origin, ports, rules, tmp):
    """Keep the longest tried land that meets the appearance and section limits."""
    trials = []
    base = _mesh(model, tmp/"base.stl")
    # Contour changes rebuild all cylindrical cuts. Apply edge blends last.
    for rule in sorted(rules, key=lambda r: r.treatment == "roundover"):
        port = ports[rule.index]
        initial = inspect_port(raw, base, port, model)
        trials.append(dict(index=rule.index, method="straight", stats=initial,
                           passed=passes_rule(initial, rule)))
        if rule.treatment == "keep" or passes_rule(initial, rule):
            continue
        lands = [rule.min_land_mm]
        if rule.treatment == "contour" and initial["land_mm"] > 1.5*rule.min_land_mm:
            lands.insert(0, 1.5*rule.min_land_mm)
        for land in lands:
            row = dict(index=rule.index, method=rule.treatment, requested_land_mm=land, passed=False)
            trials.append(row)
            candidate_skin = skin
            try:
                if rule.treatment == "contour":
                    surface = BRep_Tool.Surface_s(skin.Faces()[0].wrapped)
                    candidate_skin = _solid(contour_candidate(surface, raw, base, port, land))
                    shape = _bore(candidate_skin, cavity, ports, raw, origin)
                else:
                    shape, row["blend"] = round_flat_port(model, raw, port, land)
                    if not row["blend"]["applied"]:
                        row["reason"] = row["blend"]["reason"]
                        continue
                part = _mesh(shape, tmp/"candidate.stl")
                if not part.is_volume or part.body_count != 1 or part.euler_number != raw.euler_number:
                    row["reason"] = "invalid_topology"
                    continue
                stats = inspect_port(raw, part, port, shape)
            except (ValueError, RuntimeError) as exc:
                row["reason"] = str(exc)
                continue
            row["stats"] = stats
            if not passes_rule(stats, rule) or stats["max_p95_mm"] >= initial["max_p95_mm"]:
                row["reason"] = "local_limits_or_no_improvement"
                continue
            skin, model, base = candidate_skin, shape, part
            row["passed"] = True
            break
    return skin, model, trials


def rebuild(mesh: trimesh.Trimesh, out: Path, rules: tuple[PortRule, ...] = ()) -> dict:
    if not mesh.is_volume or mesh.body_count != 1 or abs(mesh.bounds[0, 2]) > 1e-5:
        raise ValueError("Expected one closed Z-up mesh on Z=0")
    profile = rotation_profile(mesh)
    origin = np.r_[mesh.bounds.mean(axis=0)[:2], round(mesh.extents[2]*.515)]
    outer, inner, u = _scan(mesh, origin)
    ports = list(_ports(outer, u, origin, mesh))
    if len(ports) != (4-mesh.euler_number)//2 or not np.isnan(outer[0, 0, 0]):
        raise ValueError("Not a supported ported shell or hidden ports")
    validate_rules(rules, ports)
    samples, floor = _continuation(outer, inner, u, origin)
    net = np.roll(samples, 180, axis=1)[::3, ::6].transpose(1, 0, 2, 3)
    skin = _surface(net[:, :, :, 0])
    cavity = _surface(net[:, :, :, 1])
    model = _bore(skin, cavity, ports, mesh, origin)
    trials = []
    if rules:
        with TemporaryDirectory(dir=out) as tmp:
            skin, model, trials = _refine_ports(skin, cavity, model, mesh, origin, ports, rules, Path(tmp))
    step = out/"assembly.step"
    stl = out/"parts"/"diffuser.stl"
    stl.parent.mkdir(parents=True, exist_ok=True)
    cq.exporters.export(model, str(step))
    readback = cq.importers.importStep(str(step)).val()
    topology = Counter(f.geomType() for f in readback.Faces())
    # OCCT's fixed quadrature can noticeably misestimate trimmed spline volumes.
    step_volume = readback.Volume(1e-7)
    roundtrip_error = abs(step_volume - model.Volume(1e-7))
    part = _mesh(model, stl)
    local = [inspect_port(mesh, part, p, readback) for p in ports]
    with TemporaryDirectory(dir=out) as tmp:
        a = _mesh(skin, Path(tmp) / "outer.stl")
        b = _mesh(cavity, Path(tmp) / "inner.stl")
        wall = _distance(a, b)
    deviations = {"source_to_part": _distance(mesh, part), "part_to_source": _distance(part, mesh)}
    limits = {"p95_mm": .5, "p99_mm": 1., "max_mm": 4.}
    checks = {
        "cad": readback.isValid() and len(readback.Solids()) == 1
               and topology == Counter(f.geomType() for f in model.Faces())
               and topology["CYLINDER"] == len(ports) and topology["BSPLINE"] >= 2 and topology["PLANE"] == 1,
        "topology": part.is_volume and part.body_count == 1 and part.euler_number == mesh.euler_number,
        "volume": abs(part.volume / step_volume - 1) < .005 and roundtrip_error / step_volume < .0001,
        "deviation": all(d[k] < limit for d in deviations.values() for k, limit in limits.items()),
        "wall": wall["min_mm"] > 2.0,
    }
    if rules:
        checks["port_rules"] = all(passes_rule(local[r.index], r) for r in rules)
    return {
        "passed": all(checks.values()),
        "checks": {k: bool(v) for k, v in checks.items()},
        "rotation_profile": profile,
        "port_audit": {"local": local, "rules": [vars(r) for r in rules], "trials": trials},
        "method": "periodic_bicubic_skins_with_analytic_ports",
        "origin_mm": origin.tolist(),
        "ports": [{"center_mm": c.tolist(), "axis": n.tolist(), "diameter_mm": d} for c, n, d in ports],
        "step": {"valid": readback.isValid(), "faces": dict(topology), "solids": len(readback.Solids()),
                 "volume_mm3": step_volume, "roundtrip_volume_error_mm3": roundtrip_error},
        "stl": {"is_volume": part.is_volume, "watertight": part.is_watertight,
                "euler": int(part.euler_number), "faces": len(part.faces),
                "volume_mm3": part.volume, "bounds_mm": part.bounds.tolist()},
        "wall": {"untrimmed_skin_separation": wall, "source_floor_mm": floor, "minimum_required_mm": 2.0},
        "deviation": deviations,
        "deviation_limits": limits,
        "scope": [
            "Land uses the smaller of the STEP straight cylinder span and 180-section STL overlap at radius +0.025 mm.",
            "Only specified ports have local pass limits. Ports without a rule require separate review.",
            "Distances are sampled from triangle area to the other triangle surface using seed 631.",
            "Sample extrema do not bound the continuous surface.",
            "Skin separation is measured before cutting ports and trimming the base.",
            "Port axes and diameters are reconstructed estimates. Mating fits require separate verification.",
        ],
    }
