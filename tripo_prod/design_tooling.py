"""Geometric estimates for hollowing and two-sided mold access, in millimeters."""

import math
from numbers import Real

import manifold3d as m3d
import numpy as np
from scipy.ndimage import distance_transform_edt
import trimesh
import vtk
from vtk.util.numpy_support import numpy_to_vtk, vtk_to_numpy

from .preprocess import from_manifold, to_manifold, vtk_isosurface, vtk_voxelize_solid


def _positive(value, label):
    if isinstance(value, bool) or not isinstance(value, Real) or not math.isfinite(value) or value <= 0:
        raise ValueError(f"{label} must be positive and finite")
    return float(value)


def _valid(solid):
    return (isinstance(solid, m3d.Manifold) and solid.status() == m3d.Error.NoError
            and math.isfinite(solid.volume()) and solid.volume() > 0)


def _surface_distance(mesh):
    points = vtk.vtkPoints()
    points.SetData(numpy_to_vtk(np.asarray(mesh.vertices), deep=True))
    cells = vtk.vtkCellArray()
    cells.SetData(3, numpy_to_vtk(np.asarray(mesh.faces).ravel(), deep=True, array_type=vtk.VTK_ID_TYPE))
    poly = vtk.vtkPolyData()
    poly.SetPoints(points)
    poly.SetPolys(cells)
    locator = vtk.vtkImplicitPolyDataDistance()
    locator.SetInput(poly)

    def distances(xyz):
        values = vtk.vtkDoubleArray()
        values.SetNumberOfTuples(len(xyz))
        locator.FunctionValue(numpy_to_vtk(np.ascontiguousarray(xyz)), values)
        return np.abs(vtk_to_numpy(values))

    return distances


def hollow(body: m3d.Manifold, wall_mm: float, pitch_mm: float) -> tuple[m3d.Manifold, dict]:
    """Cut a single, closed cavity. Retain the source exterior and fail on breakthrough."""
    wall = _positive(wall_mm, "wall_mm")
    pitch = _positive(pitch_mm, "pitch_mm")
    if pitch > wall / 2:
        raise ValueError("use at least two grid intervals across the wall")
    if not _valid(body):
        raise ValueError("expected a valid positive Manifold")
    body, *debris = sorted(body.decompose(), key=lambda p: -p.volume())
    for p in debris:
        bb = np.array(p.bounding_box()).reshape(2, 3)
        if p.num_tri() != 4 or abs(p.volume()) > 1e-5 or max(bb[1] - bb[0]) > pitch:
            raise ValueError("expected one solid without pre-existing cavities")

    mesh = from_manifold(body)
    if min(mesh.extents) <= 2 * wall:
        raise ValueError("wall leaves no cavity")
    grid = np.ceil(mesh.extents / pitch) + 6
    if np.prod(grid) > 32_000_000:
        raise ValueError("voxel grid too large, increase pitch_mm")
    shape = tuple(int(v) for v in grid)
    center = mesh.bounds.mean(axis=0)
    origin = center - 0.5 * (grid - 1) * pitch
    inside = vtk_voxelize_solid(mesh, origin, pitch, shape)
    # Include surface samples to capture narrow recesses between scanlines.
    surface = np.vstack((mesh.vertices, mesh.triangles_center))
    ids = np.rint((surface - origin) / pitch).astype(int)
    inside[tuple(ids.T)] = False
    field = distance_transform_edt(inside, sampling=pitch).astype(np.float32)
    # Replace the grid estimate in the offset band by actual point-to-triangle distances.
    distance = _surface_distance(mesh)
    band = np.where((field > wall - 1.05 * pitch) & (field < wall + 1.7 * pitch))
    field[band] = distance(origin + np.column_stack(band) * pitch)
    level = wall + 0.5 * pitch
    if field.max() <= level:
        raise ValueError("wall leaves no resolved cavity")
    inner = to_manifold(vtk_isosurface(field, origin, pitch, level))
    if not _valid(inner) or len(inner.decompose()) != 1:
        raise ValueError("offset produced an invalid or disconnected cavity")
    cavity = inner.simplify(0.30 * pitch)
    if not _valid(cavity) or len(cavity.decompose()) != 1:
        raise ValueError("cavity simplification failed")

    # min_gap(body, cavity) is zero by containment. Use the exterior solid instead.
    envelope = m3d.Manifold.cube((mesh.extents + 4 * pitch).tolist(), center=True).translate(center.tolist())
    outside = envelope - body
    if not _valid(outside):
        raise ValueError("cannot measure exterior clearance")
    gap = float(outside.min_gap(cavity, wall + 2 * pitch))
    shell = body - cavity
    if (not _valid(shell) or not math.isfinite(gap) or gap <= 0
            or not math.isclose(body.volume() - shell.volume(), cavity.volume(), rel_tol=1e-7)
            or sorted(np.sign(s.volume()) for s in shell.decompose()) != [-1, 1]):
        raise ValueError("cavity is not fully enclosed by the original surface")
    if gap < wall - 0.5 * pitch:
        raise ValueError(f"local clearance {gap:.4f} mm below wall minus half a pitch")

    core_mesh = from_manifold(cavity)
    samples = np.vstack((core_mesh.vertices, core_mesh.triangles_center))
    thickness = distance(samples)
    if not np.isfinite(thickness).all() or thickness.min() < wall - 0.5 * pitch:
        raise ValueError("local wall samples failed clearance check")
    return shell, {
        "method": "voxel offset with triangle-distance refinement and exterior solid clearance",
        "wall_mm": wall, "pitch_mm": pitch, "cavity_volume_mm3": float(cavity.volume()),
        "cavity_faces": cavity.num_tri(), "sample_count": len(samples),
        "removed_debris_count": len(debris), "removed_debris_mm3": sum(abs(p.volume()) for p in debris),
        "exterior_clearance_mm": gap, "offset_level_mm": level,
        "estimated_wall_range_mm": [min(gap, float(thickness.min())), float(thickness.max())],
        "wall_percentiles_mm": dict(zip(("p05", "p50", "p95"), np.percentile(thickness, [5, 50, 95]).tolist())),
        "thinnest_point_mm": samples[np.argmin(thickness)].tolist(),
        "thinnest_sample_mm": float(thickness.min()),
        "limitations": [
            "Digital estimate before parting. Check again after adding features and openings.",
            "Minimum includes exterior clearance. Maximum and point location use inner vertices and face centers.",
            "Nearest-surface distances do not bound bulk thickness at corners, ribs or other solid features.",
        ],
    }


def tooling_review(parts: dict[str, m3d.Manifold], min_draft_deg: float) -> dict:
    """Sample directional visibility by area. Test parallel walls from both sides."""
    angle = _positive(min_draft_deg, "min_draft_deg")
    if angle >= 90 or not isinstance(parts, dict) or not parts:
        raise ValueError("expected nonempty parts and 0 < min_draft_deg < 90")
    report = {
        "ready_for_tooling": False, "min_draft_deg": angle, "parts": {},
        "method": "area-weighted surface samples, outward normal offset and fixed-axis ray casts",
        "area_basis": "per-direction facing and parallel samples; parallel faces appear on both sides",
        "unverified": [
            "Sampling can miss small features. Confirm parting surfaces, shutoffs, side actions and ejection.",
            "Validate resin, shrinkage, tolerances, cooling, gating, fill and warpage.",
            "Structural loads, physical assembly, tool manufacture and mold trials remain unverified.",
        ],
    }
    limit = math.sin(math.radians(angle))
    for name, solid in parts.items():
        if not isinstance(name, str) or not name.strip() or not _valid(solid):
            raise ValueError("expected named positive solids")
        mesh = from_manifold(solid)
        points, faces = trimesh.sample.sample_surface(mesh, 8192, seed=42)
        normals = mesh.face_normals[faces]
        span = float(np.linalg.norm(mesh.extents))
        starts = points + max(1e-6, span * 1e-7) * normals
        review = []
        entry = {"sample_count": len(points), "area_mm2": float(mesh.area), "review": review}
        for label, sign in (("+Z", 1), ("-Z", -1)):
            dot = normals[:, 2] * sign
            facing = np.flatnonzero(dot >= -1e-9)
            if not len(facing):
                raise ValueError(f"{name}: no samples for {label}")
            move = np.array([0, 0, sign * 2 * span])
            blocked = [i for i in facing if solid.ray_cast(starts[i].tolist(), (starts[i] + move).tolist())]
            shallow = facing[dot[facing] < limit]
            entry[label] = {
                "samples": len(facing), "insufficient_draft_pct": 100 * len(shallow) / len(facing),
                "undercut_pct": 100 * len(blocked) / len(facing),
                "low_draft_examples_mm": points[shallow[:4]].tolist(),
                "obstructed_examples_mm": points[blocked[:4]].tolist(),
            }
            if len(shallow):
                review.append(f"{label}: check low draft and texture allowances.")
            if blocked:
                review.append(f"{label}: review obstructed areas for side actions or a different split.")
        report["parts"][name] = entry
    return report
