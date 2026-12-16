"""Stage 6A: 3-Tier OpenCascade (OCP) B-Rep / NURBS STEP exporter with round-trip verification.

Tier A: Exact Geom_SurfaceOfRevolution (BRepPrimAPI_MakeRevol) for axisymmetric vessels/products.
Tier B: Analytical planes, cylinders, cones, spheres + unified facets (>=55% analytical area).
Tier C: Watertight PN-Quad bicubic Bezier NURBS closed solid (Geom_BezierSurface) for organic/hybrid products (<55% analytical).
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Tuple

import fast_simplification
import numpy as np
from OCP.Bnd import Bnd_Box
from OCP.BRep import BRep_Builder, BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepBuilderAPI import (
    BRepBuilderAPI_MakeEdge,
    BRepBuilderAPI_MakeFace,
    BRepBuilderAPI_MakePolygon,
    BRepBuilderAPI_MakeSolid,
    BRepBuilderAPI_MakeWire,
    BRepBuilderAPI_Sewing,
)
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepLib import BRepLib
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepPrimAPI import BRepPrimAPI_MakeRevol
from OCP.GCE2d import GCE2d_MakeSegment
from OCP.Geom import (
    Geom_BezierSurface,
    Geom_ConicalSurface,
    Geom_CylindricalSurface,
    Geom_SphericalSurface,
)
from OCP.GeomAbs import (
    GeomAbs_BSplineSurface,
    GeomAbs_C2,
    GeomAbs_Cone,
    GeomAbs_Cylinder,
    GeomAbs_Plane,
    GeomAbs_Sphere,
    GeomAbs_SurfaceOfRevolution,
)
from OCP.GeomAPI import GeomAPI_PointsToBSpline
from OCP.gp import gp_Ax1, gp_Ax3, gp_Dir, gp_Pln, gp_Pnt, gp_Pnt2d
from OCP.Interface import Interface_Static
from OCP.ShapeFix import ShapeFix_Face, ShapeFix_Shape, ShapeFix_Shell, ShapeFix_Solid
from OCP.ShapeUpgrade import ShapeUpgrade_UnifySameDomain
from OCP.STEPControl import STEPControl_AsIs, STEPControl_Reader, STEPControl_Writer
from OCP.TColgp import TColgp_Array1OfPnt, TColgp_Array2OfPnt
from OCP.TopAbs import TopAbs_FACE, TopAbs_SHELL, TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS, TopoDS_Compound
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree
from shapely.geometry import Polygon
import trimesh

from .blender_backend import run_blender_quad_remesh_for_nurbs
from .config import OptimizationConfig
from .diagnostics import bounded_closest_distances
from .preprocess import from_manifold, to_manifold, vtk_isosurface, vtk_voxelize_solid
from .primitives import PrimitiveModel, PrimitivePatch


def _orthonormal_basis(axis: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    a = axis / np.maximum(np.linalg.norm(axis), 1e-15)
    ref = np.array([1.0, 0.0, 0.0]) if abs(a[0]) < 0.85 else np.array([0.0, 1.0, 0.0])
    u = np.cross(a, ref)
    u /= np.linalg.norm(u)
    v = np.cross(a, u)
    return u, v, a


def _extract_patch_boundary_loops(faces: np.ndarray, face_indices: np.ndarray) -> List[List[int]]:
    """Extract ordered closed vertex boundary loops for a subset of mesh faces."""
    sub = faces[face_indices]
    directed: Dict[Tuple[int, int], int] = {}
    all_edges = []
    for f in sub:
        for a, b in ((int(f[0]), int(f[1])), (int(f[1]), int(f[2])), (int(f[2]), int(f[0]))):
            all_edges.append((a, b))
            directed[(a, b)] = directed.get((a, b), 0) + 1

    adj: Dict[int, List[int]] = {}
    for a, b in all_edges:
        if (b, a) not in directed:
            adj.setdefault(a, []).append(b)

    loops: List[List[int]] = []
    while adj:
        start = next(iter(adj))
        cur = start
        loop = [start]
        visited_edges = set()
        for _ in range(len(all_edges) + 5):
            nbrs = adj.get(cur)
            if not nbrs:
                break
            nxt = nbrs.pop(0)
            if not nbrs:
                adj.pop(cur, None)
            if (cur, nxt) in visited_edges:
                break
            visited_edges.add((cur, nxt))
            if nxt == start:
                if len(loop) >= 3:
                    loops.append(loop)
                break
            loop.append(nxt)
            cur = nxt
    return loops


def _polygon_area_2d(xy: np.ndarray) -> float:
    x, y = xy[:, 0], xy[:, 1]
    return 0.5 * float(np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y))


def _simplify_2d_uv_loop(uv: np.ndarray, u_tol: float, v_tol: float) -> np.ndarray:
    if len(uv) <= 4:
        return uv
    kept = [uv[0]]
    for pt in uv[1:]:
        du = abs(pt[0] - kept[-1][0])
        dv = abs(pt[1] - kept[-1][1])
        if du > u_tol * 0.25 or dv > v_tol * 0.25:
            kept.append(pt)
    if len(kept) > 3:
        du = abs(kept[-1][0] - kept[0][0])
        dv = abs(kept[-1][1] - kept[0][1])
        if du <= u_tol * 0.25 and dv <= v_tol * 0.25:
            kept.pop()
    return np.asarray(kept, dtype=np.float64)


def _split_azimuthal_subsets(
    verts: np.ndarray,
    faces: np.ndarray,
    face_indices: np.ndarray,
    ref_origin: np.ndarray,
    u_dir: np.ndarray,
    v_dir: np.ndarray,
) -> List[np.ndarray]:
    """Split >170 deg quadric patches across the azimuthal seam to prevent periodic p-curve wrap."""
    fc = np.mean(verts[faces[face_indices]], axis=1)
    diff_fc = fc - ref_origin
    angles = np.arctan2(diff_fc @ v_dir, diff_fc @ u_dir)
    angles_02 = np.mod(angles, 2.0 * np.pi)
    sorted_a = np.sort(angles_02)
    gaps = np.diff(np.concatenate([sorted_a, [sorted_a[0] + 2.0 * np.pi]]))
    span = float(2.0 * np.pi - np.max(gaps))

    if span > np.radians(170.0):
        sub_sets = [
            face_indices[(angles >= -np.pi) & (angles < 0.0)],
            face_indices[(angles >= 0.0) & (angles <= np.pi)],
        ]
        if len(sub_sets[0]) == 0 or len(sub_sets[1]) == 0:
            return [face_indices]
        return sub_sets
    return [face_indices]


def _build_plane_face(
    verts: np.ndarray,
    faces: np.ndarray,
    patch: PrimitivePatch,
    diag: float,
) -> Optional[Any]:
    """Construct trimmed OCCT Geom_Plane face with outer + inner hole wires."""
    loops = _extract_patch_boundary_loops(faces, patch.face_indices)
    if not loops:
        return None

    normal = patch.params["normal"]
    offset = float(patch.params["offset"])
    u, v, n = _orthonormal_basis(normal)
    origin = offset * n

    poly_loops: List[Tuple[float, np.ndarray]] = []
    simp_tol = max(0.05, 0.0008 * diag)
    min_loop_area = max(0.25, 1e-4 * float(patch.area))
    for lp in loops:
        pts3 = verts[lp]
        pts3 = pts3 - ((pts3 @ n) - offset)[:, None] * n[None, :]
        pts2 = np.column_stack([(pts3 - origin) @ u, (pts3 - origin) @ v])
        if len(pts2) >= 3:
            try:
                pg = Polygon(pts2)
                if not pg.is_valid:
                    pg = pg.buffer(0)
                if pg.geom_type == "MultiPolygon" and len(pg.geoms) > 0:
                    pg = max(pg.geoms, key=lambda g: g.area)
                if pg.is_valid and not pg.is_empty and pg.geom_type == "Polygon":
                    if len(pg.exterior.coords) > 12:
                        pg = pg.simplify(simp_tol, preserve_topology=True)
                    if pg.geom_type == "Polygon" and not pg.is_empty:
                        pts2 = np.asarray(pg.exterior.coords[:-1], dtype=np.float64)
            except Exception:
                pass
        if len(pts2) < 3:
            continue
        area2 = _polygon_area_2d(pts2)
        if abs(area2) < min_loop_area:
            continue
        poly_loops.append((area2, pts2))

    if not poly_loops:
        return None

    poly_loops.sort(key=lambda t: -abs(t[0]))
    pln = gp_Pln(gp_Ax3(gp_Pnt(*origin), gp_Dir(*n), gp_Dir(*u)))

    def make_wire(pts2: np.ndarray, want_ccw: bool):
        area2 = _polygon_area_2d(pts2)
        arr = pts2 if (area2 > 0) == want_ccw else pts2[::-1]
        pb = BRepBuilderAPI_MakePolygon()
        for x2, y2 in arr:
            p3 = origin + x2 * u + y2 * v
            pb.Add(gp_Pnt(float(p3[0]), float(p3[1]), float(p3[2])))
        pb.Close()
        if not pb.IsDone():
            return None
        return pb.Wire()

    outer_w = make_wire(poly_loops[0][1], want_ccw=True)
    if outer_w is None:
        return None

    outer_pg = Polygon(poly_loops[0][1])
    if not outer_pg.is_valid:
        try:
            outer_pg = outer_pg.buffer(0)
        except Exception:
            pass
    outer_inner = outer_pg.buffer(-1e-3) if (outer_pg.is_valid and not outer_pg.is_empty) else None
    accepted_holes: List[Polygon] = []

    fb = BRepBuilderAPI_MakeFace(pln, outer_w, True)
    for _, hole_pts2 in poly_loops[1:]:
        if outer_inner is not None:
            h_pg = Polygon(hole_pts2)
            if not (h_pg.is_valid and not h_pg.is_empty and h_pg.within(outer_inner)):
                continue
            if any(h_pg.intersects(prev) for prev in accepted_holes):
                continue
            accepted_holes.append(h_pg)
        hw = make_wire(hole_pts2, want_ccw=False)
        if hw is not None:
            fb.Add(hw)

    if not fb.IsDone():
        return None
    ff = ShapeFix_Face(fb.Face())
    ff.Perform()
    face = ff.Face()
    if BRepCheck_Analyzer(face).IsValid():
        return face
    return None


def _build_uv_trimmed_faces(
    verts: np.ndarray,
    faces: np.ndarray,
    sub_sets: List[np.ndarray],
    geom_surf: Any,
    uv_from_pts: Callable[[np.ndarray], np.ndarray],
    metric_scale: Tuple[float, float],
    want_ccw: bool,
    diag: float,
    v_tol: Optional[float] = None,
) -> List[Any]:
    """Build valid 2D-trimmed faces on any periodic quadric OCCT surface with metric simplification & Bnd_Box check."""
    simp_mm = max(0.08, 0.0015 * diag)
    su, sv = max(float(metric_scale[0]), 1e-4), max(float(metric_scale[1]), 1e-4)
    v_simplify_tol = float(v_tol) if v_tol is not None else simp_mm

    built_faces: List[Any] = []
    for fset in sub_sets:
        if len(fset) < 4:
            continue
        loops = _extract_patch_boundary_loops(faces, fset)
        if not loops:
            return []

        uv_loops = []
        for lp in loops:
            uv = uv_from_pts(verts[lp])
            ang_unwrap = np.unwrap(uv[:, 0])
            mean_a = float(np.mean(ang_unwrap))
            if mean_a < 0:
                ang_unwrap += 2.0 * np.pi * np.ceil(-mean_a / (2.0 * np.pi))
            uv = np.column_stack([ang_unwrap, uv[:, 1]])
            uv_mm = np.column_stack([uv[:, 0] * su, uv[:, 1] * sv])
            try:
                pg = Polygon(uv_mm)
                if not pg.is_valid:
                    pg = pg.buffer(0)
                if pg.geom_type == "MultiPolygon" and len(pg.geoms) > 0:
                    pg = max(pg.geoms, key=lambda g: g.area)
                if pg.is_valid and not pg.is_empty and pg.geom_type == "Polygon":
                    pg = pg.simplify(simp_mm, preserve_topology=True)
                    if pg.geom_type == "Polygon" and not pg.is_empty:
                        arr_mm = np.asarray(pg.exterior.coords[:-1], dtype=np.float64)
                        uv = np.column_stack([arr_mm[:, 0] / su, arr_mm[:, 1] / sv])
            except Exception:
                pass
            uv = _simplify_2d_uv_loop(uv, u_tol=0.005, v_tol=v_simplify_tol)
            if len(uv) >= 3:
                uv_loops.append((abs(_polygon_area_2d(uv)), uv))

        if not uv_loops:
            return []
        uv_loops.sort(key=lambda t: -t[0])

        _, outer_uv = uv_loops[0]
        if (_polygon_area_2d(outer_uv) > 0) != want_ccw:
            outer_uv = outer_uv[::-1]

        wb = BRepBuilderAPI_MakeWire()
        ok = True
        for i in range(len(outer_uv)):
            p1 = outer_uv[i]
            p2 = outer_uv[(i + 1) % len(outer_uv)]
            if np.hypot(p2[0] - p1[0], p2[1] - p1[1]) < 1e-6:
                continue
            seg = GCE2d_MakeSegment(gp_Pnt2d(float(p1[0]), float(p1[1])), gp_Pnt2d(float(p2[0]), float(p2[1]))).Value()
            e = BRepBuilderAPI_MakeEdge(seg, geom_surf)
            if not e.IsDone():
                ok = False
                break
            wb.Add(e.Edge())
        if not ok or not wb.IsDone():
            return []

        wire = wb.Wire()
        BRepLib.BuildCurves3d_s(wire)
        fb = BRepBuilderAPI_MakeFace(geom_surf, wire, True)
        if not fb.IsDone():
            return []
        ff = ShapeFix_Face(fb.Face())
        ff.Perform()
        face = ff.Face()
        if not BRepCheck_Analyzer(face).IsValid():
            return []

        f_verts = verts[np.unique(faces[fset].ravel())]
        pmin, pmax = np.min(f_verts, axis=0), np.max(f_verts, axis=0)
        box = Bnd_Box()
        BRepBndLib.Add_s(face, box)
        xmin, ymin, zmin, xmax, ymax, zmax = box.Get()
        pad = 0.15 * diag
        if (
            xmin < pmin[0] - pad
            or ymin < pmin[1] - pad
            or zmin < pmin[2] - pad
            or xmax > pmax[0] + pad
            or ymax > pmax[1] + pad
            or zmax > pmax[2] + pad
        ):
            return []
        built_faces.append(face)

    return built_faces


def _build_cylinder_faces(verts: np.ndarray, faces: np.ndarray, patch: PrimitivePatch, diag: float) -> List[Any]:
    axis = patch.params["axis"]
    center = patch.params["center"]
    radius = float(patch.params["radius"])
    outward = bool(patch.params.get("outward", True))
    u_dir, v_dir, ax = _orthonormal_basis(axis)
    sub_sets = _split_azimuthal_subsets(verts, faces, patch.face_indices, center, u_dir, v_dir)
    cyl_surf = Geom_CylindricalSurface(gp_Ax3(gp_Pnt(*center), gp_Dir(*ax), gp_Dir(*u_dir)), radius)

    def uv_fn(pts3: np.ndarray) -> np.ndarray:
        d = pts3 - center
        return np.column_stack([np.arctan2(d @ v_dir, d @ u_dir), d @ ax])

    return _build_uv_trimmed_faces(
        verts, faces, sub_sets, cyl_surf, uv_fn, (radius, 1.0), outward, diag
    )


def _build_cone_faces(verts: np.ndarray, faces: np.ndarray, patch: PrimitivePatch, diag: float) -> List[Any]:
    apex = patch.params["apex"]
    axis = patch.params["axis"]
    half_angle = float(patch.params["half_angle"])
    outward = bool(patch.params.get("outward", True))
    u_dir, v_dir, ax = _orthonormal_basis(axis)

    patch_verts = verts[np.unique(faces[patch.face_indices].ravel())]
    z_vals = (patch_verts - apex) @ ax
    z_mid = float(np.median(z_vals))
    if z_mid <= 0.02 * diag:
        return []
    ref_origin = apex + z_mid * ax
    r_mid = float(z_mid * np.tan(half_angle))
    cos_ha = max(float(np.cos(half_angle)), 1e-4)

    sub_sets = _split_azimuthal_subsets(verts, faces, patch.face_indices, ref_origin, u_dir, v_dir)
    cone_surf = Geom_ConicalSurface(gp_Ax3(gp_Pnt(*ref_origin), gp_Dir(*ax), gp_Dir(*u_dir)), half_angle, r_mid)

    def uv_fn(pts3: np.ndarray) -> np.ndarray:
        d = pts3 - ref_origin
        return np.column_stack([np.arctan2(d @ v_dir, d @ u_dir), (d @ ax) / cos_ha])

    return _build_uv_trimmed_faces(
        verts, faces, sub_sets, cone_surf, uv_fn, (max(r_mid, 1.0), 1.0), outward, diag
    )


def _build_sphere_faces(verts: np.ndarray, faces: np.ndarray, patch: PrimitivePatch, diag: float) -> List[Any]:
    center = patch.params["center"]
    radius = float(patch.params["radius"])
    outward = bool(patch.params.get("outward", True))
    u_dir, v_dir, ax = _orthonormal_basis(np.array([0.0, 0.0, 1.0]))

    patch_verts = verts[np.unique(faces[patch.face_indices].ravel())]
    lats = np.arcsin(np.clip(((patch_verts - center) @ ax) / max(radius, 1e-6), -1.0, 1.0))
    if float(np.max(np.abs(lats))) > np.radians(82.0):
        return []

    cos_ref = max(float(np.cos(np.mean(lats))), 0.25)
    sub_sets = _split_azimuthal_subsets(verts, faces, patch.face_indices, center, u_dir, v_dir)
    sph_surf = Geom_SphericalSurface(gp_Ax3(gp_Pnt(*center), gp_Dir(*ax), gp_Dir(*u_dir)), radius)

    def uv_fn(pts3: np.ndarray) -> np.ndarray:
        d = pts3 - center
        return np.column_stack([
            np.arctan2(d @ v_dir, d @ u_dir),
            np.arcsin(np.clip((d @ ax) / max(radius, 1e-6), -0.9999, 0.9999)),
        ])

    return _build_uv_trimmed_faces(
        verts,
        faces,
        sub_sets,
        sph_surf,
        uv_fn,
        (radius * cos_ref, radius),
        outward,
        diag,
        v_tol=max(0.08, 0.0015 * diag) / max(radius, 1e-6),
    )


def _build_facet_faces(
    verts: np.ndarray,
    faces: np.ndarray,
    face_indices: np.ndarray,
    max_tris: int = 3500,
) -> List[Any]:
    """Build planar B-Rep faces for fallback/freeform patch triangles (decimated cleanly to stay lightweight)."""
    sub_f = faces[face_indices]
    uniq_v, inv = np.unique(sub_f.ravel(), return_inverse=True)
    sub_v = verts[uniq_v]
    local_f = inv.reshape(-1, 3)

    if len(local_f) > max_tris:
        try:
            v_s, f_s = fast_simplification.simplify(
                sub_v.astype(np.float64),
                local_f.astype(np.int64),
                target_count=max_tris,
                agg=5,
            )
            if len(f_s) >= 4:
                sub_v, local_f = v_s, f_s
        except Exception:
            pass

    out_faces: List[Any] = []
    for tri in local_f:
        p0, p1, p2 = sub_v[tri[0]], sub_v[tri[1]], sub_v[tri[2]]
        if np.linalg.norm(np.cross(p1 - p0, p2 - p0)) < 1e-8:
            continue
        pb = BRepBuilderAPI_MakePolygon()
        pb.Add(gp_Pnt(float(p0[0]), float(p0[1]), float(p0[2])))
        pb.Add(gp_Pnt(float(p1[0]), float(p1[1]), float(p1[2])))
        pb.Add(gp_Pnt(float(p2[0]), float(p2[1]), float(p2[2])))
        pb.Close()
        if not pb.IsDone():
            continue
        fb = BRepBuilderAPI_MakeFace(pb.Wire(), True)
        if fb.IsDone():
            out_faces.append(fb.Face())
    return out_faces


def _face_connected_subsets(faces: np.ndarray, face_indices: np.ndarray) -> List[np.ndarray]:
    """Partition `face_indices` into edge-connected face components sorted largest-first."""
    if len(face_indices) <= 1:
        return [face_indices]
    sub = faces[face_indices]
    edge_map: Dict[Tuple[int, int], int] = {}
    rows: List[int] = []
    cols: List[int] = []
    for li, tri in enumerate(sub):
        t0, t1, t2 = int(tri[0]), int(tri[1]), int(tri[2])
        for a, b in ((t0, t1), (t1, t2), (t2, t0)):
            key = (a, b) if a < b else (b, a)
            prev = edge_map.get(key)
            if prev is not None:
                rows.extend([prev, li])
                cols.extend([li, prev])
            else:
                edge_map[key] = li
    if not rows:
        return [np.array([fi], dtype=np.int64) for fi in face_indices]
    graph = coo_matrix(
        (np.ones(len(rows), dtype=np.int8), (rows, cols)),
        shape=(len(face_indices), len(face_indices)),
    )
    nc, labels = connected_components(graph, directed=False)
    comps = [face_indices[labels == ci] for ci in range(nc)]
    comps.sort(key=lambda arr: -len(arr))
    return comps


def _build_exact_plane_face(
    verts: np.ndarray,
    faces: np.ndarray,
    face_indices: np.ndarray,
    params: Dict[str, Any],
) -> Optional[Any]:
    """Construct an unsimplified 1-to-1 topological Geom_Plane face with strict hole checks."""
    loops = _extract_patch_boundary_loops(faces, face_indices)
    if not loops:
        return None
    u, v, n = _orthonormal_basis(params["normal"])
    offset = float(params["offset"])
    origin = offset * n

    poly_loops: List[Tuple[float, np.ndarray, Polygon]] = []
    for lp in loops:
        if len(lp) < 3:
            return None
        pts3 = verts[lp] - ((verts[lp] @ n) - offset)[:, None] * n[None, :]
        pts2 = np.column_stack([(pts3 - origin) @ u, (pts3 - origin) @ v])
        diffs = np.linalg.norm(pts2 - np.roll(pts2, -1, axis=0), axis=1)
        pts2 = pts2[diffs > 1e-5]
        if len(pts2) < 3:
            return None
        pg = Polygon(pts2)
        if not pg.is_valid or pg.is_empty:
            return None
        area2 = _polygon_area_2d(pts2)
        if abs(area2) < 1e-3:
            return None
        poly_loops.append((area2, pts2, pg))

    poly_loops.sort(key=lambda t: -abs(t[0]))
    _, outer_pts2, outer_pg = poly_loops[0]
    outer_in = outer_pg.buffer(-1e-4)
    accepted_holes: List[Polygon] = []
    for _, _, h_pg in poly_loops[1:]:
        if not h_pg.within(outer_in):
            return None
        if any(h_pg.intersects(prev) for prev in accepted_holes):
            return None
        accepted_holes.append(h_pg)

    pln = gp_Pln(gp_Ax3(gp_Pnt(*origin), gp_Dir(*n), gp_Dir(*u)))

    def make_wire(pts2: np.ndarray, want_ccw: bool):
        area2 = _polygon_area_2d(pts2)
        arr = pts2 if (area2 > 0) == want_ccw else pts2[::-1]
        pb = BRepBuilderAPI_MakePolygon()
        for x2, y2 in arr:
            p3 = origin + x2 * u + y2 * v
            pb.Add(gp_Pnt(float(p3[0]), float(p3[1]), float(p3[2])))
        pb.Close()
        return pb.Wire() if pb.IsDone() else None

    outer_w = make_wire(outer_pts2, want_ccw=True)
    if outer_w is None:
        return None
    fb = BRepBuilderAPI_MakeFace(pln, outer_w, True)
    for _, hole_pts2, _ in poly_loops[1:]:
        hw = make_wire(hole_pts2, want_ccw=False)
        if hw is None:
            return None
        fb.Add(hw)
    if not fb.IsDone():
        return None
    ff = ShapeFix_Face(fb.Face())
    ff.Perform()
    face = ff.Face()
    return face if BRepCheck_Analyzer(face).IsValid() else None


def _build_exact_uv_face(
    verts: np.ndarray,
    faces: np.ndarray,
    fset: np.ndarray,
    geom_surf: Any,
    uv_from_pts: Callable[[np.ndarray], np.ndarray],
    want_ccw: bool,
) -> Optional[Any]:
    """Construct a single unsimplified 1-to-1 topological UV-trimmed face on an analytical quadric."""
    if len(fset) < 4:
        return None
    loops = _extract_patch_boundary_loops(faces, fset)
    if len(loops) != 1:
        return None
    uv = uv_from_pts(verts[loops[0]])
    ang = np.unwrap(uv[:, 0])
    mean_a = float(np.mean(ang))
    if mean_a < 0.0:
        ang += 2.0 * np.pi * np.ceil(-mean_a / (2.0 * np.pi))
    uv = np.column_stack([ang, uv[:, 1]])
    diffs = np.hypot(
        np.diff(np.append(uv[:, 0], uv[0, 0])),
        np.diff(np.append(uv[:, 1], uv[0, 1])),
    )
    uv = uv[diffs > 1e-6]
    if len(uv) < 3:
        return None
    pg = Polygon(uv)
    if not pg.is_valid or pg.is_empty:
        return None
    if (_polygon_area_2d(uv) > 0) != want_ccw:
        uv = uv[::-1]

    wb = BRepBuilderAPI_MakeWire()
    for i in range(len(uv)):
        p1, p2 = uv[i], uv[(i + 1) % len(uv)]
        seg = GCE2d_MakeSegment(
            gp_Pnt2d(float(p1[0]), float(p1[1])),
            gp_Pnt2d(float(p2[0]), float(p2[1])),
        ).Value()
        edge_maker = BRepBuilderAPI_MakeEdge(seg, geom_surf)
        if not edge_maker.IsDone():
            return None
        wb.Add(edge_maker.Edge())
    if not wb.IsDone():
        return None

    wire = wb.Wire()
    BRepLib.BuildCurves3d_s(wire)
    fb = BRepBuilderAPI_MakeFace(geom_surf, wire, True)
    if not fb.IsDone():
        return None
    ff = ShapeFix_Face(fb.Face())
    ff.Perform()
    face = ff.Face()
    return face if BRepCheck_Analyzer(face).IsValid() else None


def _try_build_watertight_analytical_tier_b(
    mesh: trimesh.Trimesh,
    prim_model: PrimitiveModel,
    diag: float,
) -> Tuple[Optional[Any], bool]:
    """Close Tier B analytical+facet B-Rep via <=2800-face 1-to-1 topological manifold patches."""
    if len(mesh.faces) < 16 or not prim_model.patches or len(prim_model.face_patch_ids) != len(mesh.faces):
        return None, False

    work = mesh
    if len(work.faces) > 2800 or not work.is_watertight:
        man = to_manifold(mesh)
        best_cand: Optional[trimesh.Trimesh] = None
        if man is not None:
            for eps_f in (0.0012, 0.0022, 0.0038, 0.0065, 0.0110, 0.0180):
                try:
                    cand = from_manifold(man.simplify(eps_f * diag))
                except Exception:
                    continue
                if cand.is_watertight and len(cand.faces) >= 64:
                    if best_cand is None or len(cand.faces) < len(best_cand.faces):
                        best_cand = cand
                    if len(cand.faces) <= 2800:
                        work = cand
                        break
            else:
                if best_cand is not None:
                    work = best_cand

    if len(work.faces) > 2800 and work.is_watertight:
        v_in = np.asarray(work.vertices, dtype=np.float64)
        f_in = np.asarray(work.faces, dtype=np.int64)
        for agg in (6, 7, 8, 9):
            try:
                v_s, f_s = fast_simplification.simplify(v_in, f_in, target_count=2200, agg=agg)
                cand2 = trimesh.Trimesh(vertices=v_s, faces=f_s, process=True)
                if cand2.is_watertight and 64 <= len(cand2.faces) <= 2800:
                    work = cand2
                    break
            except Exception:
                continue

    if (not work.is_watertight) or len(work.faces) > 2800 or len(work.faces) < 12:
        return None, False

    tree = cKDTree(np.asarray(mesh.triangles_center, dtype=np.float64))
    _, idx = tree.query(np.asarray(work.triangles_center, dtype=np.float64), k=1)
    f_pid = prim_model.face_patch_ids[idx]

    verts = np.asarray(work.vertices, dtype=np.float64)
    faces = np.asarray(work.faces, dtype=np.int64)
    fnorms = np.asarray(work.face_normals, dtype=np.float64)
    fcens = np.asarray(work.triangles_center, dtype=np.float64)

    vfaces: List[Any] = []
    for pid, patch in prim_model.patches.items():
        f_idx_all = np.flatnonzero(f_pid == pid)
        if len(f_idx_all) == 0:
            continue

        if patch.ptype == "plane":
            n = patch.params["normal"]
            off = float(patch.params["offset"])
            plane_tol = max(0.35, 0.0035 * diag)
            good_mask = (fnorms[f_idx_all] @ n >= 0.80) & (np.abs((fcens[f_idx_all] @ n) - off) <= plane_tol)
            bad_idx = f_idx_all[~good_mask]
            good_idx = f_idx_all[good_mask]
            if len(bad_idx) > 0:
                vfaces.extend(_build_facet_faces(verts, faces, bad_idx, max_tris=len(bad_idx) + 16))
            for comp_idx in _face_connected_subsets(faces, good_idx):
                pf = _build_exact_plane_face(verts, faces, comp_idx, patch.params) if len(comp_idx) >= 6 else None
                if pf is not None:
                    vfaces.append(pf)
                else:
                    vfaces.extend(_build_facet_faces(verts, faces, comp_idx, max_tris=len(comp_idx) + 16))
            continue

        if patch.ptype == "cylinder":
            u_dir, v_dir, ax = _orthonormal_basis(patch.params["axis"])
            center = patch.params["center"]
            radius = float(patch.params["radius"])
            outward = bool(patch.params.get("outward", True))
            d_c = fcens[f_idx_all] - center
            rad_v = d_c - (d_c @ ax)[:, None] * ax[None, :]
            rad_len = np.linalg.norm(rad_v, axis=1)
            rad_n = rad_v / np.maximum(rad_len[:, None], 1e-8)
            if not outward:
                rad_n = -rad_n
            dist_r = np.abs(rad_len - radius)
            cyl_tol = max(0.45, 0.004 * diag)
            good_mask = (np.sum(fnorms[f_idx_all] * rad_n, axis=1) >= 0.65) & (dist_r <= cyl_tol)
            bad_idx = f_idx_all[~good_mask]
            good_idx = f_idx_all[good_mask]
            if len(bad_idx) > 0:
                vfaces.extend(_build_facet_faces(verts, faces, bad_idx, max_tris=len(bad_idx) + 16))
            cyl_surf = Geom_CylindricalSurface(gp_Ax3(gp_Pnt(*center), gp_Dir(*ax), gp_Dir(*u_dir)), radius)

            def cyl_uv_fn(pts3: np.ndarray, c=center, ud=u_dir, vd=v_dir, a=ax) -> np.ndarray:
                d = pts3 - c
                return np.column_stack([np.arctan2(d @ vd, d @ ud), d @ a])

            for comp_idx in _face_connected_subsets(faces, good_idx):
                for s_raw in _split_azimuthal_subsets(verts, faces, comp_idx, center, u_dir, v_dir):
                    for s_cc in _face_connected_subsets(faces, s_raw):
                        fc = _build_exact_uv_face(verts, faces, s_cc, cyl_surf, cyl_uv_fn, outward)
                        if fc is not None:
                            vfaces.append(fc)
                        else:
                            vfaces.extend(_build_facet_faces(verts, faces, s_cc, max_tris=len(s_cc) + 16))
            continue

        if patch.ptype == "sphere":
            center = patch.params["center"]
            radius = float(patch.params["radius"])
            outward = bool(patch.params.get("outward", True))
            u_dir, v_dir, ax = _orthonormal_basis(np.array([0.0, 0.0, 1.0]))
            p_v = verts[np.unique(faces[f_idx_all].ravel())]
            lats = np.arcsin(np.clip(((p_v - center) @ ax) / max(radius, 1e-6), -1.0, 1.0))
            if float(np.max(np.abs(lats))) <= np.radians(82.0):
                d_c = fcens[f_idx_all] - center
                rad_len = np.linalg.norm(d_c, axis=1)
                rad_n = d_c / np.maximum(rad_len[:, None], 1e-8)
                if not outward:
                    rad_n = -rad_n
                dist_r = np.abs(rad_len - radius)
                sph_tol = max(0.45, 0.004 * diag)
                good_mask = (np.sum(fnorms[f_idx_all] * rad_n, axis=1) >= 0.65) & (dist_r <= sph_tol)
                bad_idx = f_idx_all[~good_mask]
                good_idx = f_idx_all[good_mask]
                if len(bad_idx) > 0:
                    vfaces.extend(_build_facet_faces(verts, faces, bad_idx, max_tris=len(bad_idx) + 16))
                sph_surf = Geom_SphericalSurface(gp_Ax3(gp_Pnt(*center), gp_Dir(*ax), gp_Dir(*u_dir)), radius)

                def sph_uv_fn(pts3: np.ndarray, c=center, ud=u_dir, vd=v_dir, a=ax, r=radius) -> np.ndarray:
                    d = pts3 - c
                    return np.column_stack([
                        np.arctan2(d @ vd, d @ ud),
                        np.arcsin(np.clip((d @ a) / max(r, 1e-6), -0.9999, 0.9999)),
                    ])

                for comp_idx in _face_connected_subsets(faces, good_idx):
                    for s_raw in _split_azimuthal_subsets(verts, faces, comp_idx, center, u_dir, v_dir):
                        for s_cc in _face_connected_subsets(faces, s_raw):
                            fc = _build_exact_uv_face(verts, faces, s_cc, sph_surf, sph_uv_fn, outward)
                            if fc is not None:
                                vfaces.append(fc)
                            else:
                                vfaces.extend(_build_facet_faces(verts, faces, s_cc, max_tris=len(s_cc) + 16))
                continue

        vfaces.extend(_build_facet_faces(verts, faces, f_idx_all, max_tris=len(f_idx_all) + 16))

    if not vfaces:
        return None, False

    for tol in (0.08, 0.22, 0.45, 0.85):
        cand_sh, cand_cl = _sew_and_solidify(vfaces, tol, unify=False)
        if cand_cl and cand_sh is not None:
            return cand_sh, True
    return None, False


def _sew_and_solidify(face_list: List[Any], tol: float, unify: bool = False) -> Tuple[Any, bool]:
    """Sew faces tightly and convert single or multi-body closed valid shells to TopoDS_Solid(s)."""
    sewer = BRepBuilderAPI_Sewing(tol)
    for fc in face_list:
        sewer.Add(fc)
    sewer.Perform()
    cand = sewer.SewedShape()
    if not BRepCheck_Analyzer(cand).IsValid():
        return None, False

    if unify:
        try:
            up = ShapeUpgrade_UnifySameDomain(cand, True, True, False)
            up.Build()
            u_shape = up.Shape()
            if BRepCheck_Analyzer(u_shape).IsValid():
                cand = u_shape
        except Exception:
            pass

    c_faces = 0
    fe_all = TopExp_Explorer(cand, TopAbs_FACE)
    while fe_all.More():
        c_faces += 1
        fe_all.Next()

    shells: List[Any] = []
    sh_exp = TopExp_Explorer(cand, TopAbs_SHELL)
    while sh_exp.More():
        shells.append(TopoDS.Shell_s(sh_exp.Current()))
        sh_exp.Next()

    if shells and c_faces > 0:
        valid_solids: List[Any] = []
        solid_faces_total = 0
        for sh_i in shells:
            sf_shell = ShapeFix_Shell(sh_i)
            sf_shell.Perform()
            fixed_shell = sf_shell.Shell()
            if BRepCheck_Analyzer(fixed_shell).IsValid() and BRep_Tool.IsClosed_s(fixed_shell):
                solid_maker = BRepBuilderAPI_MakeSolid(fixed_shell)
                if solid_maker.IsDone():
                    cand_solid = solid_maker.Solid()
                    sf_solid = ShapeFix_Solid(cand_solid)
                    sf_solid.Perform()
                    cand_solid = sf_solid.Solid()
                    if BRepCheck_Analyzer(cand_solid).IsValid():
                        s_faces = 0
                        fe = TopExp_Explorer(cand_solid, TopAbs_FACE)
                        while fe.More():
                            s_faces += 1
                            fe.Next()
                        if s_faces >= 4:
                            valid_solids.append(cand_solid)
                            solid_faces_total += s_faces

        if valid_solids and solid_faces_total >= int(0.95 * c_faces):
            if len(valid_solids) == 1:
                return valid_solids[0], True
            builder = BRep_Builder()
            comp = TopoDS_Compound()
            builder.MakeCompound(comp)
            for vs in valid_solids:
                builder.Add(comp, vs)
            if BRepCheck_Analyzer(comp).IsValid():
                return comp, True

    return cand, False


def _verify_step_roundtrip(step_path: Path, ref_mesh: trimesh.Trimesh) -> Dict[str, Any]:
    """Read back exported STEP via STEPControl_Reader and compute validity, surface breakdown, and surface Chamfer."""
    reader = STEPControl_Reader()
    status = reader.ReadFile(str(step_path))
    if status != 1:
        return {"step_readable": False}

    reader.TransferRoots()
    shape = reader.OneShape()
    is_valid_raw = bool(BRepCheck_Analyzer(shape).IsValid())
    if is_valid_raw:
        is_valid_healed = True
        eval_shape = shape
    else:
        sf = ShapeFix_Shape(shape)
        sf.Perform()
        eval_shape = sf.Shape()
        is_valid_healed = bool(BRepCheck_Analyzer(eval_shape).IsValid())

    surf_counts = {"plane": 0, "cylinder": 0, "cone": 0, "sphere": 0, "revol": 0, "bspline": 0, "other": 0}
    total_faces = 0
    exp = TopExp_Explorer(eval_shape, TopAbs_FACE)
    while exp.More():
        face = TopoDS.Face_s(exp.Current())
        total_faces += 1
        st = BRepAdaptor_Surface(face).GetType()
        if st == GeomAbs_Plane:
            surf_counts["plane"] += 1
        elif st == GeomAbs_Cylinder:
            surf_counts["cylinder"] += 1
        elif st == GeomAbs_Cone:
            surf_counts["cone"] += 1
        elif st == GeomAbs_Sphere:
            surf_counts["sphere"] += 1
        elif st == GeomAbs_SurfaceOfRevolution:
            surf_counts["revol"] += 1
        elif st == GeomAbs_BSplineSurface:
            surf_counts["bspline"] += 1
        else:
            surf_counts["other"] += 1
        exp.Next()

    n_shells = 0
    sh_exp = TopExp_Explorer(eval_shape, TopAbs_SHELL)
    while sh_exp.More():
        n_shells += 1
        sh_exp.Next()

    diag = max(float(np.linalg.norm(ref_mesh.extents)), 1e-6)
    BRepMesh_IncrementalMesh(eval_shape, max(0.08, 0.002 * diag), False, 0.35, True)
    step_verts: List[List[float]] = []
    step_tris: List[List[int]] = []
    v_off = 0
    f_exp = TopExp_Explorer(eval_shape, TopAbs_FACE)
    while f_exp.More():
        face = TopoDS.Face_s(f_exp.Current())
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(face, loc)
        if tri is not None and tri.NbNodes() >= 3 and tri.NbTriangles() >= 1:
            trsf = loc.Transformation()
            for i in range(1, tri.NbNodes() + 1):
                p = tri.Node(i).Transformed(trsf)
                step_verts.append([p.X(), p.Y(), p.Z()])
            for i in range(1, tri.NbTriangles() + 1):
                n1, n2, n3 = tri.Triangle(i).Get()
                step_tris.append([v_off + n1 - 1, v_off + n2 - 1, v_off + n3 - 1])
            v_off += tri.NbNodes()
        f_exp.Next()

    chamfer_mm = 0.0
    p95_mm = 0.0
    if step_tris:
        step_mesh = trimesh.Trimesh(
            vertices=np.asarray(step_verts, dtype=np.float64),
            faces=np.asarray(step_tris, dtype=np.int64),
            process=False,
        )
        step_pts, _ = trimesh.sample.sample_surface(step_mesh, 3000, seed=11)
        ref_pts, _ = trimesh.sample.sample_surface(ref_mesh, 3000, seed=11)
        d1 = bounded_closest_distances(ref_mesh, step_pts, max_exact_faces=35000)
        d2 = bounded_closest_distances(step_mesh, ref_pts, max_exact_faces=35000)
        chamfer_mm = float(0.5 * (np.mean(d1) + np.mean(d2)))
        p95_mm = float(max(np.percentile(d1, 95), np.percentile(d2, 95)))

    return {
        "step_readable": True,
        "step_valid": bool(is_valid_raw or is_valid_healed),
        "step_valid_raw": is_valid_raw,
        "step_valid_healed": is_valid_healed,
        "total_faces": total_faces,
        "shells": n_shells,
        "surface_counts": surf_counts,
        "roundtrip_chamfer_mm": chamfer_mm,
        "roundtrip_p95_mm": p95_mm,
        "file_size_kb": float(step_path.stat().st_size / 1024.0),
    }


def _try_build_surface_of_revolution(
    mesh: trimesh.Trimesh,
    out_step: Path,
    diag: float,
) -> Optional[Dict[str, Any]]:
    """Tier A: Exact Geom_SurfaceOfRevolution closed solid for axisymmetric vessels/products."""
    if len(mesh.faces) < 32:
        return None
    bmin, bmax = mesh.bounds
    h = float(bmax[2] - bmin[2])
    if h < 0.25 * diag:
        return None

    cx = 0.5 * float(bmin[0] + bmax[0])
    cy = 0.5 * float(bmin[1] + bmax[1])
    pts, _ = trimesh.sample.sample_surface(mesh, 24000, seed=5)
    z0, z1 = float(bmin[2]), float(bmax[2])

    n_slices = 56
    z_edges = np.linspace(z0 + 0.008 * h, z1 - 0.008 * h, n_slices + 1)
    zs: List[float] = []
    rs: List[float] = []
    stds: List[float] = []
    spreads: List[float] = []
    weights: List[int] = []

    for k in range(n_slices):
        mask = (pts[:, 2] >= z_edges[k]) & (pts[:, 2] < z_edges[k + 1])
        cnt = int(np.sum(mask))
        if cnt < 20:
            continue
        pk = pts[mask]
        dx = pk[:, 0] - cx
        dy = pk[:, 1] - cy
        r = np.hypot(dx, dy)
        ang = np.sort(np.arctan2(dy, dx))
        gaps = np.diff(np.concatenate([ang, [ang[0] + 2.0 * np.pi]]))
        if float(np.max(gaps)) > np.radians(65.0):
            return None
        zs.append(0.5 * float(z_edges[k] + z_edges[k + 1]))
        rs.append(float(np.median(r)))
        stds.append(float(np.std(r)))
        if cnt >= 30:
            spreads.append(float(np.percentile(r, 98.5) - np.percentile(r, 1.5)))
        weights.append(cnt)

    if len(zs) < int(0.88 * n_slices):
        return None

    std_arr = np.asarray(stds, dtype=np.float64)
    w_arr = np.asarray(weights, dtype=np.float64)
    mean_std = float(np.sum(std_arr * w_arr) / np.maximum(np.sum(w_arr), 1.0))
    p95_std = float(np.percentile(std_arr, 95))
    if mean_std > 0.011 * diag or p95_std > 0.024 * diag:
        return None
    if spreads:
        sp_arr = np.asarray(spreads, dtype=np.float64)
        if float(np.percentile(sp_arr, 90)) > 0.014 * diag or float(np.max(sp_arr)) > 0.022 * diag:
            return None

    # Bottom and top end-cap outer radii
    bot_mask = pts[:, 2] <= z0 + 0.012 * h
    top_mask = pts[:, 2] >= z1 - 0.012 * h
    r_bot = float(np.percentile(np.hypot(pts[bot_mask, 0] - cx, pts[bot_mask, 1] - cy), 85)) if np.any(bot_mask) else rs[0]
    r_top = float(np.percentile(np.hypot(pts[top_mask, 0] - cx, pts[top_mask, 1] - cy), 85)) if np.any(top_mask) else rs[-1]

    r_prof = np.asarray([r_bot] + rs + [r_top], dtype=np.float64)
    z_prof = np.asarray([z0] + zs + [z1], dtype=np.float64)
    if float(np.min(r_prof)) < 0.25:
        return None

    # Gentle 3-tap smoothing on interior profile while keeping top/bottom rim radii exact
    for _ in range(2):
        r_new = r_prof.copy()
        r_new[1:-1] = 0.25 * r_prof[:-2] + 0.50 * r_prof[1:-1] + 0.25 * r_prof[2:]
        r_prof = r_new

    try:
        arr = TColgp_Array1OfPnt(1, len(z_prof))
        for idx, (rk, zk) in enumerate(zip(r_prof, z_prof), 1):
            arr.SetValue(idx, gp_Pnt(float(cx + rk), float(cy), float(zk)))
        crv = GeomAPI_PointsToBSpline(arr, 3, 6, GeomAbs_C2, max(0.08, 0.001 * diag)).Curve()
        p_s = crv.Value(crv.FirstParameter())
        p_e = crv.Value(crv.LastParameter())
        if p_s.X() - cx <= 0.2 or p_e.X() - cx <= 0.2:
            return None

        ax_bot = gp_Pnt(float(cx), float(cy), float(p_s.Z()))
        ax_top = gp_Pnt(float(cx), float(cy), float(p_e.Z()))
        wb = BRepBuilderAPI_MakeWire()
        wb.Add(BRepBuilderAPI_MakeEdge(ax_bot, p_s).Edge())
        wb.Add(BRepBuilderAPI_MakeEdge(crv).Edge())
        wb.Add(BRepBuilderAPI_MakeEdge(p_e, ax_top).Edge())
        wb.Add(BRepBuilderAPI_MakeEdge(ax_top, ax_bot).Edge())
        if not wb.IsDone():
            return None

        fb = BRepBuilderAPI_MakeFace(wb.Wire(), True)
        if not fb.IsDone():
            return None
        ff = ShapeFix_Face(fb.Face())
        ff.Perform()
        prof_face = ff.Face()
        if not BRepCheck_Analyzer(prof_face).IsValid():
            return None

        rev_shape = BRepPrimAPI_MakeRevol(
            prof_face,
            gp_Ax1(gp_Pnt(float(cx), float(cy), float(z0)), gp_Dir(0.0, 0.0, 1.0)),
            2.0 * np.pi,
        ).Shape()
        if not BRepCheck_Analyzer(rev_shape).IsValid():
            return None

        sol_cnt = 0
        es = TopExp_Explorer(rev_shape, TopAbs_SOLID)
        while es.More():
            sol_cnt += 1
            es.Next()

        w = STEPControl_Writer()
        w.Transfer(rev_shape, STEPControl_AsIs)
        ws = w.Write(str(out_step))
        if ws != 1 or not out_step.exists():
            return None
        rt = _verify_step_roundtrip(out_step, mesh)
        if (
            not rt.get("step_valid")
            or float(rt.get("roundtrip_chamfer_mm", 1e9)) > 0.012 * diag
            or float(rt.get("roundtrip_p95_mm", 1e9)) > 0.0055 * diag
        ):
            try:
                out_step.unlink()
            except OSError:
                pass
            return None

        return {
            "write_ok": True,
            "cad_tier": "surface_of_revolution",
            "is_closed_solid": bool(sol_cnt == 1),
            "analytical_patches_built": int(rt.get("total_faces", 3)),
            "analytical_patches_fallback": 0,
            "analytical_area_pct": 100.0,
            "facet_area_pct": 0.0,
            "axisymmetry_rms_mm": mean_std,
            **rt,
        }
    except Exception:
        return None


def _estimate_mesh_genus_and_sharp_ratio(
    mesh: trimesh.Trimesh,
    sharp_deg: float = 32.0,
) -> Tuple[int, float]:
    """Estimate macro topological genus g (filtering sub-mm voxel micro-pinches) and sharp dihedral edge ratio."""
    try:
        wm = mesh
        if len(mesh.faces) > 28000:
            try:
                vs, fs = fast_simplification.simplify(
                    np.asarray(mesh.vertices, dtype=np.float64),
                    np.asarray(mesh.faces, dtype=np.int64),
                    target_count=24000,
                    agg=5,
                )
                if len(fs) >= 24:
                    wm = trimesh.Trimesh(vertices=vs, faces=fs, process=False)
            except Exception:
                wm = mesh
        else:
            wm = mesh.copy()
        wm.merge_vertices()
        sharp_ratio = 0.0
        if len(wm.face_adjacency_angles) > 0:
            sharp_ratio = float(np.mean(wm.face_adjacency_angles > np.radians(sharp_deg)))

        genus = 0
        if len(mesh.faces) >= 12:
            # Evaluate macro genus on a clean 96-grid VTK solid proxy when mesh is dense so sub-mm vent pinches don't inflate genus
            eval_m = wm
            if len(mesh.faces) > 16000 or not wm.is_watertight:
                bmin, bmax = mesh.bounds
                ext = np.maximum(bmax - bmin, 1e-6)
                pitch = float(np.max(ext) / 88.0)
                if pitch > 1e-5:
                    org = np.asarray(bmin, dtype=np.float64) - 2.0 * pitch
                    gmax = np.asarray(bmax, dtype=np.float64) + 2.0 * pitch
                    shp = tuple(int(x) for x in (np.ceil((gmax - org) / pitch).astype(int) + 1))
                    occ = vtk_voxelize_solid(wm, origin=org, spacing=pitch, shape=shp)
                    if np.any(occ):
                        rec_g = vtk_isosurface(occ.astype(np.float32), origin=org, spacing=pitch, level=0.5)
                        if rec_g.is_watertight and len(rec_g.faces) >= 12:
                            eval_m = rec_g
            if eval_m.is_watertight and len(eval_m.faces) > 0:
                parts = [p for p in eval_m.split(only_watertight=False) if len(p.faces) >= 12 and p.is_watertight]
                if not parts:
                    parts = [eval_m]
                total_g = 0
                for p_i in parts:
                    chi_i = int(len(p_i.vertices)) - int(len(p_i.edges_unique)) + int(len(p_i.faces))
                    total_g += max(0, int(round((2 - chi_i) / 2.0)))
                genus = min(total_g, 8)
        return genus, sharp_ratio
    except Exception:
        return 0, 0.0


def _compute_shared_bezier_control_nets(
    verts: np.ndarray,
    normals: np.ndarray,
    quads: np.ndarray,
    sharp_deg: float = 32.0,
) -> Tuple[List[np.ndarray], int]:
    """Compute (4,4,3) bicubic PN-Quad control nets with canonical shared C0 edge points and crease-linear splits."""
    v_arr = np.asarray(verts, dtype=np.float64)
    n_arr = np.asarray(normals, dtype=np.float64)
    n_arr = np.divide(n_arr, np.maximum(np.linalg.norm(n_arr, axis=1, keepdims=True), 1e-12))
    q_arr = np.asarray(quads, dtype=np.int64)

    q_norms = np.zeros((len(q_arr), 3), dtype=np.float64)
    edge_quads: Dict[Tuple[int, int], List[int]] = {}
    for qi, (a, b, c, d) in enumerate(q_arr):
        cr = np.cross(v_arr[c] - v_arr[a], v_arr[d] - v_arr[b])
        clen = float(np.linalg.norm(cr))
        q_norms[qi] = (cr / clen) if clen > 1e-12 else n_arr[a]
        for u_e, v_e in ((a, b), (b, c), (c, d), (d, a)):
            key = (int(min(u_e, v_e)), int(max(u_e, v_e)))
            edge_quads.setdefault(key, []).append(qi)

    cos_crease = float(np.cos(np.radians(sharp_deg)))
    edge_cache: Dict[Tuple[int, int], Tuple[np.ndarray, np.ndarray]] = {}
    crease_edges = 0

    def get_shared_cubic_edge(u_v: int, v_v: int) -> Tuple[np.ndarray, np.ndarray]:
        nonlocal crease_edges
        u_i, v_i = int(u_v), int(v_v)
        lo, hi = (u_i, v_i) if u_i < v_i else (v_i, u_i)
        key = (lo, hi)
        if key not in edge_cache:
            p_lo, p_hi = v_arr[lo], v_arr[hi]
            q_inc = edge_quads.get(key, [])
            is_crease = False
            if len(q_inc) >= 2 and float(np.dot(q_norms[q_inc[0]], q_norms[q_inc[1]])) < cos_crease:
                is_crease = True
            if is_crease:
                d_vec = p_hi - p_lo
                c_lo = p_lo + d_vec / 3.0
                c_hi = p_hi - d_vec / 3.0
                crease_edges += 1
            else:
                d_vec = p_hi - p_lo
                t0 = d_vec - np.dot(d_vec, n_arr[lo]) * n_arr[lo]
                t1 = d_vec - np.dot(d_vec, n_arr[hi]) * n_arr[hi]
                c_lo = p_lo + t0 / 3.0
                c_hi = p_hi - t1 / 3.0
            edge_cache[key] = (c_lo, c_hi)
        c_lo, c_hi = edge_cache[key]
        return (c_lo, c_hi) if u_i == lo else (c_hi, c_lo)

    nets: List[np.ndarray] = []
    for i0, i1, i2, i3 in q_arr:
        p0, p1, p2, p3 = v_arr[i0], v_arr[i1], v_arr[i2], v_arr[i3]
        P = np.zeros((4, 4, 3), dtype=np.float64)
        P[0, 0], P[3, 0], P[3, 3], P[0, 3] = p0, p1, p2, p3
        P[1, 0], P[2, 0] = get_shared_cubic_edge(i0, i1)
        P[3, 1], P[3, 2] = get_shared_cubic_edge(i1, i2)
        P[1, 3], P[2, 3] = get_shared_cubic_edge(i3, i2)
        P[0, 1], P[0, 2] = get_shared_cubic_edge(i0, i3)
        for iu in (1, 2):
            au = iu / 3.0
            for iv in (1, 2):
                av = iv / 3.0
                lu = (1.0 - au) * P[0, iv] + au * P[3, iv]
                lv = (1.0 - av) * P[iu, 0] + av * P[iu, 3]
                bi = (
                    (1.0 - au) * (1.0 - av) * P[0, 0]
                    + au * (1.0 - av) * P[3, 0]
                    + (1.0 - au) * av * P[0, 3]
                    + au * av * P[3, 3]
                )
                P[iu, iv] = lu + lv - bi
        nets.append(P)
    return nets, crease_edges


def _eval_bezier_surf_and_normal(P: np.ndarray, u: float, v: float) -> Tuple[np.ndarray, np.ndarray]:
    """Evaluate position and unit normal on a (4, 4, 3) bicubic Bezier patch at (u, v)."""
    bu = np.array([(1.0 - u) ** 3, 3.0 * u * (1.0 - u) ** 2, 3.0 * (u**2) * (1.0 - u), u**3], dtype=np.float64)
    bv = np.array([(1.0 - v) ** 3, 3.0 * v * (1.0 - v) ** 2, 3.0 * (v**2) * (1.0 - v), v**3], dtype=np.float64)
    dbu = np.array(
        [-3.0 * (1.0 - u) ** 2, 3.0 * (1.0 - u) * (1.0 - 3.0 * u), 3.0 * u * (2.0 - 3.0 * u), 3.0 * u**2],
        dtype=np.float64,
    )
    dbv = np.array(
        [-3.0 * (1.0 - v) ** 2, 3.0 * (1.0 - v) * (1.0 - 3.0 * v), 3.0 * v * (2.0 - 3.0 * v), 3.0 * v**2],
        dtype=np.float64,
    )
    pos = np.einsum("i,j,ijk->k", bu, bv, P)
    du = np.einsum("i,j,ijk->k", dbu, bv, P)
    dv = np.einsum("i,j,ijk->k", bu, dbv, P)
    cr = np.cross(du, dv)
    cr_n = cr / max(float(np.linalg.norm(cr)), 1e-15)
    return pos, cr_n


def _compute_catmull_clark_subd_bezier_nets(
    verts: np.ndarray,
    normals: np.ndarray,
    quads: np.ndarray,
    sharp_deg: float = 32.0,
    fit_iters: int = 4,
) -> Tuple[List[np.ndarray], Dict[str, Any]]:
    """Compute Catmull-Clark limit-fitted (4,4,3) bicubic Bezier nets (G2 regular, G1 star, C0 crease)."""
    v_orig = np.asarray(verts, dtype=np.float64)
    n_arr = np.asarray(normals, dtype=np.float64)
    n_arr = np.divide(n_arr, np.maximum(np.linalg.norm(n_arr, axis=1, keepdims=True), 1e-12))
    q_arr = np.asarray(quads, dtype=np.int64)
    n_v = len(v_orig)
    n_q = len(q_arr)

    q_norms = np.zeros((n_q, 3), dtype=np.float64)
    q_areas = np.zeros(n_q, dtype=np.float64)
    edge_quads: Dict[Tuple[int, int], List[int]] = {}
    v_star: List[List[Tuple[int, int]]] = [[] for _ in range(n_v)]
    edge_lens: List[float] = []

    for qi, (a, b, c, d) in enumerate(q_arr):
        cr = np.cross(v_orig[c] - v_orig[a], v_orig[d] - v_orig[b])
        clen = float(np.linalg.norm(cr))
        q_areas[qi] = 0.5 * clen
        q_norms[qi] = (cr / clen) if clen > 1e-12 else n_arr[a]
        vs = (int(a), int(b), int(c), int(d))
        for ci, vid in enumerate(vs):
            v_star[vid].append((qi, ci))
        for u_e, v_e in ((a, b), (b, c), (c, d), (d, a)):
            lo, hi = (int(u_e), int(v_e)) if u_e < v_e else (int(v_e), int(u_e))
            edge_quads.setdefault((lo, hi), []).append(qi)
            edge_lens.append(float(np.linalg.norm(v_orig[hi] - v_orig[lo])))

    l_bar = float(np.mean(edge_lens)) if edge_lens else 1.0
    cos_crease = float(np.cos(np.radians(sharp_deg)))

    sharp_edges: set = set()
    crease_vert = np.zeros(n_v, dtype=bool)
    for key, q_inc in edge_quads.items():
        is_sh = len(q_inc) != 2 or float(np.dot(q_norms[q_inc[0]], q_norms[q_inc[1]])) < cos_crease
        if is_sh:
            sharp_edges.add(key)
            crease_vert[key[0]] = True
            crease_vert[key[1]] = True

    def _eval_interior_pts(V_cage: np.ndarray) -> np.ndarray:
        I_out = np.zeros((n_q, 4, 3), dtype=np.float64)
        p0 = V_cage[q_arr[:, 0]]
        p1 = V_cage[q_arr[:, 1]]
        p2 = V_cage[q_arr[:, 2]]
        p3 = V_cage[q_arr[:, 3]]
        I_out[:, 0, :] = (4.0 * p0 + 2.0 * p1 + p2 + 2.0 * p3) / 9.0
        I_out[:, 1, :] = (4.0 * p1 + 2.0 * p2 + p3 + 2.0 * p0) / 9.0
        I_out[:, 2, :] = (4.0 * p2 + 2.0 * p3 + p0 + 2.0 * p1) / 9.0
        I_out[:, 3, :] = (4.0 * p3 + 2.0 * p0 + p1 + 2.0 * p2) / 9.0
        return I_out

    # Zero-shrinkage limit-surface quasi-interpolation over smooth cage vertices
    V = v_orig.copy()
    max_step = 0.35 * max(l_bar, 1e-6)
    for _ in range(max(0, int(fit_iters))):
        I_tmp = _eval_interior_pts(V)
        V_next = V.copy()
        for vid in range(n_v):
            if crease_vert[vid] or len(v_star[vid]) < 3:
                continue
            lim_v = np.mean([I_tmp[qi, ci] for qi, ci in v_star[vid]], axis=0)
            cand = V[vid] + 0.92 * (v_orig[vid] - lim_v)
            delta = cand - v_orig[vid]
            dn = float(np.linalg.norm(delta))
            if dn > max_step:
                cand = v_orig[vid] + (max_step / dn) * delta
            V_next[vid] = cand
        V = V_next

    I_pts = _eval_interior_pts(V)

    # Project extraordinary smooth stars (valence != 4) onto common vertex tangent plane for G1 continuity
    extraordinary_count = 0
    max_star_planarity = 0.0
    for vid in range(n_v):
        star = v_star[vid]
        if crease_vert[vid] or len(star) < 3 or len(star) == 4:
            continue
        extraordinary_count += 1
        star_pts = np.asarray([I_pts[qi, ci] for qi, ci in star], dtype=np.float64)
        c0 = np.mean(star_pts, axis=0)
        nv = np.zeros(3, dtype=np.float64)
        for qi, _ in star:
            nv += q_norms[qi] * max(q_areas[qi], 1e-9)
        nlen = float(np.linalg.norm(nv))
        nv = (nv / nlen) if nlen > 1e-12 else n_arr[vid]
        for qi, ci in star:
            d_pt = I_pts[qi, ci] - c0
            proj_h = float(np.dot(d_pt, nv))
            max_star_planarity = max(max_star_planarity, abs(proj_h))
            I_pts[qi, ci] = I_pts[qi, ci] - proj_h * nv

    # Limit corner vertices C[v]
    C = v_orig.copy()
    for vid in range(n_v):
        if (not crease_vert[vid]) and len(v_star[vid]) >= 3:
            C[vid] = np.mean([I_pts[qi, ci] for qi, ci in v_star[vid]], axis=0)

    # Helper: locate corner index (0..3) of vertex vid inside quad qi
    def _corner_of(qi: int, vid: int) -> int:
        row = q_arr[qi]
        for c_i in range(4):
            if int(row[c_i]) == vid:
                return c_i
        return 0

    edge_cache: Dict[Tuple[int, int], Tuple[np.ndarray, np.ndarray]] = {}

    def get_subd_edge(u_v: int, v_v: int) -> Tuple[np.ndarray, np.ndarray]:
        u_i, v_i = int(u_v), int(v_v)
        lo, hi = (u_i, v_i) if u_i < v_i else (v_i, u_i)
        key = (lo, hi)
        if key not in edge_cache:
            q_inc = edge_quads.get(key, [])
            if key in sharp_edges or len(q_inc) != 2:
                d_vec = C[hi] - C[lo]
                c_lo = C[lo] + d_vec / 3.0
                c_hi = C[hi] - d_vec / 3.0
            else:
                qA, qB = q_inc[0], q_inc[1]
                d_vec = C[hi] - C[lo]
                if not crease_vert[lo]:
                    c_lo = 0.5 * (I_pts[qA, _corner_of(qA, lo)] + I_pts[qB, _corner_of(qB, lo)])
                else:
                    t_lo = d_vec - np.dot(d_vec, n_arr[lo]) * n_arr[lo]
                    c_lo = C[lo] + t_lo / 3.0
                if not crease_vert[hi]:
                    c_hi = 0.5 * (I_pts[qA, _corner_of(qA, hi)] + I_pts[qB, _corner_of(qB, hi)])
                else:
                    t_hi = d_vec - np.dot(d_vec, n_arr[hi]) * n_arr[hi]
                    c_hi = C[hi] - t_hi / 3.0
            edge_cache[key] = (c_lo, c_hi)
        c_lo, c_hi = edge_cache[key]
        return (c_lo, c_hi) if u_i == lo else (c_hi, c_lo)

    nets: List[np.ndarray] = []
    regular_quads = 0
    for qi, (i0, i1, i2, i3) in enumerate(q_arr):
        P = np.zeros((4, 4, 3), dtype=np.float64)
        P[0, 0], P[3, 0], P[3, 3], P[0, 3] = C[i0], C[i1], C[i2], C[i3]
        P[1, 0], P[2, 0] = get_subd_edge(i0, i1)
        P[3, 1], P[3, 2] = get_subd_edge(i1, i2)
        P[1, 3], P[2, 3] = get_subd_edge(i3, i2)
        P[0, 1], P[0, 2] = get_subd_edge(i0, i3)

        has_crease = bool(crease_vert[i0] or crease_vert[i1] or crease_vert[i2] or crease_vert[i3])
        if not has_crease:
            P[1, 1] = I_pts[qi, 0]
            P[2, 1] = I_pts[qi, 1]
            P[2, 2] = I_pts[qi, 2]
            P[1, 2] = I_pts[qi, 3]
            if all(len(v_star[int(vx)]) == 4 for vx in (i0, i1, i2, i3)):
                regular_quads += 1
        else:
            for iu in (1, 2):
                au = iu / 3.0
                for iv in (1, 2):
                    av = iv / 3.0
                    lu = (1.0 - au) * P[0, iv] + au * P[3, iv]
                    lv = (1.0 - av) * P[iu, 0] + av * P[iu, 3]
                    bi = (
                        (1.0 - au) * (1.0 - av) * P[0, 0]
                        + au * (1.0 - av) * P[3, 0]
                        + (1.0 - au) * av * P[0, 3]
                        + au * av * P[3, 3]
                    )
                    P[iu, iv] = lu + lv - bi
        nets.append(P)

    audit = audit_bezier_patch_continuity(nets, q_arr, sharp_deg=sharp_deg)
    info = {
        "regular_g2_quads": int(regular_quads),
        "g2_regular_quad_pct": round(100.0 * regular_quads / max(n_q, 1), 2),
        "extraordinary_vertices": int(extraordinary_count),
        "crease_bezier_edges": int(len(sharp_edges)),
        "pre_proj_star_planarity_mm": round(float(max_star_planarity), 5),
        **audit,
    }
    return nets, info


def audit_bezier_patch_continuity(
    nets: List[np.ndarray],
    quads: np.ndarray,
    sharp_deg: float = 32.0,
) -> Dict[str, float]:
    """Measure max C0 seam gap and cross-edge normal jump across non-crease shared Bezier edges."""
    q_arr = np.asarray(quads, dtype=np.int64)
    edge_refs: Dict[Tuple[int, int], List[Tuple[int, Tuple[float, float]]]] = {}
    q_center_norms: List[np.ndarray] = []

    for qi, (i0, i1, i2, i3) in enumerate(q_arr):
        _, nc = _eval_bezier_surf_and_normal(nets[qi], 0.5, 0.5)
        q_center_norms.append(nc)
        # Map each quad edge to its UV midpoint on this Bezier patch
        edge_uvs = (
            ((int(i0), int(i1)), (0.5, 0.0)),
            ((int(i1), int(i2)), (1.0, 0.5)),
            ((int(i2), int(i3)), (0.5, 1.0)),
            ((int(i3), int(i0)), (0.0, 0.5)),
        )
        for (u_e, v_e), uv_mid in edge_uvs:
            key = (u_e, v_e) if u_e < v_e else (v_e, u_e)
            edge_refs.setdefault(key, []).append((qi, uv_mid))

    cos_sharp = float(np.cos(np.radians(sharp_deg)))
    max_gap = 0.0
    ang_jumps: List[float] = []
    for refs in edge_refs.values():
        if len(refs) != 2:
            continue
        (qA, uvA), (qB, uvB) = refs
        posA, nA = _eval_bezier_surf_and_normal(nets[qA], uvA[0], uvA[1])
        posB, nB = _eval_bezier_surf_and_normal(nets[qB], uvB[0], uvB[1])
        max_gap = max(max_gap, float(np.linalg.norm(posA - posB)))
        if float(np.dot(q_center_norms[qA], q_center_norms[qB])) >= cos_sharp:
            dot_n = float(np.clip(abs(np.dot(nA, nB)), 0.0, 1.0))
            ang_jumps.append(float(np.degrees(np.arccos(dot_n))))

    return {
        "max_c0_seam_gap_mm": round(float(max_gap), 6),
        "mean_cross_edge_normal_deg": round(float(np.mean(ang_jumps)) if ang_jumps else 0.0, 4),
        "p95_cross_edge_normal_deg": round(float(np.percentile(ang_jumps, 95)) if ang_jumps else 0.0, 4),
        "smooth_shared_edges_checked": int(len(ang_jumps)),
    }


def _build_single_island_nurbs_shape(
    mesh: trimesh.Trimesh,
    tmp_dir: Path,
    tag: str,
    target_quads: int,
    config: OptimizationConfig,
    mesh_genus: int = 0,
) -> Optional[Tuple[Any, bool, str, Dict[str, Any], Dict[str, Any]]]:
    """Remesh one connected mesh island to quads and build a C0/G2 closed Bezier NURBS shape."""
    _, sharp_ratio = _estimate_mesh_genus_and_sharp_ratio(mesh, sharp_deg=32.0)
    preserve_sharp = bool(sharp_ratio >= 0.045)
    tmp_stl = tmp_dir / f"_tmp_nurbs_{tag}.stl"
    tmp_json = tmp_dir / f"_tmp_nurbs_{tag}.json"
    mesh.export(str(tmp_stl))
    try:
        qmeta = run_blender_quad_remesh_for_nurbs(
            blender_exe=config.blender_exe,
            in_stl_mm=tmp_stl,
            out_json=tmp_json,
            target_quads=int(max(240, target_quads)),
            preserve_sharp=preserve_sharp,
            mesh_genus=int(mesh_genus),
        )
        payload = json.loads(tmp_json.read_text(encoding="utf-8"))
    except Exception:
        return None
    finally:
        for p in (tmp_stl, tmp_json):
            try:
                p.unlink()
            except OSError:
                pass

    verts = np.asarray(payload.get("verts", []), dtype=np.float64)
    normals = np.asarray(payload.get("normals", []), dtype=np.float64)
    quads = np.asarray(payload.get("quads", []), dtype=np.int64)
    if len(verts) < 8 or len(quads) < 24:
        return None

    mode_order = ["g2_subd", "c0_pn"] if getattr(config, "cad_nurbs_continuity", "g2_subd") == "g2_subd" else ["c0_pn"]
    best_open: Optional[Tuple[Any, bool, str, Dict[str, Any], Dict[str, Any]]] = None
    for c_mode in mode_order:
        if c_mode == "g2_subd":
            nets, cont_info = _compute_catmull_clark_subd_bezier_nets(verts, normals, quads, sharp_deg=32.0)
            cont_label = "g2_catmull_clark_subd"
        else:
            nets, ce_cnt = _compute_shared_bezier_control_nets(verts, normals, quads, sharp_deg=32.0)
            cont_info = {
                "crease_bezier_edges": int(ce_cnt),
                **audit_bezier_patch_continuity(nets, quads, sharp_deg=32.0),
            }
            cont_label = "c0_pn_quad"

        bz_faces: List[Any] = []
        for P in nets:
            arr = TColgp_Array2OfPnt(1, 4, 1, 4)
            for iu in range(4):
                for iv in range(4):
                    pt = P[iu, iv]
                    arr.SetValue(iu + 1, iv + 1, gp_Pnt(float(pt[0]), float(pt[1]), float(pt[2])))
            face_ok = False
            try:
                bz = Geom_BezierSurface(arr)
                fb = BRepBuilderAPI_MakeFace(bz, 1e-5)
                if fb.IsDone():
                    bz_faces.append(fb.Face())
                    face_ok = True
            except Exception:
                face_ok = False

            if not face_ok:
                # Degree-1 bilinear 2x2 patch preserves exact C0 quad boundary without dropping holes
                try:
                    arr2 = TColgp_Array2OfPnt(1, 2, 1, 2)
                    arr2.SetValue(1, 1, gp_Pnt(float(P[0, 0, 0]), float(P[0, 0, 1]), float(P[0, 0, 2])))
                    arr2.SetValue(2, 1, gp_Pnt(float(P[3, 0, 0]), float(P[3, 0, 1]), float(P[3, 0, 2])))
                    arr2.SetValue(1, 2, gp_Pnt(float(P[0, 3, 0]), float(P[0, 3, 1]), float(P[0, 3, 2])))
                    arr2.SetValue(2, 2, gp_Pnt(float(P[3, 3, 0]), float(P[3, 3, 1]), float(P[3, 3, 2])))
                    bz2 = Geom_BezierSurface(arr2)
                    fb2 = BRepBuilderAPI_MakeFace(bz2, 1e-5)
                    if fb2.IsDone():
                        bz_faces.append(fb2.Face())
                        face_ok = True
                except Exception:
                    face_ok = False

            if not face_ok:
                # Planar 2-triangle quad cap fallback when an edge collapses at a narrow spout tip
                p00, p10, p11, p01 = P[0, 0], P[3, 0], P[3, 3], P[0, 3]
                for a, b, c in ((p00, p10, p11), (p00, p11, p01)):
                    if np.linalg.norm(np.cross(b - a, c - a)) < 1e-8:
                        continue
                    try:
                        pb = BRepBuilderAPI_MakePolygon()
                        pb.Add(gp_Pnt(float(a[0]), float(a[1]), float(a[2])))
                        pb.Add(gp_Pnt(float(b[0]), float(b[1]), float(b[2])))
                        pb.Add(gp_Pnt(float(c[0]), float(c[1]), float(c[2])))
                        pb.Close()
                        if pb.IsDone():
                            fbt = BRepBuilderAPI_MakeFace(pb.Wire(), True)
                            if fbt.IsDone():
                                bz_faces.append(fbt.Face())
                    except Exception:
                        continue

        if len(bz_faces) < int(0.95 * len(quads)):
            continue

        cand_shape = None
        is_closed = False
        for tol_s in (0.05, 0.16, 0.35):
            sh_try, cl_try = _sew_and_solidify(bz_faces, tol=tol_s, unify=False)
            if sh_try is not None:
                if cand_shape is None or cl_try:
                    cand_shape = sh_try
                if cl_try:
                    is_closed = True
                    break
        if cand_shape is not None:
            if is_closed:
                return cand_shape, True, cont_label, qmeta, cont_info
            if best_open is None:
                best_open = (cand_shape, False, cont_label, qmeta, cont_info)
    return best_open


def _try_build_pn_quad_nurbs_solid(
    mesh: trimesh.Trimesh,
    out_step: Path,
    diag: float,
    config: OptimizationConfig,
) -> Optional[Dict[str, Any]]:
    """Tier C: Watertight G2 Catmull-Clark SubD or PN-Quad bicubic Bezier NURBS closed solid (single or multi-island)."""
    if not (config.cad_use_nurbs and config.use_blender and Path(config.blender_exe).exists()):
        return None

    genus, sharp_ratio = _estimate_mesh_genus_and_sharp_ratio(mesh, sharp_deg=32.0)
    max_q_cap = 5600 if genus >= 4 else 4800
    target_quads = int(
        min(
            max_q_cap,
            max(
                config.cad_nurbs_quads,
                config.cad_nurbs_quads + 450 * genus + int(1800 * min(sharp_ratio, 0.35)),
            ),
        )
    )

    sig_comps: List[trimesh.Trimesh] = []
    try:
        man = to_manifold(mesh)
        if man is not None:
            raw_c = sorted([c for c in man.decompose() if c.volume() > 1e-1], key=lambda c: -c.volume())
            if len(raw_c) >= 2:
                v_cut = max(15.0, 0.015 * float(raw_c[0].volume()))
                kept = [c for c in raw_c if float(c.volume()) >= v_cut]
                if 2 <= len(kept) <= 4:
                    sig_comps = [from_manifold(c) for c in kept]
    except Exception:
        sig_comps = []

    if len(sig_comps) >= 2:
        total_a = max(sum(float(c.area) for c in sig_comps), 1e-6)
        builder = BRep_Builder()
        comp_shape = TopoDS_Compound()
        builder.MakeCompound(comp_shape)
        island_qmetas: List[Dict[str, Any]] = []
        island_conts: List[Dict[str, Any]] = []
        cont_labels: List[str] = []
        all_closed = True
        built_all = True
        for ci, c_mesh in enumerate(sig_comps):
            tq_i = int(max(360, round(target_quads * (float(c_mesh.area) / total_a))))
            g_i, _ = _estimate_mesh_genus_and_sharp_ratio(c_mesh, sharp_deg=32.0)
            sub_res = _build_single_island_nurbs_shape(c_mesh, out_step.parent, f"isl{ci}", tq_i, config, mesh_genus=g_i)
            if sub_res is None:
                built_all = False
                break
            c_sh, c_closed, c_lbl, c_qm, c_ci = sub_res
            builder.Add(comp_shape, c_sh)
            all_closed = all_closed and bool(c_closed)
            cont_labels.append(c_lbl)
            island_qmetas.append(c_qm)
            island_conts.append(c_ci)

        chamfer_lim_mb = (0.022 if genus >= 3 else 0.018) * diag
        if built_all and all_closed and island_qmetas:
            w = STEPControl_Writer()
            w.Transfer(comp_shape, STEPControl_AsIs)
            ws = w.Write(str(out_step))
            if ws == 1 and out_step.exists():
                rt = _verify_step_roundtrip(out_step, mesh)
                if rt.get("step_valid") and float(rt.get("roundtrip_chamfer_mm", 1e9)) <= chamfer_lim_mb:
                    return {
                        "write_ok": True,
                        "cad_tier": "pn_quad_nurbs",
                        "nurbs_continuity": cont_labels[0],
                        "is_closed_solid": True,
                        "analytical_patches_built": 0,
                        "analytical_patches_fallback": 0,
                        "analytical_area_pct": 0.0,
                        "nurbs_quad_area_pct": 100.0,
                        "facet_area_pct": 0.0,
                        "nurbs_quad_stats": {
                            "multi_island_count": len(sig_comps),
                            "mesh_genus": int(genus),
                            "sharp_edge_ratio": round(float(sharp_ratio), 4),
                            "target_quads_requested": int(target_quads),
                            "islands": island_qmetas,
                            "max_c0_seam_gap_mm": max(float(ci.get("max_c0_seam_gap_mm", 0.0)) for ci in island_conts),
                        },
                        **rt,
                    }

    sub_single = _build_single_island_nurbs_shape(mesh, out_step.parent, "main", target_quads, config, mesh_genus=genus)
    if sub_single is None:
        return None
    cand_shape, is_closed, cont_label, qmeta, cont_info = sub_single
    if not is_closed:
        return None
    w = STEPControl_Writer()
    w.Transfer(cand_shape, STEPControl_AsIs)
    ws = w.Write(str(out_step))
    if ws != 1 or not out_step.exists():
        return None

    chamfer_lim = (0.022 if genus >= 3 else 0.015) * diag
    rt = _verify_step_roundtrip(out_step, mesh)
    if not rt.get("step_valid") or float(rt.get("roundtrip_chamfer_mm", 1e9)) > chamfer_lim:
        return None

    return {
        "write_ok": True,
        "cad_tier": "pn_quad_nurbs",
        "nurbs_continuity": cont_label,
        "is_closed_solid": bool(is_closed),
        "analytical_patches_built": 0,
        "analytical_patches_fallback": 0,
        "analytical_area_pct": 0.0,
        "nurbs_quad_area_pct": 100.0,
        "facet_area_pct": 0.0,
        "nurbs_quad_stats": {
            **qmeta,
            "mesh_genus": int(genus),
            "sharp_edge_ratio": round(float(sharp_ratio), 4),
            "target_quads_requested": int(target_quads),
            **cont_info,
        },
        **rt,
    }


def export_hybrid_step(
    mesh: trimesh.Trimesh,
    prim_model: PrimitiveModel,
    out_step: Path,
    config: OptimizationConfig,
) -> Dict[str, Any]:
    """Build 3-Tier OpenCascade B-Rep / NURBS (SoR -> Analytical Hybrid <-> PN-Quad NURBS) and export STEP."""
    out_step.parent.mkdir(parents=True, exist_ok=True)
    verts = np.asarray(mesh.vertices, dtype=np.float64)
    faces = np.asarray(mesh.faces, dtype=np.int64)
    diag = max(float(np.linalg.norm(mesh.extents)), 1e-6)
    total_area = max(float(mesh.area), 1e-9)

    Interface_Static.SetCVal_s("write.step.unit", "MM")

    # Estimate analytical coverage before deciding between Analytical Hybrid (Tier B) and PN-Quad NURBS (Tier C)
    est_analytical_area = sum(
        p.area for p in prim_model.patches.values() if p.ptype in ("plane", "cylinder", "cone", "sphere")
    )
    est_analytical_pct = 100.0 * est_analytical_area / total_area

    # Tier A: Exact Surface of Revolution for axisymmetric vessels/turned products
    if est_analytical_pct < 75.0:
        sor_res = _try_build_surface_of_revolution(mesh, out_step, diag)
        if sor_res is not None:
            return sor_res

    # Tier C: Smooth PN-Quad bicubic NURBS closed solid when freeform dominates (< 55% analytical)
    if est_analytical_pct < 55.0:
        nurbs_res = _try_build_pn_quad_nurbs_solid(mesh, out_step, diag, config)
        if nurbs_res is not None:
            return nurbs_res

    # Tier B: Analytical Plane / Cylinder / Cone / Sphere + unified facets
    genus_b, _ = _estimate_mesh_genus_and_sharp_ratio(mesh, sharp_deg=32.0)
    valid_faces: List[Any] = []
    face_sources: List[Tuple[Any, np.ndarray]] = []
    analytical_area = 0.0
    facet_area = 0.0
    analytical_built = 0
    fallback_patches = 0
    total_facet_budget = min(14000, max(6000, 5000 + 120 * len(prim_model.patches) + 1000 * genus_b))

    for patch in prim_model.patches.values():
        p_pts_idx = np.unique(faces[patch.face_indices].ravel())
        p_cen = np.mean(verts[p_pts_idx], axis=0) if len(p_pts_idx) > 0 else np.zeros(3)
        built: List[Any] = []
        if patch.ptype == "plane":
            pf = _build_plane_face(verts, faces, patch, diag)
            if pf is not None and BRepCheck_Analyzer(pf).IsValid():
                built = [pf]
        elif patch.ptype == "cylinder":
            cfaces = _build_cylinder_faces(verts, faces, patch, diag)
            if cfaces and all(BRepCheck_Analyzer(cf).IsValid() for cf in cfaces):
                built = cfaces
        elif patch.ptype == "cone":
            kfaces = _build_cone_faces(verts, faces, patch, diag)
            if kfaces and all(BRepCheck_Analyzer(kf).IsValid() for kf in kfaces):
                built = kfaces
        elif patch.ptype == "sphere":
            sfaces = _build_sphere_faces(verts, faces, patch, diag)
            if sfaces and all(BRepCheck_Analyzer(sf).IsValid() for sf in sfaces):
                built = sfaces

        if built:
            valid_faces.extend(built)
            for bf in built:
                face_sources.append((bf, p_cen))
            analytical_area += patch.area
            analytical_built += 1
        else:
            if patch.ptype != "freeform":
                fallback_patches += 1
            share = max(120, int(total_facet_budget * (patch.area / total_area)))
            ffaces = _build_facet_faces(verts, faces, patch.face_indices, max_tris=share)
            valid_ffaces = [ff for ff in ffaces if BRepCheck_Analyzer(ff).IsValid()]
            valid_faces.extend(valid_ffaces)
            for ff in valid_ffaces:
                face_sources.append((ff, p_cen))
            facet_area += patch.area

    unify_needed = facet_area > 0.05 * total_area
    tight_tol = float(np.clip(0.0003 * diag, 0.01, 0.05))
    final_shape, is_closed_solid = _sew_and_solidify(valid_faces, tight_tol, unify=False)
    if not is_closed_solid:
        for extra_tol in (
            max(0.14, 0.0012 * diag),
            max(0.35, 0.0028 * diag),
            max(0.75, 0.0050 * diag),
        ):
            cand_s, cand_closed = _sew_and_solidify(valid_faces, float(extra_tol), unify=False)
            if cand_s is not None and (cand_closed or final_shape is None):
                final_shape, is_closed_solid = cand_s, cand_closed
                if is_closed_solid:
                    break
    if final_shape is None:
        final_shape, is_closed_solid = _sew_and_solidify(valid_faces, 0.005, unify=False)
    if not is_closed_solid:
        try:
            wt_sh, wt_cl = _try_build_watertight_analytical_tier_b(mesh, prim_model, diag)
            if wt_cl and wt_sh is not None:
                final_shape, is_closed_solid = wt_sh, True
        except Exception:
            pass
    if is_closed_solid and unify_needed and final_shape is not None and len(valid_faces) <= 2800:
        try:
            up = ShapeUpgrade_UnifySameDomain(final_shape, True, True, False)
            up.Build()
            u_shape = up.Shape()
            if BRepCheck_Analyzer(u_shape).IsValid():
                e_sol_u = TopExp_Explorer(u_shape, TopAbs_SOLID)
                if e_sol_u.More():
                    final_shape = u_shape
        except Exception:
            pass

    used_closed_fb = False
    # If a multi-body assembly didn't close as a single compound, close each disconnected body individually
    # so closed analytical bodies keep CYLINDRICAL_SURFACE / PLANE solids instead of falling back wholesale to facets!
    if (not is_closed_solid) and est_analytical_pct >= 25.0:
        try:
            man_mb = to_manifold(mesh)
            if man_mb is not None:
                raw_mb = sorted([c for c in man_mb.decompose() if c.volume() > 1e-1], key=lambda c: -c.volume())
                if len(raw_mb) >= 2:
                    v_cut_mb = max(15.0, 0.015 * float(raw_mb[0].volume()))
                    kept_mb = [from_manifold(c) for c in raw_mb if float(c.volume()) >= v_cut_mb]
                    if 2 <= len(kept_mb) <= 4:
                        comp_trees = [cKDTree(np.asarray(cm.vertices, dtype=np.float64)) for cm in kept_mb]
                        per_comp_faces: List[List[Any]] = [[] for _ in kept_mb]
                        for bf, fc_pt in face_sources:
                            best_ci = min(range(len(comp_trees)), key=lambda ci: float(comp_trees[ci].query(fc_pt, k=1)[0]))
                            per_comp_faces[best_ci].append(bf)
                        comp_solids: List[Any] = []
                        any_fb = False
                        from .assembly import _mesh_to_ocp_solid

                        for ci, c_faces in enumerate(per_comp_faces):
                            c_sh, c_cl = None, False
                            if c_faces:
                                for tol_c in (tight_tol, max(0.14, 0.0012 * diag), max(0.35, 0.0028 * diag)):
                                    c_sh_try, c_cl_try = _sew_and_solidify(c_faces, float(tol_c), unify=False)
                                    if c_sh_try is not None and c_cl_try:
                                        c_sh, c_cl = c_sh_try, True
                                        break
                            if c_cl and c_sh is not None:
                                comp_solids.append(c_sh)
                            else:
                                any_fb = True
                                c_m = kept_mb[ci]
                                c_sub = None
                                if config.cad_use_nurbs and config.use_blender and Path(config.blender_exe).exists():
                                    g_cm, _ = _estimate_mesh_genus_and_sharp_ratio(c_m, sharp_deg=32.0)
                                    n_res = _build_single_island_nurbs_shape(c_m, out_step.parent, f"tb_{ci}", 640, config, mesh_genus=g_cm)
                                    if n_res is not None and n_res[1]:
                                        c_sub = n_res[0]
                                if c_sub is None:
                                    c_sub = _mesh_to_ocp_solid(c_m, max_tris=2200)
                                if c_sub is not None and BRepCheck_Analyzer(c_sub).IsValid():
                                    comp_solids.append(c_sub)
                        if len(comp_solids) == len(kept_mb):
                            b_mb = BRep_Builder()
                            cmp_mb = TopoDS_Compound()
                            b_mb.MakeCompound(cmp_mb)
                            for cs in comp_solids:
                                b_mb.Add(cmp_mb, cs)
                            if BRepCheck_Analyzer(cmp_mb).IsValid():
                                final_shape = cmp_mb
                                is_closed_solid = True
                                used_closed_fb = any_fb
        except Exception:
            pass

    # If Tier B still left an open shell (at any analytical %), close via Tier C NURBS or manifold B-Rep solid
    if (not is_closed_solid) and est_analytical_pct >= 55.0:
        nurbs_fallback = _try_build_pn_quad_nurbs_solid(mesh, out_step, diag, config)
        if nurbs_fallback is not None and nurbs_fallback.get("is_closed_solid"):
            return nurbs_fallback
    if not is_closed_solid:
        try:
            from .assembly import _mesh_to_ocp_solid

            closed_fb = _mesh_to_ocp_solid(mesh, max_tris=3600)
            if closed_fb is not None and BRepCheck_Analyzer(closed_fb).IsValid():
                sol_cnt_fb = 0
                es_fb = TopExp_Explorer(closed_fb, TopAbs_SOLID)
                while es_fb.More():
                    sol_cnt_fb += 1
                    es_fb.Next()
                if sol_cnt_fb >= 1:
                    final_shape = closed_fb
                    is_closed_solid = True
                    used_closed_fb = True
        except Exception:
            pass

    def write_and_check(shape_obj: Any) -> Tuple[int, Dict[str, Any]]:
        w = STEPControl_Writer()
        w.Transfer(shape_obj, STEPControl_AsIs)
        ws = w.Write(str(out_step))
        if ws == 1 and out_step.exists():
            return ws, _verify_step_roundtrip(out_step, mesh)
        return ws, {"step_readable": False, "step_valid": False}

    write_status = 0
    rt: Dict[str, Any] = {"step_readable": False}
    if final_shape is not None:
        write_status, rt = write_and_check(final_shape)

    if not rt.get("step_valid_raw", False):
        builder = BRep_Builder()
        comp = TopoDS_Compound()
        builder.MakeCompound(comp)
        for fc in valid_faces:
            builder.Add(comp, fc)
        is_closed_solid = False
        used_closed_fb = False
        write_status, rt = write_and_check(comp)

    return {
        "write_ok": bool(write_status == 1),
        "cad_tier": "analytical_hybrid",
        "is_closed_solid": is_closed_solid,
        "closed_solid_fallback": bool(used_closed_fb),
        "analytical_patches_built": analytical_built,
        "analytical_patches_fallback": fallback_patches,
        "analytical_area_pct": float(100.0 * analytical_area / total_area),
        "facet_area_pct": float(100.0 * facet_area / total_area),
        **rt,
    }
