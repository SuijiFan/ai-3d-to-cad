"""Stage 1: Mesh loading, coordinate conversion, UV seam welding, manifold repair, and mm scaling."""

from __future__ import annotations

from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import fast_simplification
import manifold3d as m3d
import numpy as np
import trimesh
import vtk
from vtk.util.numpy_support import numpy_to_vtk, vtk_to_numpy

from .config import OptimizationConfig
from .tripo_v35_adapter import NativeScenePart, TripoSourceInfo, load_tripo_scene


def vtk_isosurface(
    field: np.ndarray,
    origin: np.ndarray,
    spacing: float | Tuple[float, float, float],
    level: float = 0.5,
) -> trimesh.Trimesh:
    """Extract a clean watertight triangle mesh isosurface using VTK vtkFlyingEdges3D."""
    sp = (float(spacing), float(spacing), float(spacing)) if isinstance(spacing, (int, float)) else tuple(float(s) for s in spacing)
    img = vtk.vtkImageData()
    nx, ny, nz = field.shape
    img.SetDimensions(int(nx), int(ny), int(nz))
    img.SetOrigin(float(origin[0]), float(origin[1]), float(origin[2]))
    img.SetSpacing(*sp)
    arr = np.ascontiguousarray(field.transpose(2, 1, 0), dtype=np.float32)
    v_arr = numpy_to_vtk(arr.ravel(), deep=True, array_type=vtk.VTK_FLOAT)
    img.GetPointData().SetScalars(v_arr)

    mc = vtk.vtkFlyingEdges3D()
    mc.SetInputData(img)
    mc.SetValue(0, float(level))
    mc.ComputeNormalsOff()
    mc.Update()

    poly = mc.GetOutput()
    if poly.GetNumberOfPoints() == 0 or poly.GetNumberOfCells() == 0:
        return trimesh.Trimesh()

    pts = np.asarray(vtk_to_numpy(poly.GetPoints().GetData()), dtype=np.float64)
    polys = poly.GetPolys()
    conn = np.asarray(vtk_to_numpy(polys.GetConnectivityArray()), dtype=np.int64)
    faces = conn.reshape(-1, 3)
    mesh = trimesh.Trimesh(vertices=pts, faces=faces, process=False)
    mesh.merge_vertices()
    mesh.remove_unreferenced_vertices()
    mesh.fix_normals()
    return mesh


def to_manifold(mesh: trimesh.Trimesh) -> Optional[m3d.Manifold]:
    """Convert a trimesh to a manifold3d.Manifold if valid, calling merge() if needed."""
    if len(mesh.faces) == 0 or len(mesh.vertices) == 0:
        return None
    m_mesh = m3d.Mesh(
        vert_properties=np.asarray(mesh.vertices, dtype=np.float32),
        tri_verts=np.asarray(mesh.faces, dtype=np.uint32),
    )
    m_mesh.merge()
    try:
        man = m3d.Manifold(m_mesh)
        if man.status() == m3d.Error.NoError and man.num_tri() > 0:
            return man
    except Exception:
        pass
    return None


def from_manifold(man: m3d.Manifold) -> trimesh.Trimesh:
    """Convert a manifold3d.Manifold back to a clean trimesh.Trimesh preserving void windings."""
    out = man.to_mesh()
    verts = np.asarray(out.vert_properties[:, :3], dtype=np.float64)
    faces = np.asarray(out.tri_verts, dtype=np.int64)
    mesh = trimesh.Trimesh(vertices=verts, faces=faces, process=False)
    mesh.remove_unreferenced_vertices()
    return mesh


def _load_single_mesh(path: Path) -> trimesh.Trimesh:
    _, combined, _ = load_tripo_scene(path)
    return combined.copy()


def _prune_small_components(
    mesh: trimesh.Trimesh, min_ratio: float = 0.005, *, preserve_solids: bool = False,
    before_decimation: Optional[trimesh.Trimesh] = None,
) -> Tuple[trimesh.Trimesh, int]:
    """Use physical size for closed solids and the face-count filter for open debris."""
    parts = mesh.split(only_watertight=False)
    if len(parts) <= 1:
        return mesh, 0
    sizes = np.array([len(p.faces) for p in parts], dtype=np.int64)
    max_sz = int(np.max(sizes))
    thresh = max(16, int(max_sz * min_ratio))
    # A 12-triangle chassis can dwarf a tessellated speck. Compare spans in
    # input units, before scale calibration, and retain inward cavity shells.
    spans = [float(max(p.extents)) for p in parts]
    dust_span = 0.025 * max(spans)
    bodies = np.array([p.bounds for p, span in zip(parts, spans) if span >= dust_span])
    kept = []
    for p, s, span in zip(parts, sizes, spans):
        if p.is_watertight and p.is_winding_consistent:
            if span < dust_span and p.volume > 0:
                # Small fittings within their own span of a body are not dust.
                gap = np.maximum(bodies[:, 0] - p.bounds[1], p.bounds[0] - bodies[:, 1])
                if not np.any(np.all(gap <= span, axis=1)):
                    continue
            kept.append(p)
        elif s >= thresh:
            kept.append(p)
    if not kept:
        kept = [parts[int(np.argmax(sizes))]]
    # Simplification can pinch off tiny tetrahedra of either winding. Only
    # discard them when the welded source had a single connected surface.
    if before_decimation is not None and len(kept) > 1:
        survivors = [p for p in kept if len(p.faces) != 4 or max(p.extents) >= .002 * max(spans)]
        if survivors and len(survivors) < len(kept) and before_decimation.body_count == 1:
            kept = survivors
    removed = len(parts) - len(kept)
    out = kept[0] if len(kept) == 1 else trimesh.util.concatenate(kept)
    # A single STL can encode intersecting shells. Adopt their union only
    # for positive overlap, never for adjacent solids or inward void shells.
    if not preserve_solids and len(kept) > 1 and all(p.is_volume for p in kept):
        man = to_manifold(out)
        if man is not None:
            solids = sorted(man.decompose(), key=lambda s: -s.volume())
            union = solids[0]
            retained = [union]
            for solid in solids[1:]:
                # An embedded sliver can be far below the overall relative
                # volume tolerance. Require an empty solid difference, since
                # a bounding box alone cannot distinguish a recessed fitting.
                if solid.volume() < man.volume() * 1e-7:
                    excess = solid - union
                    if excess.status() == m3d.Error.NoError and excess.is_empty():
                        removed += 1
                        continue
                retained.append(solid)
                union = union + solid
            if union.status() == m3d.Error.NoError and 0 < union.volume() < man.volume() * (1 - 1e-7):
                out = from_manifold(union)
            elif len(retained) < len(solids):
                out = from_manifold(m3d.Manifold.compose(retained))
    return out, removed


def vtk_voxelize_solid(
    mesh: trimesh.Trimesh,
    origin: np.ndarray,
    spacing: float | Tuple[float, float, float],
    shape: Tuple[int, int, int],
) -> np.ndarray:
    """Fast C++ VTK scanline solid voxelization (vtkPolyDataToImageStencil), ~1000x faster than Python ray-voxelization."""
    nx, ny, nz = int(shape[0]), int(shape[1]), int(shape[2])
    if nx <= 0 or ny <= 0 or nz <= 0 or len(mesh.vertices) == 0 or len(mesh.faces) == 0:
        return np.zeros((max(nx, 0), max(ny, 0), max(nz, 0)), dtype=bool)

    sp = (
        (float(spacing), float(spacing), float(spacing))
        if isinstance(spacing, (int, float, np.floating))
        else tuple(float(s) for s in spacing)
    )
    org = (float(origin[0]), float(origin[1]), float(origin[2]))

    try:
        verts = np.ascontiguousarray(mesh.vertices, dtype=np.float64)
        faces = np.ascontiguousarray(mesh.faces, dtype=np.int64)
        n_faces = len(faces)

        poly = vtk.vtkPolyData()
        v_pts = vtk.vtkPoints()
        v_pts.SetData(numpy_to_vtk(verts, deep=True, array_type=vtk.VTK_DOUBLE))
        poly.SetPoints(v_pts)

        offsets = np.arange(0, 3 * n_faces + 1, 3, dtype=np.int64)
        conn = np.ascontiguousarray(faces.ravel(), dtype=np.int64)
        cells = vtk.vtkCellArray()
        cells.SetData(
            numpy_to_vtk(offsets, deep=True, array_type=vtk.VTK_ID_TYPE),
            numpy_to_vtk(conn, deep=True, array_type=vtk.VTK_ID_TYPE),
        )
        poly.SetPolys(cells)

        white = vtk.vtkImageData()
        white.SetSpacing(*sp)
        white.SetDimensions(nx, ny, nz)
        white.SetExtent(0, nx - 1, 0, ny - 1, 0, nz - 1)
        white.SetOrigin(*org)
        white.AllocateScalars(vtk.VTK_UNSIGNED_CHAR, 1)
        vtk_to_numpy(white.GetPointData().GetScalars()).fill(1)

        pol2stenc = vtk.vtkPolyDataToImageStencil()
        pol2stenc.SetInputData(poly)
        pol2stenc.SetOutputOrigin(*org)
        pol2stenc.SetOutputSpacing(*sp)
        pol2stenc.SetOutputWholeExtent(white.GetExtent())
        pol2stenc.SetTolerance(0.0)
        pol2stenc.Update()

        imgstenc = vtk.vtkImageStencil()
        imgstenc.SetInputData(white)
        imgstenc.SetStencilConnection(pol2stenc.GetOutputPort())
        imgstenc.ReverseStencilOff()
        imgstenc.SetBackgroundValue(0)
        imgstenc.Update()

        scal = imgstenc.GetOutput().GetPointData().GetScalars()
        if scal is not None:
            raw = np.asarray(vtk_to_numpy(scal), dtype=np.uint8)
            if raw.size == nx * ny * nz:
                occ = (raw.reshape((nz, ny, nx)).transpose(2, 1, 0) > 0).copy()
                if np.any(occ):
                    return occ
    except Exception:
        pass

    # Safe decimated fallback if open/degenerate sheet yielded empty VTK stencil
    proxy = mesh
    if len(mesh.faces) > 8000:
        try:
            vs, fs = fast_simplification.simplify(
                np.asarray(mesh.vertices, dtype=np.float64),
                np.asarray(mesh.faces, dtype=np.int64),
                target_count=8000,
                agg=7,
            )
            if len(fs) >= 12:
                proxy = trimesh.Trimesh(vertices=vs, faces=fs, process=False)
        except Exception:
            proxy = mesh
    vox = proxy.voxelized(pitch=sp[0]).fill()
    occ = np.zeros((nx, ny, nz), dtype=bool)
    origin_idx = np.round((vox.translation - np.asarray(org, dtype=np.float64)) / sp[0]).astype(int)
    vx = vox.matrix
    x0, y0, z0 = int(origin_idx[0]), int(origin_idx[1]), int(origin_idx[2])
    x1, y1, z1 = min(nx, x0 + vx.shape[0]), min(ny, y0 + vx.shape[1]), min(nz, z0 + vx.shape[2])
    if x1 > max(0, x0) and y1 > max(0, y0) and z1 > max(0, z0):
        occ[max(0, x0) : x1, max(0, y0) : y1, max(0, z0) : z1] = vx[
            max(0, -x0) : (x1 - x0), max(0, -y0) : (y1 - y0), max(0, -z0) : (z1 - z0)
        ]
    return occ


def _voxel_manifold_fallback(mesh: trimesh.Trimesh, resolution: int = 160) -> trimesh.Trimesh:
    """Convert severely non-manifold geometry into a clean watertight solid via VTK stencil + FlyingEdges3D."""
    bmin, bmax = mesh.bounds
    extents = np.maximum(bmax - bmin, 1e-6)
    pitch = float(np.max(extents) / resolution)
    origin = np.asarray(bmin, dtype=np.float64) - 2.0 * pitch
    grid_max = np.asarray(bmax, dtype=np.float64) + 2.0 * pitch
    shape = tuple(int(x) for x in (np.ceil((grid_max - origin) / pitch).astype(int) + 1))
    occ = vtk_voxelize_solid(mesh, origin=origin, spacing=pitch, shape=shape)
    rec = vtk_isosurface(occ.astype(np.float32), origin=origin, spacing=pitch, level=0.5)
    return rec


def _compute_scale_factor(
    mesh: trimesh.Trimesh,
    config: OptimizationConfig,
    source_info: Optional[TripoSourceInfo] = None,
) -> Tuple[float, str]:
    ext = np.asarray(mesh.extents, dtype=float)
    sx, sy, sz = float(ext[0]), float(ext[1]), float(ext[2])
    if config.target_height_mm is not None and sz > 1e-9:
        return float(config.target_height_mm / sz), "target_height_mm"
    if config.target_length_mm is not None and max(sx, sy) > 1e-9:
        return float(config.target_length_mm / max(sx, sy)), "target_length_mm"
    if config.target_width_mm is not None and min(sx, sy) > 1e-9:
        return float(config.target_width_mm / min(sx, sy)), "target_width_mm"
    if config.target_max_dim_mm is not None and np.max(ext) > 1e-9:
        return float(config.target_max_dim_mm / float(np.max(ext))), "target_max_dim_mm"
    max_e = float(np.max(ext))
    if config.input_units == "meters" and max_e > 1e-9:
        return 1000.0, "explicit_meters_to_mm"
    if (
        config.input_units == "auto"
        and source_info is not None
        and source_info.auto_size_param
        and 1e-9 < max_e <= 10.0
    ):
        return 1000.0, "tripo_auto_size_m_to_mm"
    if config.input_units == "mm":
        return 1.0, "explicit_mm"
    if max_e <= 2.5 and max_e > 1e-9:
        return float(config.default_normalized_max_mm / max_e), "auto_normalized_200mm"
    return 1.0, "preserve_input_units"


def _manifold_simplify_to_budget(man_cur: m3d.Manifold, diag_len: float, target_faces: int) -> Optional[m3d.Manifold]:
    """Run bracketed manifold3d.simplify tolerance search to hit target_faces cleanly."""
    if man_cur is None or target_faces <= 0:
        return None
    lo_f = int(target_faces * 0.65)
    hi_f = int(target_faces * 1.45)
    tol = 0.00018 * max(diag_len, 1e-6)
    best_man: Optional[m3d.Manifold] = None
    best_diff = 1e12
    for _ in range(5):
        try:
            cand_m = man_cur.simplify(tol)
            nt = int(cand_m.num_tri())
            if cand_m.status() == m3d.Error.NoError and nt >= min(1000, max(100, target_faces // 4)):
                diff = abs(nt - target_faces)
                if diff < best_diff:
                    best_diff = diff
                    best_man = cand_m
                if lo_f <= nt <= hi_f:
                    return cand_m
                if nt < lo_f:
                    tol *= 0.45
                else:
                    tol *= 2.1
            else:
                tol *= 0.5
        except Exception:
            break
    return best_man


def _clean_single_part_manifold(
    mesh: trimesh.Trimesh,
    target_faces: int = 0,
    voxel_res: int = 128,
    *,
    preserve_solids: bool = False,
) -> Tuple[trimesh.Trimesh, int, bool]:
    """Weld, prune debris, and repair a mesh into a positive-volume watertight manifold."""
    mesh.merge_vertices(merge_tex=True, merge_norm=True)
    mesh.update_faces(mesh.nondegenerate_faces())
    mesh.update_faces(mesh.unique_faces())
    mesh.remove_unreferenced_vertices()

    early_decimated = False
    before_decimation = mesh
    if target_faces > 0 and len(mesh.faces) > max(int(target_faces * 1.4), 700_000):
        man_early = to_manifold(mesh)
        if man_early is not None:
            # Simplify the signed mesh intact. Unioning decomposed shells
            # here would fill cavities before the shared cleanup below.
            if man_early.volume() < 0:
                mesh.invert()
                man_early = to_manifold(mesh) or man_early
            diag_raw = max(float(np.linalg.norm(mesh.extents)), 1e-6)
            simp = _manifold_simplify_to_budget(man_early, diag_raw, target_faces)
            if simp is not None and int(simp.num_tri()) < len(mesh.faces):
                mesh = from_manifold(simp)
                early_decimated = True
        if not early_decimated:
            vs, fs = fast_simplification.simplify(
                np.asarray(mesh.vertices, dtype=np.float64),
                np.asarray(mesh.faces, dtype=np.int64),
                target_count=target_faces,
                agg=6,
            )
            mesh = trimesh.Trimesh(vertices=vs, faces=fs, process=False)
            mesh.merge_vertices()
            mesh.update_faces(mesh.nondegenerate_faces())
            mesh.update_faces(mesh.unique_faces())
            mesh.remove_unreferenced_vertices()
            early_decimated = True

    mesh, debris_removed = _prune_small_components(
        mesh, preserve_solids=preserve_solids, before_decimation=before_decimation if early_decimated else None)
    mesh.remove_unreferenced_vertices()

    if not (mesh.is_watertight and mesh.is_winding_consistent):
        trimesh.repair.fix_winding(mesh)
        trimesh.repair.fix_inversion(mesh)
        if not mesh.is_watertight:
            trimesh.repair.fill_holes(mesh)
            trimesh.repair.fix_normals(mesh)

    man = to_manifold(mesh)
    if man is None:
        trimesh.repair.fix_winding(mesh)
        trimesh.repair.fix_inversion(mesh)
        trimesh.repair.fill_holes(mesh)
        trimesh.repair.fix_normals(mesh)
        man = to_manifold(mesh)

    used_voxel_fallback = False
    if man is None:
        mesh = _voxel_manifold_fallback(mesh, resolution=voxel_res)
        man = to_manifold(mesh)
        used_voxel_fallback = True
    else:
        if man.volume() < 0:
            mesh.invert()
            man = to_manifold(mesh)
        if man is not None:
            mesh = from_manifold(man)

    return mesh, debris_removed, used_voxel_fallback


def _resolve_working_face_budget(config: OptimizationConfig, pre_faces: int) -> Tuple[int, bool]:
    effective = int(config.working_faces)
    auto_capped = False
    if effective == 0 and config.auto_max_working_faces > 0 and pre_faces > config.auto_max_working_faces:
        effective = 600000 if config.auto_max_working_faces >= 650000 else int(config.auto_max_working_faces)
        auto_capped = True
    return effective, auto_capped


def load_and_preprocess(
    input_path: str | Path,
    config: OptimizationConfig,
    preloaded_scene: Optional[Tuple[List[NativeScenePart], trimesh.Trimesh, TripoSourceInfo]] = None,
    *,
    preserve_solids: bool = False,
) -> Tuple[trimesh.Trimesh, Dict[str, Any]]:
    """Load, orient Z-up, weld UV seams, clean debris, ensure manifold, scale to mm, and decimate."""
    path = Path(input_path)
    if preloaded_scene is not None:
        sig_parts, mesh, source_info = preloaded_scene
        mesh = mesh.copy()
    else:
        sig_parts, mesh, source_info = load_tripo_scene(path, task_json=config.tripo_task_json)

    raw_verts = int(len(mesh.vertices))
    raw_faces = int(len(mesh.faces))
    T_raw_to_work = np.eye(4, dtype=np.float64)

    # 1. Up-axis conversion (glTF/GLB convention is Y-up -> rotate +90 deg around X to Z-up)
    suffix = path.suffix.lower()
    rotated_y_to_z = False
    rot = np.eye(4, dtype=np.float64)
    if config.up_axis == "y" or (config.up_axis == "auto" and suffix in {".glb", ".gltf"}):
        rot = trimesh.transformations.rotation_matrix(np.pi / 2.0, [1.0, 0.0, 0.0])
        mesh.apply_transform(rot)
        T_raw_to_work = rot @ T_raw_to_work
        rotated_y_to_z = True

    used_voxel_fallback = False
    debris_removed = 0
    verts_after_weld = int(len(mesh.vertices))
    union_done = False

    # 2-5A. Multi-part C++ boolean union path (prevents self-intersecting parts from triggering blurry voxel fallback)
    if not preserve_solids and source_info.is_native_multipart and len(sig_parts) >= 2:
        total_mp_faces = max(sum(int(len(sp.mesh.faces)) for sp in sig_parts), 1)
        eff_mp, _ = _resolve_working_face_budget(config, total_mp_faces)
        early_mp = (
            eff_mp
            if (eff_mp > 0 and total_mp_faces > max(int(eff_mp * 1.4), 700_000))
            else 0
        )
        man_u: Optional[m3d.Manifold] = None
        mp_debris = 0
        all_ok = True
        for sp in sig_parts:
            pm = sp.mesh.copy()
            if rotated_y_to_z:
                pm.apply_transform(rot)
            part_early = max(400, int(round(early_mp * len(pm.faces) / total_mp_faces))) if early_mp > 0 else 0
            pm_clean, d_rem, _ = _clean_single_part_manifold(pm, target_faces=part_early, voxel_res=128)
            mp_debris += d_rem
            m_p = to_manifold(pm_clean)
            if m_p is None:
                all_ok = False
                break
            man_u = m_p if man_u is None else (man_u + m_p)
        if all_ok and man_u is not None and man_u.status() == m3d.Error.NoError and man_u.num_tri() > 0:
            mesh = from_manifold(man_u)
            verts_after_weld = int(len(mesh.vertices))
            debris_removed = mp_debris
            used_voxel_fallback = False
            union_done = True
            pre_budget_faces = total_mp_faces
            early_target = early_mp
            effective_working_faces = eff_mp
            auto_capped_h35_faces = bool(early_mp > 0)

    if not union_done:
        # 2. Weld UV seams / split normals and clean faces
        mesh.merge_vertices(merge_tex=True, merge_norm=True)
        verts_after_weld = int(len(mesh.vertices))
        mesh.update_faces(mesh.nondegenerate_faces())
        mesh.update_faces(mesh.unique_faces())
        mesh.remove_unreferenced_vertices()

        # Check if H3.5 ultra-dense budget applies BEFORE slow pure-Python split/repair on 1M-5M faces
        pre_budget_faces = int(len(mesh.faces))
        effective_working_faces, auto_capped_h35_faces = _resolve_working_face_budget(config, pre_budget_faces)
        early_target = (
            effective_working_faces
            if (effective_working_faces > 0 and pre_budget_faces > max(int(effective_working_faces * 1.4), 700_000))
            else 0
        )

        # 3-5. Clean debris, hole-fill, and enforce positive-volume manifold
        mesh, debris_removed, used_voxel_fallback = _clean_single_part_manifold(
            mesh, target_faces=early_target, voxel_res=160, preserve_solids=preserve_solids
        )

    # 6. Physical scaling to millimeters
    scale_factor, scale_reason = _compute_scale_factor(mesh, config, source_info=source_info)
    if abs(scale_factor - 1.0) > 1e-7:
        mesh.apply_scale(scale_factor)
        S = np.diag([scale_factor, scale_factor, scale_factor, 1.0])
        T_raw_to_work = S @ T_raw_to_work

    # 7. Working face budget via manifold3d.simplify (100% manifold-guaranteed) with bracketed tolerance search
    decimated = early_target > 0 and int(len(mesh.faces)) < pre_budget_faces
    pre_decimate_faces = int(len(mesh.faces))
    if not decimated:
        effective_working_faces, auto_capped_h35_faces = _resolve_working_face_budget(config, pre_decimate_faces)

    if (
        not decimated
        and effective_working_faces > 0
        and (auto_capped_h35_faces or pre_decimate_faces > int(effective_working_faces * 1.15))
    ):
        man_cur = to_manifold(mesh)
        diag_mm = max(float(np.linalg.norm(mesh.extents)), 1e-6)
        best_man = _manifold_simplify_to_budget(man_cur, diag_mm, effective_working_faces) if man_cur is not None else None
        if best_man is not None and int(best_man.num_tri()) < pre_decimate_faces:
            mesh = from_manifold(best_man)
            decimated = True

        if not decimated:
            # Fallback to fast_simplification if manifold.simplify did not engage
            v_s, f_s = fast_simplification.simplify(
                np.asarray(mesh.vertices, dtype=np.float64),
                np.asarray(mesh.faces, dtype=np.int64),
                target_count=effective_working_faces,
            )
            cand = trimesh.Trimesh(vertices=v_s, faces=f_s, process=False)
            cand.merge_vertices()
            cand.update_faces(cand.nondegenerate_faces())
            cand.update_faces(cand.unique_faces())
            cand.remove_unreferenced_vertices()
            trimesh.repair.fix_winding(cand)
            trimesh.repair.fill_holes(cand)
            trimesh.repair.fix_normals(cand)
            cand_man = to_manifold(cand)
            if cand_man is not None and cand_man.volume() > 0:
                mesh = from_manifold(cand_man)
                decimated = True

    meta = {
        "input_path": str(path),
        "raw_verts": raw_verts,
        "raw_faces": raw_faces,
        "verts_after_weld": verts_after_weld,
        "rotated_y_to_z": rotated_y_to_z,
        "debris_components_removed": debris_removed,
        "used_voxel_fallback": used_voxel_fallback,
        "scale_factor": float(scale_factor),
        "scale_reason": scale_reason,
        "decimated": decimated,
        "auto_capped_h35_faces": auto_capped_h35_faces,
        "effective_working_faces": effective_working_faces,
        "working_verts": int(len(mesh.vertices)),
        "working_faces": int(len(mesh.faces)),
        "watertight": bool(mesh.is_watertight),
        "extents_mm": [float(x) for x in mesh.extents],
        "raw_to_work_matrix": T_raw_to_work.tolist(),
        "tripo_source": source_info.to_dict(),
    }
    return mesh, meta


def load_and_preprocess_parts(
    input_path: str | Path,
    config: OptimizationConfig,
    preloaded_scene: Optional[Tuple[List[NativeScenePart], trimesh.Trimesh, TripoSourceInfo]] = None,
    *,
    preserve_solids: bool = False,
) -> Tuple[List[Tuple[str, trimesh.Trimesh]], trimesh.Trimesh, Dict[str, Any]]:
    """Preprocess each significant native scene part in lockstep coordinates and return parts + union."""
    path = Path(input_path)
    if preloaded_scene is not None:
        sig_parts, _, source_info = preloaded_scene
    else:
        sig_parts, _, source_info = load_tripo_scene(path, task_json=config.tripo_task_json)

    suffix = path.suffix.lower()
    rotated_y_to_z = bool(config.up_axis == "y" or (config.up_axis == "auto" and suffix in {".glb", ".gltf"}))
    rot = trimesh.transformations.rotation_matrix(np.pi / 2.0, [1.0, 0.0, 0.0]) if rotated_y_to_z else np.eye(4)

    rot_parts: List[Tuple[str, trimesh.Trimesh]] = []
    for sp in sig_parts:
        pm = sp.mesh.copy()
        if rotated_y_to_z:
            pm.apply_transform(rot)
        rot_parts.append((sp.name, pm))

    union_rot = trimesh.util.concatenate([
        trimesh.Trimesh(vertices=m.vertices, faces=m.faces, process=False) for _, m in rot_parts
    ])
    scale_factor, scale_reason = _compute_scale_factor(union_rot, config, source_info=source_info)
    S = np.diag([scale_factor, scale_factor, scale_factor, 1.0])
    T_raw_to_work = S @ rot

    total_raw_faces = max(sum(int(len(m.faces)) for _, m in rot_parts), 1)
    effective_total, auto_capped = _resolve_working_face_budget(config, total_raw_faces)

    cleaned_parts: List[Tuple[str, trimesh.Trimesh]] = []
    debris_removed = 0
    used_voxel_fallback = False
    for name, pm in rot_parts:
        if abs(scale_factor - 1.0) > 1e-7:
            pm.apply_scale(scale_factor)
        part_budget = 0
        if effective_total > 0 and total_raw_faces > int(effective_total * 1.15):
            part_budget = max(400, int(round(effective_total * len(pm.faces) / total_raw_faces)))
        pm_clean, removed, voxel = _clean_single_part_manifold(
            pm, target_faces=part_budget, voxel_res=96, preserve_solids=preserve_solids
        )
        debris_removed += removed
        used_voxel_fallback |= voxel
        if part_budget > 0 and len(pm_clean.faces) > int(part_budget * 1.25):
            man_p = to_manifold(pm_clean)
            if man_p is not None:
                simp_p = _manifold_simplify_to_budget(man_p, max(float(np.linalg.norm(pm_clean.extents)), 1e-6), part_budget)
                if simp_p is not None and int(simp_p.num_tri()) < len(pm_clean.faces):
                    pm_clean = from_manifold(simp_p)
        cleaned_parts.append((name, pm_clean))

    # Build combined union mesh from cleaned parts (manifold union first so Stage 2-4 operate on unified volume)
    man_union: Optional[m3d.Manifold] = None
    for _, pm in cleaned_parts:
        m_p = to_manifold(pm)
        if m_p is None:
            continue
        man_union = m_p if man_union is None else (man_union + m_p)
    if man_union is not None and man_union.status() == m3d.Error.NoError and man_union.num_tri() > 0:
        union_mesh = from_manifold(man_union)
    else:
        union_mesh = trimesh.util.concatenate([pm for _, pm in cleaned_parts])

    meta = {
        "input_path": str(path),
        "rotated_y_to_z": rotated_y_to_z,
        "scale_factor": float(scale_factor),
        "scale_reason": scale_reason,
        "auto_capped_h35_faces": auto_capped,
        "raw_faces": total_raw_faces,
        "working_faces": int(len(union_mesh.faces)),
        "debris_components_removed": debris_removed,
        "used_voxel_fallback": used_voxel_fallback,
        "native_part_names": [n for n, _ in cleaned_parts],
        "raw_to_work_matrix": T_raw_to_work.tolist(),
        "tripo_source": source_info.to_dict(),
    }
    return cleaned_parts, union_mesh, meta
