"""Stage 0: Mesh topology, normal noise (NNI), crease, planarity, and symmetry diagnostics."""

from __future__ import annotations

from typing import Any, Dict, Tuple

import fast_simplification
import numpy as np
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree
import trimesh


def compute_normal_noise_index(
    mesh: trimesh.Trimesh,
    crease_angle_deg: float = 28.0,
) -> Dict[str, Any]:
    """Measure surface ripple/orange-peel roughness without penalizing sharp edges.

    For each adjacent face pair whose dihedral angle is below ``crease_angle_deg``,
    measures the angular difference (degrees) and ``1 - dot(n_i, n_j)``. Also
    computes deviation of each smooth face normal from its local 1-ring smooth
    average normal.
    """
    n_faces = len(mesh.faces)
    if n_faces == 0 or len(mesh.face_adjacency) == 0:
        return {
            "nni_deg_rms": 0.0,
            "nni_deg_p90": 0.0,
            "nni_dot_rms": 0.0,
            "crease_edge_ratio": 0.0,
            "n_crease_edges": 0,
            "n_smooth_adj": 0,
        }

    adj = mesh.face_adjacency  # (E, 2)
    face_normals = mesh.face_normals
    dots = np.einsum("ij,ij->i", face_normals[adj[:, 0]], face_normals[adj[:, 1]])
    dots = np.clip(dots, -1.0, 1.0)
    angles_deg = np.degrees(np.arccos(dots))

    smooth_mask = angles_deg < crease_angle_deg
    crease_mask = ~smooth_mask
    n_crease = int(np.sum(crease_mask))
    crease_ratio = float(n_crease / len(angles_deg))

    if not np.any(smooth_mask):
        return {
            "nni_deg_rms": 0.0,
            "nni_deg_p90": 0.0,
            "nni_dot_rms": 0.0,
            "crease_edge_ratio": crease_ratio,
            "n_crease_edges": n_crease,
            "n_smooth_adj": 0,
        }

    smooth_angles = angles_deg[smooth_mask]
    smooth_dots = dots[smooth_mask]

    # Local 1-ring average normal on smooth dual edges
    smooth_adj = adj[smooth_mask]
    areas = mesh.area_faces
    avg_normals = face_normals.copy() * areas[:, None]
    np.add.at(avg_normals, smooth_adj[:, 0], face_normals[smooth_adj[:, 1]] * areas[smooth_adj[:, 1], None])
    np.add.at(avg_normals, smooth_adj[:, 1], face_normals[smooth_adj[:, 0]] * areas[smooth_adj[:, 0], None])
    norms = np.linalg.norm(avg_normals, axis=1, keepdims=True)
    avg_normals = np.divide(avg_normals, np.maximum(norms, 1e-12))

    local_dots = np.clip(np.einsum("ij,ij->i", face_normals, avg_normals), -1.0, 1.0)
    local_deg = np.degrees(np.arccos(local_dots))

    return {
        "nni_deg_rms": float(np.sqrt(np.mean(smooth_angles**2))),
        "nni_deg_p90": float(np.percentile(smooth_angles, 90)),
        "nni_local_deg_rms": float(np.sqrt(np.mean(local_deg**2))),
        "nni_dot_rms": float(np.sqrt(np.mean((1.0 - smooth_dots) ** 2))),
        "crease_edge_ratio": crease_ratio,
        "n_crease_edges": n_crease,
        "n_smooth_adj": int(np.sum(smooth_mask)),
    }


def _edge_topology_counts(mesh: trimesh.Trimesh) -> Tuple[int, int]:
    """Count boundary edges (count==1) and non-manifold edges (count>2)."""
    if len(mesh.faces) == 0:
        return 0, 0
    edges = mesh.edges_sorted
    if len(edges) == 0:
        return 0, 0
    # Encode sorted vertex pairs as int64 keys for fast exact counting
    max_v = int(len(mesh.vertices)) + 1
    keys = edges[:, 0].astype(np.int64) * max_v + edges[:, 1].astype(np.int64)
    _, counts = np.unique(keys, return_counts=True)
    boundary = int(np.sum(counts == 1))
    non_manifold = int(np.sum(counts > 2))
    return boundary, non_manifold


def _quick_planarity_estimate(
    mesh: trimesh.Trimesh,
    angle_tol_deg: float = 7.5,
    n_samples: int = 24,
) -> float:
    """Fast area-weighted estimate of planar coverage using dominant face normals."""
    if len(mesh.faces) == 0:
        return 0.0
    total_area = float(np.sum(mesh.area_faces))
    if total_area <= 1e-12:
        return 0.0

    # Quantize face normals onto coarse direction bins and pick top candidates
    n = mesh.face_normals
    a = mesh.area_faces
    order = np.argsort(-a)
    rng = np.random.default_rng(42)
    sample_idx = order[: min(12, len(order))]
    if len(order) > 12:
        probs = a / total_area
        extra = rng.choice(len(n), size=min(n_samples, len(n)), replace=False, p=probs)
        sample_idx = np.unique(np.concatenate([sample_idx, extra]))

    cos_tol = np.cos(np.radians(angle_tol_deg))
    covered = np.zeros(len(n), dtype=bool)
    c = mesh.triangles_center
    diag = float(np.linalg.norm(mesh.extents)) if np.all(np.isfinite(mesh.extents)) else 1.0
    plane_tol = 0.008 * max(diag, 1e-6)

    for idx in sample_idx:
        if covered[idx]:
            continue
        ref_n = n[idx]
        aligned = (n @ ref_n) >= cos_tol
        if float(np.sum(a[aligned])) < 0.02 * total_area:
            continue
        offsets = c[aligned] @ ref_n
        med_d = float(np.median(offsets))
        on_plane = aligned & (np.abs((c @ ref_n) - med_d) <= plane_tol)
        if float(np.sum(a[on_plane])) >= 0.02 * total_area:
            covered |= on_plane

    return float(np.sum(a[covered]) / total_area)


def _quick_symmetry_probe(mesh: trimesh.Trimesh, n_points: int = 1500) -> Dict[str, float]:
    """Quick mirror symmetry probe along X=0 and Y=0 around bbox center."""
    if len(mesh.faces) == 0:
        return {"x_mirror_ratio": 1.0, "y_mirror_ratio": 1.0, "best_mirror_ratio": 1.0}
    pts, _ = trimesh.sample.sample_surface(mesh, min(n_points, max(500, len(mesh.faces))))
    center = 0.5 * (mesh.bounds[0] + mesh.bounds[1])
    pts_c = pts - center
    diag = float(np.linalg.norm(mesh.extents))
    if diag <= 1e-12:
        return {"x_mirror_ratio": 1.0, "y_mirror_ratio": 1.0, "best_mirror_ratio": 1.0}

    tree = cKDTree(pts_c)
    mx = pts_c.copy()
    mx[:, 0] = -mx[:, 0]
    dx, _ = tree.query(mx, k=1)
    my = pts_c.copy()
    my[:, 1] = -my[:, 1]
    dy, _ = tree.query(my, k=1)

    rx = float(np.mean(dx) / diag)
    ry = float(np.mean(dy) / diag)
    return {
        "x_mirror_ratio": rx,
        "y_mirror_ratio": ry,
        "best_mirror_ratio": min(rx, ry),
    }


def classify_product_mode(
    planar_area_ratio: float,
    crease_edge_ratio: float,
) -> str:
    """Classify mesh into hard-surface, hybrid, or organic optimization track."""
    if planar_area_ratio >= 0.45 and crease_edge_ratio >= 0.02:
        return "hard-surface"
    if planar_area_ratio < 0.12 and crease_edge_ratio < 0.015:
        return "organic"
    return "hybrid"


def _fast_component_count(mesh: trimesh.Trimesh) -> int:
    """Count connected components in O(V + F) via SciPy CSR vertex graph instead of full submesh splitting."""
    n_v = int(len(mesh.vertices))
    faces = np.asarray(mesh.faces, dtype=np.int64)
    if n_v == 0 or len(faces) == 0:
        return 0
    rows = np.concatenate([faces[:, 0], faces[:, 1], faces[:, 2], faces[:, 1], faces[:, 2], faces[:, 0]])
    cols = np.concatenate([faces[:, 1], faces[:, 2], faces[:, 0], faces[:, 0], faces[:, 1], faces[:, 2]])
    data = np.ones(len(rows), dtype=np.int8)
    graph = csr_matrix((data, (rows, cols)), shape=(n_v, n_v))
    # Only count components over vertices referenced by at least one face
    ref_mask = np.zeros(n_v, dtype=bool)
    ref_mask[faces.ravel()] = True
    n_comp, labels = connected_components(graph, directed=False, return_labels=True)
    if np.all(ref_mask):
        return int(n_comp)
    return int(len(np.unique(labels[ref_mask])))


def _fast_signed_volume(mesh: trimesh.Trimesh) -> float:
    """Vectorized divergence-theorem closed volume without triggering adjacency builds."""
    f = np.asarray(mesh.faces, dtype=np.int64)
    v = np.asarray(mesh.vertices, dtype=np.float64)
    if len(f) == 0 or len(v) == 0:
        return 0.0
    return float(np.sum(np.einsum("ij,ij->i", v[f[:, 0]], np.cross(v[f[:, 1]], v[f[:, 2]]))) / 6.0)


def build_distance_proxy(mesh: trimesh.Trimesh, max_exact_faces: int = 35000) -> trimesh.Trimesh:
    """Return a bounded-face mesh proxy when pyembree is absent so closest_point avoids multi-minute R-tree stalls."""
    if len(mesh.faces) <= max_exact_faces or getattr(trimesh.ray, "has_embree", False):
        return mesh
    try:
        vs, fs = fast_simplification.simplify(
            np.asarray(mesh.vertices, dtype=np.float64),
            np.asarray(mesh.faces, dtype=np.int64),
            target_count=min(25000, int(max_exact_faces)),
            agg=5,
        )
        if len(fs) >= 12:
            m_px = trimesh.Trimesh(vertices=vs, faces=fs, process=False)
            m_px.update_faces(m_px.nondegenerate_faces())
            m_px.remove_unreferenced_vertices()
            if len(m_px.faces) >= 12:
                return m_px
    except Exception:
        pass
    return mesh


def bounded_closest_distances(
    target_mesh: trimesh.Trimesh,
    query_pts: np.ndarray,
    max_exact_faces: int = 35000,
) -> np.ndarray:
    """Evaluate fast point-to-mesh distances using bounded proxy or cKDTree fallback on dense meshes."""
    if len(target_mesh.faces) == 0 or len(query_pts) == 0:
        return np.zeros(len(query_pts), dtype=np.float64)
    ref = build_distance_proxy(target_mesh, max_exact_faces=max_exact_faces)
    try:
        _, dists, _ = trimesh.proximity.closest_point(ref, query_pts)
        return np.asarray(dists, dtype=np.float64)
    except Exception:
        pts, _ = trimesh.sample.sample_surface(ref, min(60000, max(4000, len(ref.faces))), seed=3)
        dists, _ = cKDTree(pts).query(query_pts, k=1)
        return np.asarray(dists, dtype=np.float64)


def diagnose_mesh(
    mesh: trimesh.Trimesh,
    crease_angle_deg: float = 28.0,
    include_probes: bool = True,
    max_diag_faces: int = 350000,
) -> Dict[str, Any]:
    """Run comprehensive topological, geometric, and noise diagnostics on a mesh."""
    boundary_edges, non_manifold_edges = _edge_topology_counts(mesh)
    deg_faces = int(np.sum(mesh.area_faces <= 1e-14)) if len(mesh.faces) > 0 else 0
    try:
        n_components = _fast_component_count(mesh)
    except Exception:
        n_components = 1

    extents = np.asarray(mesh.extents, dtype=float) if len(mesh.vertices) else np.zeros(3)
    bounds = np.asarray(mesh.bounds, dtype=float) if len(mesh.vertices) else np.zeros((2, 3))
    diag = float(np.linalg.norm(extents))
    is_ultra = bool(max_diag_faces > 0 and len(mesh.faces) > int(max_diag_faces))
    if boundary_edges > 0 or non_manifold_edges > 0:
        is_wt = False
        is_wind = False if is_ultra else bool(mesh.is_winding_consistent)
        vol = 0.0
    elif is_ultra:
        is_wt = True
        is_wind = True
        vol = abs(_fast_signed_volume(mesh))
    else:
        is_wt = bool(mesh.is_watertight)
        is_wind = bool(mesh.is_winding_consistent)
        vol = float(mesh.volume) if is_wt else 0.0

    # For ultra-dense H3.5 (e.g. 1M-5M) inputs, build a decimated proxy for heavy NNI/probe metrics
    diag_sampled = False
    work_mesh = mesh
    if is_ultra:
        proxy_target = min(200000, int(max_diag_faces))
        try:
            vs, fs = fast_simplification.simplify(
                np.asarray(mesh.vertices, dtype=np.float64),
                np.asarray(mesh.faces, dtype=np.int64),
                target_count=proxy_target,
                agg=7,
            )
            if len(fs) > 100:
                work_mesh = trimesh.Trimesh(vertices=vs, faces=fs, process=False)
                work_mesh.merge_vertices()
                diag_sampled = True
        except Exception:
            work_mesh = mesh

    # UV-split glTF meshes expose fake boundary seams that hide face adjacency;
    # evaluate raw NNI on a temporarily welded copy when >5% of faces touch boundaries.
    nni_mesh = work_mesh
    w_boundary = boundary_edges if not diag_sampled else _edge_topology_counts(work_mesh)[0]
    if len(work_mesh.faces) > 0 and w_boundary > 0.05 * len(work_mesh.faces):
        nni_mesh = work_mesh.copy()
        nni_mesh.merge_vertices(merge_tex=True, merge_norm=True)
    nni = compute_normal_noise_index(nni_mesh, crease_angle_deg=crease_angle_deg)

    result: Dict[str, Any] = {
        "n_verts": int(len(mesh.vertices)),
        "n_faces": int(len(mesh.faces)),
        "is_watertight": is_wt,
        "is_winding_consistent": is_wind,
        "boundary_edges": boundary_edges,
        "non_manifold_edges": non_manifold_edges,
        "degenerate_faces": deg_faces,
        "n_components": int(n_components),
        "volume": vol,
        "area": float(mesh.area) if len(mesh.faces) > 0 else 0.0,
        "bounds": bounds.tolist(),
        "extents": extents.tolist(),
        "bbox_diag": diag,
        "diag_sampled": diag_sampled,
        "diag_proxy_faces": int(len(work_mesh.faces)),
        **nni,
    }

    if include_probes:
        planar_ratio = _quick_planarity_estimate(work_mesh)
        sym_probe = _quick_symmetry_probe(work_mesh)
        suggested = classify_product_mode(planar_ratio, nni["crease_edge_ratio"])
        result["planar_area_ratio_est"] = planar_ratio
        result["symmetry_probe"] = sym_probe
        result["suggested_mode"] = suggested

    return result
