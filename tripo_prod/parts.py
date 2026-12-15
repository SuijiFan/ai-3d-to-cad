"""Concavity-aware semantic part segmentation for multi-material rendering & sub-assembly prep."""

from __future__ import annotations

from typing import Any, Dict, List, Tuple

import numpy as np
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree
import trimesh

from .primitives import PrimitiveModel


def map_native_part_labels(
    mesh: trimesh.Trimesh,
    native_parts: List[Tuple[str, trimesh.Trimesh]],
) -> Tuple[np.ndarray, Dict[str, Any]]:
    """Assign per-face part labels from Tripo 3.5 native scene parts via surface-KDTree + 1-ring majority smoothing."""
    n_faces = int(len(mesh.faces))
    if n_faces == 0 or not native_parts:
        return np.zeros(n_faces, dtype=np.int32), {
            "n_parts": 1 if n_faces > 0 else 0,
            "source": "tripo_native_parts",
            "concave_edges": 0,
            "parts": [],
        }

    pts_list: List[np.ndarray] = []
    lbl_list: List[np.ndarray] = []
    valid_names: List[str] = []
    for raw_name, pm in native_parts:
        if len(pm.faces) == 0 or len(pm.vertices) == 0:
            continue
        pid = len(valid_names)
        valid_names.append(str(raw_name))
        n_samp = min(4000, max(400, len(pm.faces) * 2))
        try:
            s_pts, _ = trimesh.sample.sample_surface(pm, n_samp, seed=11 + pid)
        except Exception:
            s_pts = np.asarray(pm.triangles_center, dtype=np.float64)
        v_pts = np.asarray(pm.vertices, dtype=np.float64)
        if len(v_pts) > 2500:
            step = max(1, len(v_pts) // 2500)
            v_pts = v_pts[::step]
        comb_pts = np.vstack([np.asarray(s_pts, dtype=np.float64), v_pts])
        pts_list.append(comb_pts)
        lbl_list.append(np.full(len(comb_pts), pid, dtype=np.int32))

    if not pts_list:
        return np.zeros(n_faces, dtype=np.int32), {
            "n_parts": 1,
            "source": "tripo_native_parts",
            "concave_edges": 0,
            "parts": [],
        }

    all_pts = np.vstack(pts_list)
    all_lbls = np.concatenate(lbl_list)
    tree = cKDTree(all_pts)
    fc = np.asarray(mesh.triangles_center, dtype=np.float64)
    _, nn = tree.query(fc, k=1)
    part_ids = all_lbls[nn].astype(np.int32)

    # Vectorized 1-ring face-adjacency majority smoothing to keep part seams clean after surface remeshing/denoising
    n_k = len(valid_names)
    adj = np.asarray(mesh.face_adjacency, dtype=np.int64)
    if len(adj) > 0 and n_k > 1:
        fa = np.asarray(mesh.area_faces, dtype=np.float64)
        votes = np.zeros((n_faces, n_k), dtype=np.float64)
        np.add.at(votes, (np.arange(n_faces), part_ids), 1.5 * np.maximum(fa, 1e-9))
        np.add.at(votes, (adj[:, 0], part_ids[adj[:, 1]]), np.maximum(fa[adj[:, 1]], 1e-9))
        np.add.at(votes, (adj[:, 1], part_ids[adj[:, 0]]), np.maximum(fa[adj[:, 0]], 1e-9))
        part_ids = np.argmax(votes, axis=1).astype(np.int32)

    fa = np.asarray(mesh.area_faces, dtype=np.float64)
    total_area = max(float(np.sum(fa)), 1e-9)
    summaries: List[Dict[str, Any]] = []
    for pid, pname in enumerate(valid_names):
        mask = part_ids == pid
        if not np.any(mask):
            continue
        area_val = float(np.sum(fa[mask]))
        cent = np.mean(fc[mask], axis=0)
        summaries.append(
            {
                "part_id": int(pid),
                "name": pname,
                "faces": int(np.sum(mask)),
                "area_mm2": area_val,
                "area_pct": float(100.0 * area_val / total_area),
                "dominant_primitive": "native_part",
                "centroid_mm": [float(cent[0]), float(cent[1]), float(cent[2])],
            }
        )

    return part_ids, {
        "n_parts": len(summaries),
        "source": "tripo_native_parts",
        "concave_edges": 0,
        "parts": summaries,
    }


def segment_semantic_parts(
    mesh: trimesh.Trimesh,
    prim_model: PrimitiveModel,
    crease_angle_deg: float = 28.0,
    min_part_ratio: float = 0.015,
    max_parts: int = 6,
) -> Tuple[np.ndarray, Dict[str, Any]]:
    """Segment mesh into meaningful structural/material zones along concave seams and primitive breaks."""
    n_faces = int(len(mesh.faces))
    if n_faces == 0:
        return np.zeros(0, dtype=np.int32), {"n_parts": 0, "parts": []}

    fn = np.asarray(mesh.face_normals, dtype=np.float64)
    fc = np.asarray(mesh.triangles_center, dtype=np.float64)
    fa = np.asarray(mesh.area_faces, dtype=np.float64)
    total_area = max(float(np.sum(fa)), 1e-9)

    adj = np.asarray(mesh.face_adjacency, dtype=np.int64)
    if len(adj) == 0:
        return np.zeros(n_faces, dtype=np.int32), {
            "n_parts": 1,
            "parts": [{"part_id": 0, "area_mm2": total_area, "area_pct": 100.0, "dominant_primitive": "freeform"}],
        }

    i_idx = adj[:, 0]
    j_idx = adj[:, 1]
    dots_n = np.clip(np.einsum("ij,ij->i", fn[i_idx], fn[j_idx]), -1.0, 1.0)
    ang_deg = np.degrees(np.arccos(dots_n))

    # Signed concavity test: fc[j] lies in the positive half-space of fn[i] on a concave groove
    diff_c = fc[j_idx] - fc[i_idx]
    diff_len = np.maximum(np.linalg.norm(diff_c, axis=1), 1e-9)
    signed_proj = np.einsum("ij,ij->i", diff_c, fn[i_idx]) / diff_len
    is_concave = signed_proj > 0.04

    # Map each face to its primitive type id (0=freeform, 1=plane, 2=cylinder, 3=cone, 4=sphere)
    type_code = {"freeform": 0, "plane": 1, "cylinder": 2, "cone": 3, "sphere": 4}
    face_ptype = np.zeros(n_faces, dtype=np.int8)
    for fid_arr, p in (
        (p.face_indices, p) for p in prim_model.patches.values()
    ):
        face_ptype[fid_arr] = type_code.get(p.ptype, 0)

    concave_thresh = max(float(crease_angle_deg) * 0.78, 22.0)
    type_changed = face_ptype[i_idx] != face_ptype[j_idx]
    cut_mask = (is_concave & (ang_deg >= concave_thresh)) | (type_changed & (ang_deg >= 32.0))

    keep = adj[~cut_mask]
    if len(keep) > 0:
        rows = np.concatenate([keep[:, 0], keep[:, 1]])
        cols = np.concatenate([keep[:, 1], keep[:, 0]])
        data = np.ones(len(rows), dtype=np.int8)
        graph = csr_matrix((data, (rows, cols)), shape=(n_faces, n_faces))
        n_comp, labels = connected_components(graph, directed=False, return_labels=True)
    else:
        n_comp = n_faces
        labels = np.arange(n_faces, dtype=np.int32)

    labels = labels.astype(np.int32)
    if n_comp > 1:
        # Compute region areas & inter-region boundary lengths along cut edges
        elens = np.linalg.norm(
            mesh.vertices[mesh.face_adjacency_edges[:, 0]] - mesh.vertices[mesh.face_adjacency_edges[:, 1]],
            axis=1,
        )
        reg_area = np.bincount(labels, weights=fa, minlength=n_comp).astype(np.float64)

        # Build symmetric adjacency weight map between initial components
        l_i = labels[i_idx]
        l_j = labels[j_idx]
        cross = l_i != l_j
        nbr_weights: Dict[int, Dict[int, float]] = {}
        for a, b, w in zip(l_i[cross], l_j[cross], elens[cross]):
            ai, bi, wf = int(a), int(b), float(w)
            nbr_weights.setdefault(ai, {})[bi] = nbr_weights.get(ai, {}).get(bi, 0.0) + wf
            nbr_weights.setdefault(bi, {})[ai] = nbr_weights.get(bi, {}).get(ai, 0.0) + wf

        # Disjoint-set union-find with weighted neighbor merging
        parent = list(range(n_comp))

        def find_root(x: int) -> int:
            while parent[x] != x:
                parent[x] = parent[parent[x]]
                x = parent[x]
            return x

        def merge_into(small: int, target: int) -> None:
            rs, rt = find_root(small), find_root(target)
            if rs == rt:
                return
            parent[rs] = rt
            reg_area[rt] += reg_area[rs]
            reg_area[rs] = 0.0
            s_nbrs = nbr_weights.pop(rs, {})
            t_nbrs = nbr_weights.setdefault(rt, {})
            t_nbrs.pop(rs, None)
            for nb, bw in s_nbrs.items():
                rnb = find_root(nb)
                if rnb == rt or rnb == rs:
                    continue
                t_nbrs[rnb] = t_nbrs.get(rnb, 0.0) + bw
                nb_map = nbr_weights.setdefault(rnb, {})
                nb_map.pop(rs, None)
                nb_map[rt] = nb_map.get(rt, 0.0) + bw

        # 1. Merge tiny regions (< min_part_ratio * total_area) into longest-shared neighbor
        min_area = float(min_part_ratio) * total_area
        order = np.argsort(reg_area)
        for c in order:
            rc = find_root(int(c))
            if reg_area[rc] <= 0.0 or reg_area[rc] >= min_area:
                continue
            cands = {find_root(nb): bw for nb, bw in nbr_weights.get(rc, {}).items() if find_root(nb) != rc}
            if cands:
                best_nb = max(cands.items(), key=lambda kv: kv[1])[0]
                merge_into(rc, best_nb)

        # 2. Enforce max_parts cap by merging smallest regions first
        active_roots = [r for r in range(n_comp) if parent[r] == r and reg_area[r] > 0.0]
        while len(active_roots) > max_parts:
            active_roots.sort(key=lambda r: reg_area[r])
            smallest = active_roots[0]
            cands = {find_root(nb): bw for nb, bw in nbr_weights.get(smallest, {}).items() if find_root(nb) != smallest}
            if cands:
                best_nb = max(cands.items(), key=lambda kv: kv[1])[0]
                merge_into(smallest, best_nb)
            else:
                # Disjoint fragment > max_parts: merge into second smallest/largest available region
                merge_into(smallest, active_roots[-1])
            active_roots = [r for r in range(n_comp) if parent[r] == r and reg_area[r] > 0.0]

        roots_map = np.array([find_root(x) for x in range(n_comp)], dtype=np.int32)
        labels = roots_map[labels]

    # Relabel cleanly 0..K-1 in descending area order
    uniq_ids, counts = np.unique(labels, return_counts=True)
    area_by_id = [(int(uid), float(np.sum(fa[labels == uid]))) for uid in uniq_ids]
    area_by_id.sort(key=lambda t: -t[1])

    remap = {old_id: new_id for new_id, (old_id, _) in enumerate(area_by_id)}
    final_ids = np.vectorize(remap.__getitem__)(labels).astype(np.int32)

    inv_code = {0: "freeform", 1: "plane", 2: "cylinder", 3: "cone", 4: "sphere"}
    part_summaries = []
    for new_id, (_, area_val) in enumerate(area_by_id):
        mask = final_ids == new_id
        ptypes, p_areas = [], []
        sub_types = face_ptype[mask]
        sub_fa = fa[mask]
        dom_type = inv_code[int(np.argmax(np.bincount(sub_types, weights=sub_fa, minlength=5)))]
        cent = np.mean(fc[mask], axis=0)
        part_summaries.append({
            "part_id": int(new_id),
            "faces": int(np.sum(mask)),
            "area_mm2": float(area_val),
            "area_pct": float(100.0 * area_val / total_area),
            "dominant_primitive": dom_type,
            "centroid_mm": [float(cent[0]), float(cent[1]), float(cent[2])],
        })

    return final_ids, {
        "n_parts": len(part_summaries),
        "concave_edges": int(np.sum(is_concave & (ang_deg >= concave_thresh))),
        "parts": part_summaries,
    }
