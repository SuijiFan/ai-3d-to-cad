"""Capability #1: Sampled core/cavity draft audit, side-slider/lifter planning, and continuous draft envelope reconstruction."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any, Dict, List, Optional, Tuple

import fast_simplification
import manifold3d as m3d
import numpy as np
from scipy.ndimage import distance_transform_edt, gaussian_filter
from scipy.spatial import cKDTree
import trimesh

from .diagnostics import bounded_closest_distances, build_distance_proxy
from .preprocess import from_manifold, to_manifold, vtk_isosurface

if TYPE_CHECKING:
    from .parting_line import PartingSurface


@dataclass
class SliderPlan:
    """Recommended mold side-action slider or internal angled lifter mechanism for an undercut cluster."""

    cluster_id: int
    mechanism_type: str  # "side_slider" | "angled_lifter"
    pull_direction: List[float]
    area_mm2: float
    projected_area_mm2: float
    min_stroke_mm: float
    centroid_mm: List[float]
    face_count: int


@dataclass
class DraftAudit:
    """Quantitative 2-plate core/cavity moldability audit for a mesh or housing half."""

    pull_axis: List[float]
    min_draft_deg: float
    cavity_ok_pct: float
    core_ok_pct: float
    zero_draft_pct: float
    undercut_pct: float
    face_classes: np.ndarray  # 0=cavity_ok, 1=core_ok, 2=zero_draft, 3=undercut
    face_draft_deg: np.ndarray
    sliders: List[SliderPlan]
    moldable_straight_pull: bool

    def to_summary_dict(self) -> Dict[str, Any]:
        return {
            "pull_axis": self.pull_axis,
            "min_draft_deg": round(self.min_draft_deg, 2),
            "cavity_ok_pct": round(self.cavity_ok_pct, 2),
            "core_ok_pct": round(self.core_ok_pct, 2),
            "zero_draft_pct": round(self.zero_draft_pct, 2),
            "undercut_pct": round(self.undercut_pct, 2),
            "moldable_straight_pull": self.moldable_straight_pull,
            "sliders": [
                {
                    "cluster_id": s.cluster_id,
                    "mechanism_type": s.mechanism_type,
                    "pull_direction": s.pull_direction,
                    "area_mm2": round(s.area_mm2, 2),
                    "projected_area_mm2": round(s.projected_area_mm2, 2),
                    "min_stroke_mm": round(s.min_stroke_mm, 2),
                    "centroid_mm": s.centroid_mm,
                    "face_count": s.face_count,
                }
                for s in self.sliders
            ],
        }


def pull_axis_alignment_matrices(
    pull_axis: Tuple[float, float, float] | List[float] | np.ndarray,
    center: Optional[np.ndarray] = None,
) -> Tuple[np.ndarray, np.ndarray]:
    """Build rigid 4x4 (to_local_z, from_local_z) transforms aligning `pull_axis` with +Z around `center`."""
    p = np.asarray(pull_axis, dtype=np.float64)
    p /= max(float(np.linalg.norm(p)), 1e-12)
    z_ax = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    dot = float(np.clip(np.dot(p, z_ax), -1.0, 1.0))

    if dot > 1.0 - 1e-8:
        eye = np.eye(4, dtype=np.float64)
        return eye, eye.copy()

    if dot < -1.0 + 1e-8:
        R3 = np.diag([1.0, -1.0, -1.0])
    else:
        v = np.cross(p, z_ax)
        s = float(np.linalg.norm(v))
        vx = np.array(
            [
                [0.0, -v[2], v[1]],
                [v[2], 0.0, -v[0]],
                [-v[1], v[0], 0.0],
            ],
            dtype=np.float64,
        )
        R3 = np.eye(3, dtype=np.float64) + vx + (vx @ vx) * ((1.0 - dot) / max(s * s, 1e-15))

    c = np.zeros(3, dtype=np.float64) if center is None else np.asarray(center, dtype=np.float64)
    T_to = np.eye(4, dtype=np.float64)
    T_to[:3, :3] = R3
    T_to[:3, 3] = c - R3 @ c

    T_from = np.eye(4, dtype=np.float64)
    T_from[:3, :3] = R3.T
    T_from[:3, 3] = c - R3.T @ c
    return T_to, T_from


def _ray_hits(mesh: trimesh.Trimesh, origins: np.ndarray, directions: np.ndarray, check: str) -> np.ndarray:
    """Require one visibility result per ray before reporting a tooling estimate."""
    try:
        hits = np.asarray(mesh.ray.intersects_any(ray_origins=origins, ray_directions=directions))
    except Exception as exc:
        raise RuntimeError(f"Cannot assess {check}: ray cast failed") from exc
    if hits.shape != (len(origins),) or hits.dtype != np.bool_:
        raise RuntimeError(f"Cannot assess {check}: expected one boolean per ray")
    return hits


def _plan_side_sliders(
    mesh: trimesh.Trimesh,
    undercut_mask: np.ndarray,
    pull_axis: np.ndarray,
    min_cluster_area_mm2: float = 4.0,
    ray_mesh: Optional[trimesh.Trimesh] = None,
) -> List[SliderPlan]:
    """Cluster contiguous undercut faces, filter micro-noise, and merge co-directional physical slider/lifter actions."""
    uc_indices = np.flatnonzero(undercut_mask)
    if len(uc_indices) == 0:
        return []

    uc_set = set(int(i) for i in uc_indices)
    adj_map: Dict[int, List[int]] = {}
    for a, b in mesh.face_adjacency:
        ia, ib = int(a), int(b)
        if ia in uc_set and ib in uc_set:
            adj_map.setdefault(ia, []).append(ib)
            adj_map.setdefault(ib, []).append(ia)

    visited = set()
    clusters: List[List[int]] = []
    for f0 in uc_indices:
        fi = int(f0)
        if fi in visited:
            continue
        comp = []
        q = deque([fi])
        visited.add(fi)
        while q:
            cur = q.popleft()
            comp.append(cur)
            for nb in adj_map.get(cur, ()):
                if nb not in visited:
                    visited.add(nb)
                    q.append(nb)
        clusters.append(comp)

    fc = np.asarray(mesh.triangles_center, dtype=np.float64)
    fn = np.asarray(mesh.face_normals, dtype=np.float64)
    fa = np.asarray(mesh.area_faces, dtype=np.float64)
    tot_area = max(float(np.sum(fa)), 1e-12)
    bmin, bmax = mesh.bounds
    center_w = 0.5 * (bmin + bmax)
    diag = max(float(np.linalg.norm(mesh.extents)), 1.0)
    eps = max(0.05, 0.0005 * diag)
    rmesh = ray_mesh if ray_mesh is not None else build_distance_proxy(mesh, max_exact_faces=12000)
    eff_min_area = max(
        float(min_cluster_area_mm2),
        0.0015 * tot_area if tot_area > 10000.0 else float(min_cluster_area_mm2),
    )

    # Candidate horizontal axes orthogonal to pull axis
    ref = np.array([1.0, 0.0, 0.0]) if abs(pull_axis[0]) < 0.85 else np.array([0.0, 1.0, 0.0])
    u = np.cross(pull_axis, ref)
    u /= max(float(np.linalg.norm(u)), 1e-12)
    v = np.cross(pull_axis, u)
    v /= max(float(np.linalg.norm(v)), 1e-12)
    horiz_dirs = [np.cos(a) * u + np.sin(a) * v for a in np.linspace(0.0, 2.0 * np.pi, 12, endpoint=False)]

    def _eval_cluster_metrics(c_idx: np.ndarray) -> Tuple[np.ndarray, str, float, float, float, np.ndarray, np.ndarray, np.ndarray]:
        c_area = float(np.sum(fa[c_idx]))
        centroid = np.average(fc[c_idx], axis=0, weights=np.maximum(fa[c_idx], 1e-12))
        rad_dir = centroid - center_w
        rad_dir = rad_dir - np.dot(rad_dir, pull_axis) * pull_axis
        rad_n = float(np.linalg.norm(rad_dir))
        cands = list(horiz_dirs)
        if rad_n > 1e-3:
            cands.append(rad_dir / rad_n)

        sample_idx = c_idx if len(c_idx) <= 48 else c_idx[np.linspace(0, len(c_idx) - 1, 48, dtype=int)]
        pts = fc[sample_idx] + eps * fn[sample_idx]
        best_dir = cands[-1]
        best_score = -1.0
        best_escape = 0.0
        for d in cands:
            hits = _ray_hits(rmesh, pts, np.tile(d, (len(pts), 1)), "slider clearance")
            esc = float(np.mean(~hits))
            proj_align = float(np.mean(np.maximum(fn[sample_idx] @ d, 0.0)))
            sc = esc + 0.15 * proj_align
            if sc > best_score:
                best_score = sc
                best_dir = d
                best_escape = esc

        mech = "side_slider" if best_escape >= 0.45 else "angled_lifter"
        cl_pts = mesh.vertices[np.unique(mesh.faces[c_idx].ravel())]
        c_bmin = np.min(cl_pts, axis=0)
        c_bmax = np.max(cl_pts, axis=0)
        proj_c = cl_pts @ best_dir
        span_along = float(np.max(proj_c) - np.min(proj_c))
        if mech == "side_slider":
            box_ext = float(np.max(np.array([bmin, bmax]) @ best_dir))
            to_edge = max(0.0, float(box_ext - np.min(proj_c)))
            stroke = max(span_along, min(to_edge, span_along + 8.0)) + 3.0
        else:
            stroke = max(span_along + 2.5, 4.0)
        proj_area = float(np.sum(fa[c_idx] * np.maximum(np.abs(fn[c_idx] @ best_dir), 0.1)))
        return best_dir, mech, span_along, stroke, proj_area, centroid, c_bmin, c_bmax

    # Step 1: Filter micro-staircase / sub-threshold noise clusters
    prelim: List[Dict[str, Any]] = []
    step_area_cap = max(25.0, 0.003 * tot_area if tot_area > 10000.0 else 20.0)
    step_span_cap = 0.85 if tot_area > 10000.0 else 0.35
    for comp in clusters:
        c_idx = np.asarray(comp, dtype=np.int64)
        c_area = float(np.sum(fa[c_idx]))
        if c_area < eff_min_area or len(c_idx) < 4:
            continue
        best_dir, mech, span_along, stroke, proj_area, centroid, c_bmin, c_bmax = _eval_cluster_metrics(c_idx)
        # Filter voxel/facet micro-steps along pull direction
        if span_along < step_span_cap and c_area < step_area_cap:
            continue
        prelim.append(
            {
                "idx": c_idx,
                "dir": best_dir,
                "mech": mech,
                "centroid": centroid,
                "bmin": c_bmin,
                "bmax": c_bmax,
            }
        )

    if not prelim:
        return []

    # Step 2: Spatial + pull-direction secondary aggregation so fragmented islands merge into physical actions
    n_p = len(prelim)
    cos_thresh = float(np.cos(np.radians(35.0 if tot_area > 10000.0 else 25.0)))
    gap_thresh = float(np.clip(0.18 * diag, 14.0, 36.0) if tot_area > 10000.0 else np.clip(0.12 * diag, 12.0, 22.0))
    merge_adj: Dict[int, List[int]] = {i: [] for i in range(n_p)}
    for i in range(n_p):
        bi0, bi1 = prelim[i]["bmin"], prelim[i]["bmax"]
        di = prelim[i]["dir"]
        mi = prelim[i]["mech"]
        for j in range(i + 1, n_p):
            if mi != prelim[j]["mech"]:
                continue
            if float(np.dot(di, prelim[j]["dir"])) < cos_thresh:
                continue
            bj0, bj1 = prelim[j]["bmin"], prelim[j]["bmax"]
            # Minimum 3D distance between axis-aligned cluster bounding boxes
            gap_vec = np.maximum(0.0, np.maximum(bi0 - bj1, bj0 - bi1))
            if float(np.linalg.norm(gap_vec)) <= gap_thresh:
                merge_adj[i].append(j)
                merge_adj[j].append(i)

    visited_p = set()
    merged_groups: List[np.ndarray] = []
    for i in range(n_p):
        if i in visited_p:
            continue
        grp_idx: List[np.ndarray] = []
        q = deque([i])
        visited_p.add(i)
        while q:
            cur = q.popleft()
            grp_idx.append(prelim[cur]["idx"])
            for nb in merge_adj[cur]:
                if nb not in visited_p:
                    visited_p.add(nb)
                    q.append(nb)
        merged_groups.append(np.concatenate(grp_idx))

    plans: List[SliderPlan] = []
    merged_groups.sort(key=lambda idx_arr: -float(np.sum(fa[idx_arr])))
    for cid, c_idx in enumerate(merged_groups):
        c_area = float(np.sum(fa[c_idx]))
        best_dir, mech, _, stroke, proj_area, centroid, _, _ = _eval_cluster_metrics(c_idx)
        plans.append(
            SliderPlan(
                cluster_id=cid,
                mechanism_type=mech,
                pull_direction=[round(float(x), 4) for x in best_dir],
                area_mm2=c_area,
                projected_area_mm2=proj_area,
                min_stroke_mm=float(stroke),
                centroid_mm=[round(float(x), 2) for x in centroid],
                face_count=len(c_idx),
            )
        )
    return plans


def analyze_draft_and_undercuts(
    mesh: trimesh.Trimesh,
    pull_axis: Tuple[float, float, float] = (0.0, 0.0, 1.0),
    min_draft_deg: float = 1.5,
) -> DraftAudit:
    """Sample 2-plate visibility at face centers, using a bounded mesh proxy when needed."""
    p = np.asarray(pull_axis, dtype=np.float64)
    p /= max(float(np.linalg.norm(p)), 1e-12)

    fn = np.asarray(mesh.face_normals, dtype=np.float64)
    fc = np.asarray(mesh.triangles_center, dtype=np.float64)
    fa = np.asarray(mesh.area_faces, dtype=np.float64)
    tot_area = max(float(np.sum(fa)), 1e-12)

    dots = np.clip(fn @ p, -1.0, 1.0)
    face_draft_deg = np.degrees(np.arcsin(np.abs(dots)))
    sin_a = float(np.sin(np.radians(min_draft_deg)))

    classes = np.full(len(fn), 2, dtype=np.int32)  # default zero_draft (2)
    pos_idx = np.flatnonzero(dots >= sin_a)
    neg_idx = np.flatnonzero(dots <= -sin_a)

    diag = max(float(np.linalg.norm(mesh.extents)), 1.0)
    eps = max(0.03, 0.0003 * diag)
    rmesh = build_distance_proxy(mesh, max_exact_faces=12000)

    for idx, direction, clear, side in ((pos_idx, p, 0, "cavity"), (neg_idx, -p, 1, "core")):
        if len(idx):
            origins = fc[idx] + eps * fn[idx]
            hits = _ray_hits(rmesh, origins, np.tile(direction, (len(idx), 1)), side)
            classes[idx] = np.where(hits, 3, clear)

    cav_pct = float(100.0 * np.sum(fa[classes == 0]) / tot_area)
    core_pct = float(100.0 * np.sum(fa[classes == 1]) / tot_area)
    zd_pct = float(100.0 * np.sum(fa[classes == 2]) / tot_area)
    uc_pct = float(100.0 * np.sum(fa[classes == 3]) / tot_area)

    sliders = _plan_side_sliders(mesh, classes == 3, p, min_cluster_area_mm2=6.0, ray_mesh=rmesh)
    moldable = bool(zd_pct < 3.5 and uc_pct < 0.8 and len(sliders) == 0)

    return DraftAudit(
        pull_axis=[round(float(x), 4) for x in p],
        min_draft_deg=float(min_draft_deg),
        cavity_ok_pct=cav_pct,
        core_ok_pct=core_pct,
        zero_draft_pct=zd_pct,
        undercut_pct=uc_pct,
        face_classes=classes,
        face_draft_deg=face_draft_deg,
        sliders=sliders,
        moldable_straight_pull=moldable,
    )


def split_draft_by_surface(
    audit: DraftAudit,
    part_mesh: trimesh.Trimesh,
    skin_mesh: trimesh.Trimesh,
    wall_mm: float,
) -> Dict[str, float]:
    """Compute area-weighted zero-draft and undercut percentages separately for cosmetic A-surface vs internal B-side."""
    if len(part_mesh.faces) == 0 or len(skin_mesh.vertices) == 0:
        return {
            "a_surface_zero_draft_pct": 0.0,
            "a_surface_undercut_pct": 0.0,
            "b_side_zero_draft_pct": 0.0,
            "b_side_undercut_pct": 0.0,
            "a_surface_area_pct": 0.0,
        }

    ref_mesh = skin_mesh
    if len(skin_mesh.faces) > 60000:
        try:
            vs, fs = fast_simplification.simplify(
                np.asarray(skin_mesh.vertices, dtype=np.float64),
                np.asarray(skin_mesh.faces, dtype=np.int64),
                target_count=60000,
                agg=4,
            )
            if len(vs) > 0:
                ref_mesh = trimesh.Trimesh(vertices=vs, faces=fs, process=False)
        except Exception:
            ref_mesh = skin_mesh

    tree = cKDTree(np.asarray(ref_mesh.vertices, dtype=np.float64))
    dists, _ = tree.query(np.asarray(part_mesh.triangles_center, dtype=np.float64), k=1)

    is_a = dists < (0.5 * float(wall_mm))
    is_b = ~is_a

    fa = np.asarray(part_mesh.area_faces, dtype=np.float64)
    tot_a = float(np.sum(fa[is_a]))
    tot_b = float(np.sum(fa[is_b]))
    tot_all = max(tot_a + tot_b, 1e-12)

    cls = audit.face_classes
    a_zd = 100.0 * float(np.sum(fa[is_a & (cls == 2)])) / tot_a if tot_a > 1e-9 else 0.0
    a_uc = 100.0 * float(np.sum(fa[is_a & (cls == 3)])) / tot_a if tot_a > 1e-9 else 0.0
    b_zd = 100.0 * float(np.sum(fa[is_b & (cls == 2)])) / tot_b if tot_b > 1e-9 else 0.0
    b_uc = 100.0 * float(np.sum(fa[is_b & (cls == 3)])) / tot_b if tot_b > 1e-9 else 0.0

    return {
        "a_surface_zero_draft_pct": round(a_zd, 2),
        "a_surface_undercut_pct": round(a_uc, 2),
        "b_side_zero_draft_pct": round(b_zd, 2),
        "b_side_undercut_pct": round(b_uc, 2),
        "a_surface_area_pct": round(100.0 * tot_a / tot_all, 2),
    }


def _cone_dilate_2d(
    field: np.ndarray,
    slope_per_mm: float,
    pitch: float,
    total_radius_mm: float,
    maximize: bool = True,
) -> np.ndarray:
    """Exact iterative Euclidean circular-cone dilation on a 2D height grid."""
    r_px = max(1, int(np.ceil(total_radius_mm / pitch)))
    step_r = 6
    n_passes = max(1, int(np.ceil(r_px / step_r)))

    # Precompute Euclidean circular disk kernel offsets
    offsets: List[Tuple[int, int, float]] = []
    for di in range(-step_r, step_r + 1):
        for dj in range(-step_r, step_r + 1):
            if di == 0 and dj == 0:
                continue
            d_euclid = float(np.hypot(di, dj))
            if d_euclid <= step_r + 0.25:
                offsets.append((di, dj, slope_per_mm * pitch * d_euclid))

    cur = field.copy()
    nx, ny = cur.shape
    for _ in range(n_passes):
        nxt = cur.copy()
        for di, dj, delta in offsets:
            sx0 = max(0, di)
            sx1 = min(nx, nx + di)
            dx0 = max(0, -di)
            dx1 = min(nx, nx - di)

            sy0 = max(0, dj)
            sy1 = min(ny, ny + dj)
            dy0 = max(0, -dj)
            dy1 = min(ny, ny - dj)

            if maximize:
                cand = cur[sx0:sx1, sy0:sy1] - delta
                nxt[dx0:dx1, dy0:dy1] = np.maximum(nxt[dx0:dx1, dy0:dy1], cand)
            else:
                cand = cur[sx0:sx1, sy0:sy1] + delta
                nxt[dx0:dx1, dy0:dy1] = np.minimum(nxt[dx0:dx1, dy0:dy1], cand)
        cur = nxt
    return cur


def _taubin_smooth_inplace(mesh: trimesh.Trimesh, lamb: float = 0.35, nu: float = -0.37, iters: int = 2) -> trimesh.Trimesh:
    """Fast volume-preserving Taubin laplacian filter via vertex adjacency."""
    v = np.asarray(mesh.vertices, dtype=np.float64).copy()
    edges = np.asarray(mesh.edges_unique, dtype=np.int64)
    if len(edges) == 0:
        return mesh
    n_v = len(v)
    deg = np.zeros(n_v, dtype=np.float64)
    np.add.at(deg, edges[:, 0], 1.0)
    np.add.at(deg, edges[:, 1], 1.0)
    deg = np.maximum(deg, 1.0)

    for _ in range(iters):
        for w in (lamb, nu):
            acc = np.zeros_like(v)
            np.add.at(acc, edges[:, 0], v[edges[:, 1]])
            np.add.at(acc, edges[:, 1], v[edges[:, 0]])
            lap = acc / deg[:, None] - v
            v += w * lap
    out = trimesh.Trimesh(vertices=v, faces=mesh.faces.copy(), process=False)
    out.fix_normals()
    return out


@dataclass
class DraftEnvelopeGrid:
    """Continuous dual height-field representation of a drafted shell supporting exact B-side spherical erosion."""

    xs: np.ndarray
    ys: np.ndarray
    pitch: float
    dz: float
    z0: float
    z1: float
    U_d: np.ndarray
    L_d: np.ndarray
    bmin_local: np.ndarray
    bmax_local: np.ndarray
    z_shift_mm: float
    slope_per_mm: float
    alpha_eff_deg: float
    T_from_local: np.ndarray
    bridge_tunnel_edt_mm: Optional[np.ndarray] = None

    def erode_solid_manifold(self, inset_mm: float, extra_draft_deg: float = 0.0) -> Optional[m3d.Manifold]:
        """Compute smooth, drafted internal core manifold via exact 3D spherical Minkowski erosion on (U_d, L_d)."""
        w = float(inset_mm)
        if w <= 0.05:
            return None
        nx, ny = self.U_d.shape
        r_px = max(1, int(np.ceil(w / self.pitch)))

        offsets: List[Tuple[int, int, float]] = []
        for di in range(-r_px, r_px + 1):
            for dj in range(-r_px, r_px + 1):
                d_mm = self.pitch * float(np.hypot(di, dj))
                if d_mm <= w + 1e-6:
                    dz_sphere = float(np.sqrt(max(0.0, w * w - d_mm * d_mm)))
                    offsets.append((di, dj, dz_sphere))
        if not offsets:
            offsets = [(0, 0, w)]

        U_in = np.full_like(self.U_d, 1e9)
        L_in = np.full_like(self.L_d, -1e9)
        for di, dj, dz_s in offsets:
            sx0, sx1 = max(0, di), min(nx, nx + di)
            dx0, dx1 = max(0, -di), min(nx, nx - di)
            sy0, sy1 = max(0, dj), min(ny, ny + dj)
            dy0, dy1 = max(0, -dj), min(ny, ny - dj)
            U_in[dx0:dx1, dy0:dy1] = np.minimum(U_in[dx0:dx1, dy0:dy1], self.U_d[sx0:sx1, sy0:sy1] - dz_s)
            L_in[dx0:dx1, dy0:dy1] = np.maximum(L_in[dx0:dx1, dy0:dy1], self.L_d[sx0:sx1, sy0:sy1] + dz_s)

        # Optional mild draft steepening on valid core cells without corrupting outer -1e9 margin
        if extra_draft_deg > 0.0:
            alpha_core = min(12.0, self.alpha_eff_deg + float(extra_draft_deg))
            slope_core = 1.0 / np.tan(np.radians(alpha_core))
            valid_u = U_in > -1e6
            valid_l = L_in < 1e6
            u_tmp = np.where(valid_u, U_in, 1e9)
            l_tmp = np.where(valid_l, L_in, -1e9)
            u_er = _cone_dilate_2d(u_tmp, slope_per_mm=slope_core, pitch=self.pitch, total_radius_mm=max(3.0, 4.0 * self.pitch), maximize=False)
            l_er = _cone_dilate_2d(l_tmp, slope_per_mm=slope_core, pitch=self.pitch, total_radius_mm=max(3.0, 4.0 * self.pitch), maximize=True)
            U_in = np.where(valid_u & (u_er > -1e6), np.minimum(U_in, u_er), U_in)
            L_in = np.where(valid_l & (l_er < 1e6), np.maximum(L_in, l_er), L_in)

        if not np.any(U_in - L_in > 0.5 * self.dz):
            return None

        nz = int(np.ceil((self.z1 - self.z0) / self.dz)) + 1
        zs = self.z0 + np.arange(nz, dtype=np.float64) * self.dz
        F_in = np.minimum(U_in[:, :, None] - zs[None, None, :], zs[None, None, :] - L_in[:, :, None]).astype(np.float32)
        if self.bridge_tunnel_edt_mm is not None and self.bridge_tunnel_edt_mm.shape == F_in.shape:
            # Keep eroded internal core >= inset_mm away from multi-layer bridge/arch tunnels
            F_in = np.minimum(F_in, (self.bridge_tunnel_edt_mm - float(inset_mm)).astype(np.float32))
        origin = np.array([self.xs[0], self.ys[0], self.z0], dtype=np.float64)
        core_mesh = vtk_isosurface(F_in, origin=origin, spacing=(self.pitch, self.pitch, self.dz), level=0.0)
        if len(core_mesh.faces) < 12:
            return None

        core_mesh = _taubin_smooth_inplace(core_mesh, lamb=0.30, nu=-0.32, iters=2)
        if abs(self.z_shift_mm) > 1e-6:
            core_mesh.apply_translation([0.0, 0.0, self.z_shift_mm])
        if not np.allclose(self.T_from_local, np.eye(4)):
            core_mesh.apply_transform(self.T_from_local)

        man = to_manifold(core_mesh)
        if man is None or man.volume() <= 1e-2:
            return None
        comps = sorted(man.decompose(), key=lambda c: -c.volume())
        if len(comps) == 1:
            return comps[0]
        v0 = float(comps[0].volume())
        kept = [c for c in comps if c.volume() >= max(20.0, 0.03 * v0)]
        if len(kept) <= 1:
            return comps[0]
        merged = kept[0]
        for kc in kept[1:]:
            merged = merged + kc
        return merged


def _projected_area_mm2(mesh: trimesh.Trimesh, pull_axis: Tuple[float, float, float]) -> float:
    """Compute true 2D projected area (mm^2) orthogonal to `pull_axis` via orthogonal triangle rasterization."""
    if len(mesh.faces) == 0:
        return 0.0
    p = np.asarray(pull_axis, dtype=np.float64)
    p /= max(float(np.linalg.norm(p)), 1e-12)
    ref = np.array([1.0, 0.0, 0.0]) if abs(p[0]) < 0.85 else np.array([0.0, 1.0, 0.0])
    u = np.cross(p, ref)
    u /= max(float(np.linalg.norm(u)), 1e-12)
    v = np.cross(p, u)

    verts = np.asarray(mesh.vertices, dtype=np.float64)
    uv = np.column_stack([verts @ u, verts @ v])
    umin, vmin = np.min(uv, axis=0)
    umax, vmax = np.max(uv, axis=0)
    diag = max(float(np.hypot(umax - umin, vmax - vmin)), 1.0)
    pitch = float(np.clip(diag / 160.0, 0.4, 2.0))
    nx = max(4, int(np.ceil((umax - umin) / pitch)) + 1)
    ny = max(4, int(np.ceil((vmax - vmin) / pitch)) + 1)
    gx = umin + (np.arange(nx) + 0.5) * pitch
    gy = vmin + (np.arange(ny) + 0.5) * pitch

    # Fast upward ray cast on 2D orthographic grid
    GX, GY = np.meshgrid(gx, gy, indexing="ij")
    c_mid = 0.5 * (mesh.bounds[0] + mesh.bounds[1])
    ray_o = c_mid + (GX.ravel()[:, None] - (c_mid @ u)) * u[None, :] + (GY.ravel()[:, None] - (c_mid @ v)) * v[None, :] + (diag + 20.0) * p[None, :]
    ray_d = np.tile(-p, (GX.size, 1))
    hits = _ray_hits(mesh, ray_o, ray_d, "projected area")
    return float(np.sum(hits)) * (pitch * pitch)


def evaluate_pull_direction_and_tonnage(
    mesh: trimesh.Trimesh,
    pull_axis: Tuple[float, float, float] = (0.0, 0.0, 1.0),
    min_draft_deg: float = 1.5,
    cavity_pressure_mpa: float = 42.0,
    auto_search: bool = False,
) -> Dict[str, Any]:
    """Estimate projected area & injection clamping tonnage; optionally search optimal orthogonal mold pull axis."""
    eval_mesh = mesh
    if len(mesh.faces) > 10000:
        try:
            vs, fs = fast_simplification.simplify(
                np.asarray(mesh.vertices, dtype=np.float64),
                np.asarray(mesh.faces, dtype=np.int64),
                target_count=10000,
                agg=3,
            )
            cand = trimesh.Trimesh(vertices=vs, faces=fs, process=False)
            cand.fix_normals()
            if len(cand.faces) >= 100:
                eval_mesh = cand
        except Exception:
            eval_mesh = mesh

    bmin_e, bmax_e = eval_mesh.bounds
    ext_e = np.maximum(bmax_e - bmin_e, 1e-6)
    fc_e = np.asarray(eval_mesh.triangles_center, dtype=np.float64)
    fn_e = np.asarray(eval_mesh.face_normals, dtype=np.float64)
    fa_e = np.asarray(eval_mesh.area_faces, dtype=np.float64)
    base_mask = (fc_e[:, 2] <= float(bmin_e[2]) + max(1.2, 0.012 * float(ext_e[2]))) & (fn_e[:, 2] <= -0.75)
    base_flat_ratio = float(np.sum(fa_e[base_mask])) / max(float(ext_e[0] * ext_e[1]), 1.0)
    is_bilateral_thin_tool = bool(
        float(ext_e[0]) <= 0.65 * float(ext_e[1])
        and float(ext_e[2]) >= 1.15 * float(ext_e[0])
    )
    is_front_back_thin_clamshell = bool(
        (not is_bilateral_thin_tool)
        and float(ext_e[1]) <= 0.65 * float(ext_e[0])
        and max(float(ext_e[0]), float(ext_e[2])) >= 1.55 * float(ext_e[1])
        and base_flat_ratio < 0.12
    )
    xy_round = 0.72 <= (float(ext_e[0]) / max(float(ext_e[1]), 1e-6)) <= 1.38
    is_strong_standing_vessel = bool(
        xy_round and base_flat_ratio >= 0.18 and float(ext_e[2]) >= 0.65 * max(float(ext_e[0]), float(ext_e[1]))
    )
    is_upright_standing = bool(
        (not is_bilateral_thin_tool)
        and (not is_front_back_thin_clamshell)
        and (base_flat_ratio >= 0.035 or (xy_round and float(ext_e[2]) >= 0.65 * max(float(ext_e[0]), float(ext_e[1]))))
    )

    def _eval_axis(ax: Tuple[float, float, float]) -> Dict[str, Any]:
        aud = analyze_draft_and_undercuts(eval_mesh, pull_axis=ax, min_draft_deg=min_draft_deg)
        proj_mm2 = _projected_area_mm2(eval_mesh, ax)
        ton = float(proj_mm2 * float(cavity_pressure_mpa) * 1.20 / 9806.65)
        score = aud.undercut_pct * 3.0 + aud.zero_draft_pct * 0.6 + len(aud.sliders) * 4.0 + 0.08 * ton
        sel_score = score
        if is_bilateral_thin_tool and abs(ax[0]) > 0.9:
            sel_score -= 22.0
        elif is_front_back_thin_clamshell and abs(ax[1]) > 0.9:
            sel_score -= 22.0
        elif is_strong_standing_vessel and abs(ax[2]) < 0.9:
            sel_score += 220.0
        elif is_upright_standing and abs(ax[2]) < 0.9:
            sel_score += 65.0
        return {
            "axis": [round(float(x), 4) for x in ax],
            "projected_area_mm2": round(proj_mm2, 1),
            "projected_area_cm2": round(proj_mm2 / 100.0, 2),
            "clamping_tonnage_t": round(ton, 2),
            "undercut_pct": round(aud.undercut_pct, 2),
            "zero_draft_pct": round(aud.zero_draft_pct, 2),
            "slider_count": len(aud.sliders),
            "cost_score": round(score, 2),
            "selection_score": round(sel_score, 2),
        }

    p_in = np.asarray(pull_axis, dtype=np.float64)
    p_in /= max(float(np.linalg.norm(p_in)), 1e-12)
    cur = _eval_axis((float(p_in[0]), float(p_in[1]), float(p_in[2])))

    if not auto_search:
        return {
            "selected_axis": cur["axis"],
            "recommended_axis": cur["axis"],
            "projected_area_cm2": cur["projected_area_cm2"],
            "clamping_tonnage_t": cur["clamping_tonnage_t"],
            "cavity_pressure_mpa": float(cavity_pressure_mpa),
            "safety_factor": 1.20,
            "candidates": [cur],
        }

    cands = [_eval_axis(ax) for ax in ((0.0, 0.0, 1.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))]
    best = min(cands, key=lambda d: d["selection_score"])
    return {
        "selected_axis": cur["axis"],
        "recommended_axis": best["axis"],
        "recommended_clamping_tonnage_t": best["clamping_tonnage_t"],
        "projected_area_cm2": cur["projected_area_cm2"],
        "clamping_tonnage_t": cur["clamping_tonnage_t"],
        "cavity_pressure_mpa": float(cavity_pressure_mpa),
        "safety_factor": 1.20,
        "candidates": cands,
    }


def reconstruct_drafted_solid(
    mesh: trimesh.Trimesh,
    parting: Optional[PartingSurface] = None,
    pull_axis: Tuple[float, float, float] = (0.0, 0.0, 1.0),
    target_draft_deg: float = 2.0,
    audit_draft_deg: float = 1.5,
    grid_pitch_mm: Optional[float] = None,
    return_envelope: bool = False,
) -> Any:
    """Reconstruct shallow undercuts & vertical walls into a straight-pull drafted envelope, preserving bridge topologies."""
    pre_audit = analyze_draft_and_undercuts(mesh, pull_axis=pull_axis, min_draft_deg=audit_draft_deg)

    p = np.asarray(pull_axis, dtype=np.float64)
    p /= max(float(np.linalg.norm(p)), 1e-12)
    center_w = 0.5 * (mesh.bounds[0] + mesh.bounds[1])
    T_to, T_from = pull_axis_alignment_matrices(p, center=center_w)
    is_eye = bool(np.allclose(T_to, np.eye(4)))

    work_mesh = mesh if is_eye else mesh.copy().apply_transform(T_to)
    ray_work = build_distance_proxy(work_mesh, max_exact_faces=14000)

    bmin, bmax = work_mesh.bounds
    ext = np.maximum(work_mesh.extents, 1e-6)
    diag = float(np.linalg.norm(ext))

    # Bridge/arch safety check on 48x48 coarse vertical rays in local +Z space
    gx = np.linspace(float(bmin[0]) + 0.02 * ext[0], float(bmax[0]) - 0.02 * ext[0], 48)
    gy = np.linspace(float(bmin[1]) + 0.02 * ext[1], float(bmax[1]) - 0.02 * ext[1], 48)
    GX, GY = np.meshgrid(gx, gy, indexing="ij")
    probe_origins = np.column_stack([GX.ravel(), GY.ravel(), np.full(GX.size, float(bmax[2]) + 5.0)])
    probe_dirs = np.tile(np.array([0.0, 0.0, -1.0]), (GX.size, 1))

    hit_cols = 0
    multi_bridge_cols = 0
    try:
        locs_p, idx_p, _ = ray_work.ray.intersects_location(
            ray_origins=probe_origins,
            ray_directions=probe_dirs,
            multiple_hits=True,
        )
        if len(locs_p) > 0:
            order = np.argsort(idx_p)
            s_idx = idx_p[order]
            s_z = locs_p[order, 2]
            uniq_cols, split_at = np.unique(s_idx, return_index=True)
            groups = np.split(s_z, split_at[1:])
            min_arch_gap = max(15.0, 0.25 * float(ext[2]))
            for gz in groups:
                hit_cols += 1
                zs = np.sort(gz)
                if len(zs) >= 4:
                    air_gaps = zs[2::2] - zs[1 : len(zs) - 1 : 2]
                    if len(air_gaps) > 0 and float(np.max(air_gaps)) > min_arch_gap:
                        multi_bridge_cols += 1
    except Exception as exc:
        raise RuntimeError("Cannot assess bridge gaps for draft reconstruction") from exc

    bridge_pct = 100.0 * multi_bridge_cols / max(hit_cols, 1)

    # Continuous Euclidean Cone-Dilation Envelope Reconstruction (margin +14 mm supports deep internal core/rib erosion)
    alpha_eff = float(target_draft_deg) + 0.75
    slope = 1.0 / np.tan(np.radians(alpha_eff))  # dz / dr
    half_h = 0.5 * float(ext[2])
    max_spread = float(half_h / max(slope, 1.0) + 14.0)

    pitch = float(grid_pitch_mm) if grid_pitch_mm is not None else float(np.clip(diag / 185.0, 0.45, 0.90))
    pad = max(16.0, max_spread + 4.0 * pitch)
    nx = int(np.ceil((float(ext[0]) + 2.0 * pad) / pitch)) + 1
    ny = int(np.ceil((float(ext[1]) + 2.0 * pad) / pitch)) + 1
    if nx * ny > 280 * 280:
        scale_p = float(np.sqrt((nx * ny) / (260.0 * 260.0)))
        pitch *= scale_p
        nx = int(np.ceil((float(ext[0]) + 2.0 * pad) / pitch)) + 1
        ny = int(np.ceil((float(ext[1]) + 2.0 * pad) / pitch)) + 1

    xs = np.linspace(float(bmin[0]) - pad, float(bmax[0]) + pad, nx)
    ys = np.linspace(float(bmin[1]) - pad, float(bmax[1]) + pad, ny)
    XX, YY = np.meshgrid(xs, ys, indexing="ij")

    origins = np.column_stack([XX.ravel(), YY.ravel(), np.full(XX.size, float(bmax[2]) + 5.0)])
    dirs = np.tile(np.array([0.0, 0.0, -1.0]), (XX.size, 1))

    H_top = np.full(XX.size, -1e9, dtype=np.float64)
    H_bot = np.full(XX.size, 1e9, dtype=np.float64)
    bridge_gaps: List[Tuple[int, int, float, float]] = []
    min_arch_gap_fine = max(15.0, 0.25 * float(ext[2]))
    try:
        locs, idx_ray, _ = ray_work.ray.intersects_location(
            ray_origins=origins,
            ray_directions=dirs,
            multiple_hits=True,
        )
        if len(locs) > 0:
            np.maximum.at(H_top, idx_ray, locs[:, 2])
            np.minimum.at(H_bot, idx_ray, locs[:, 2])
            if bridge_pct > 5.0:
                order_f = np.argsort(idx_ray)
                s_idx_f = idx_ray[order_f]
                s_z_f = locs[order_f, 2]
                uniq_cols_f, split_at_f, counts_f = np.unique(s_idx_f, return_index=True, return_counts=True)
                multi_pos = np.where(counts_f >= 4)[0]
                if len(multi_pos) > 0:
                    groups_f = np.split(s_z_f, split_at_f[1:])
                    for pos in multi_pos:
                        col = int(uniq_cols_f[pos])
                        zs_col = np.sort(groups_f[pos])
                        ci, cj = divmod(col, ny)
                        for k in range(1, len(zs_col) - 2, 2):
                            g_lo = float(zs_col[k])
                            g_hi = float(zs_col[k + 1])
                            if (g_hi - g_lo) > min_arch_gap_fine:
                                bridge_gaps.append((ci, cj, g_lo, g_hi))
    except Exception as exc:
        raise RuntimeError("Cannot sample the draft envelope") from exc

    H_top_2d = H_top.reshape(nx, ny)
    H_bot_2d = H_bot.reshape(nx, ny)
    if not np.any(H_top_2d > -1e8):
        fail_meta = {
            "reconstructed": False,
            "reason": "ray_sampling_empty",
            "pre_audit": pre_audit.to_summary_dict(),
            "post_audit": pre_audit.to_summary_dict(),
        }
        return (mesh.copy(), fail_meta, None) if return_envelope else (mesh.copy(), fail_meta)

    # Exact cone dilation guarantees |grad H| <= cot(alpha) everywhere -> |n.z| >= sin(alpha)
    U_d = _cone_dilate_2d(H_top_2d, slope_per_mm=slope, pitch=pitch, total_radius_mm=max_spread, maximize=True)
    L_d = _cone_dilate_2d(H_bot_2d, slope_per_mm=slope, pitch=pitch, total_radius_mm=max_spread, maximize=False)

    valid_u_2d = U_d > -1e6
    if np.any(valid_u_2d):
        w_u = gaussian_filter(valid_u_2d.astype(np.float64), sigma=0.65)
        num_u = gaussian_filter(np.where(valid_u_2d, U_d, 0.0), sigma=0.65)
        U_d = np.where(valid_u_2d & (w_u > 1e-4), num_u / np.maximum(w_u, 1e-6), U_d)
    valid_l_2d = L_d < 1e6
    if np.any(valid_l_2d):
        w_l = gaussian_filter(valid_l_2d.astype(np.float64), sigma=0.65)
        num_l = gaussian_filter(np.where(valid_l_2d, L_d, 0.0), sigma=0.65)
        L_d = np.where(valid_l_2d & (w_l > 1e-4), num_l / np.maximum(w_l, 1e-6), L_d)

    U_d = np.minimum(U_d, float(bmax[2]))
    L_d = np.maximum(L_d, float(bmin[2]))

    # Anisotropic finer Z spacing keeps the parting seam crisp without inflating zero-draft triangles
    dz = 0.65 * pitch
    z_pad = 3.0 * dz
    z0 = float(bmin[2]) - z_pad
    z1 = float(bmax[2]) + z_pad
    nz = int(np.ceil((z1 - z0) / dz)) + 1
    zs = z0 + np.arange(nz, dtype=np.float64) * dz

    F = np.minimum(U_d[:, :, None] - zs[None, None, :], zs[None, None, :] - L_d[:, :, None]).astype(np.float32)

    bridge_tunnel_edt_mm: Optional[np.ndarray] = None
    multi_bridge_preserved = False
    if bridge_pct > 5.0 and len(bridge_gaps) >= 4 and (nx * ny * nz) <= 22_000_000:
        tun_occ = np.zeros((nx, ny, nz), dtype=bool)
        gap_mask_2d = np.zeros((nx, ny), dtype=bool)
        gap_lo_2d = np.full((nx, ny), 1e9, dtype=np.float64)
        gap_hi_2d = np.full((nx, ny), -1e9, dtype=np.float64)
        for ci, cj, g_lo, g_hi in bridge_gaps:
            k0 = max(0, int(np.searchsorted(zs, g_lo, side="left")))
            k1 = min(nz, int(np.searchsorted(zs, g_hi, side="right")))
            if k1 > k0:
                tun_occ[ci, cj, k0:k1] = True
                gap_mask_2d[ci, cj] = True
                gap_lo_2d[ci, cj] = min(gap_lo_2d[ci, cj], g_lo)
                gap_hi_2d[ci, cj] = max(gap_hi_2d[ci, cj], g_hi)

        # Extend air tunnel out through open-air entrances/exits across U_d's cone flare (never into solid pillars)
        r_open = max(2, int(np.ceil(max(3.0, max_spread * 0.25) / pitch)))
        for di in range(-r_open, r_open + 1):
            for dj in range(-r_open, r_open + 1):
                if (di == 0 and dj == 0) or (di * di + dj * dj > r_open * r_open):
                    continue
                sx0, sx1 = max(0, di), min(nx, nx + di)
                dx0, dx1 = max(0, -di), min(nx, nx - di)
                sy0, sy1 = max(0, dj), min(ny, ny + dj)
                dy0, dy1 = max(0, -dj), min(ny, ny - dj)
                src_m = gap_mask_2d[sx0:sx1, sy0:sy1]
                lo_s = gap_lo_2d[sx0:sx1, sy0:sy1]
                # Only open sky / low deck outside overhead bridge (never bite full-height vertical pillars)
                open_sky = src_m & (H_top_2d[dx0:dx1, dy0:dy1] <= lo_s + 2.0)
                if np.any(open_sky):
                    tun_occ[dx0:dx1, dy0:dy1, :] |= (
                        open_sky[:, :, None] & tun_occ[sx0:sx1, sy0:sy1, :]
                    )

        if np.any(tun_occ):
            d_out = distance_transform_edt(~tun_occ, sampling=(pitch, pitch, dz)).astype(np.float32)
            d_in = distance_transform_edt(tun_occ, sampling=(pitch, pitch, dz)).astype(np.float32)
            tun_sdf_mm = (d_out - d_in).astype(np.float32)
            F = np.minimum(F, tun_sdf_mm)
            bridge_tunnel_edt_mm = d_out
            multi_bridge_preserved = True

    origin = np.array([xs[0], ys[0], z0], dtype=np.float64)
    rec = vtk_isosurface(F, origin=origin, spacing=(pitch, pitch, dz), level=0.0)
    if len(rec.faces) < 12:
        fail_meta = {
            "reconstructed": False,
            "reason": "empty_isosurface",
            "pre_audit": pre_audit.to_summary_dict(),
            "post_audit": pre_audit.to_summary_dict(),
        }
        return (mesh.copy(), fail_meta, None) if return_envelope else (mesh.copy(), fail_meta)

    rec = _taubin_smooth_inplace(rec, lamb=0.32, nu=-0.34, iters=2)
    man = to_manifold(rec)
    if man is not None and man.volume() > 0:
        comps = sorted(man.decompose(), key=lambda c: -c.volume())
        if comps:
            sig_min = max(20.0, 0.025 * float(comps[0].volume()))
            kept_c = [c for c in comps if float(c.volume()) >= sig_min]
            if not kept_c:
                kept_c = [comps[0]]
            rec = from_manifold(kept_c[0] if len(kept_c) == 1 else m3d.Manifold.compose(kept_c))

    # Snap min Z to exact ground plane z_min of local mesh, then rotate back if custom pull_axis
    z_shift = float(bmin[2]) - float(rec.bounds[0, 2])
    rec.apply_translation([0.0, 0.0, z_shift])
    if not is_eye:
        rec.apply_transform(T_from)

    envelope = DraftEnvelopeGrid(
        xs=xs,
        ys=ys,
        pitch=pitch,
        dz=dz,
        z0=z0,
        z1=z1,
        U_d=U_d,
        L_d=L_d,
        bmin_local=bmin.copy(),
        bmax_local=bmax.copy(),
        z_shift_mm=z_shift,
        slope_per_mm=slope,
        alpha_eff_deg=alpha_eff,
        T_from_local=T_from,
        bridge_tunnel_edt_mm=bridge_tunnel_edt_mm,
    )

    # Measure surface deviation & post-reconstruction draft improvement
    pts_s, _ = trimesh.sample.sample_surface(mesh, min(2000, max(500, len(mesh.faces))), seed=7)
    dists = bounded_closest_distances(rec, pts_s, max_exact_faces=12000)

    post_audit = analyze_draft_and_undercuts(rec, pull_axis=pull_axis, min_draft_deg=audit_draft_deg)

    meta = {
        "reconstructed": True,
        "target_draft_deg": float(target_draft_deg),
        "pitch_mm": round(pitch, 3),
        "mean_dev_mm": round(float(np.mean(dists)), 3),
        "p95_dev_mm": round(float(np.percentile(dists, 95)), 3),
        "max_dev_mm": round(float(np.max(dists)), 3),
        "multi_hit_column_pct": round(bridge_pct, 2),
        "multi_bridge_preserved": bool(multi_bridge_preserved),
        "pre_audit": pre_audit.to_summary_dict(),
        "post_audit": post_audit.to_summary_dict(),
    }
    if return_envelope:
        return rec, meta, envelope
    return rec, meta
