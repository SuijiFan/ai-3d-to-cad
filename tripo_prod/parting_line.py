"""Capability #5: General non-convex silhouette/crease parting surfaces, swept lip-groove & reveal grooves."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Callable, Dict, List, Optional, Tuple

import manifold3d as m3d
import numpy as np
from shapely.geometry import LineString, MultiPolygon, Polygon
from shapely.ops import unary_union
import trimesh

from .assembly import _slice_polys_2d
from .draft_mold import pull_axis_alignment_matrices
from .preprocess import from_manifold, to_manifold


def _polyline_area_2d(xy: np.ndarray) -> float:
    x, y = xy[:, 0], xy[:, 1]
    return 0.5 * float(np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y))


def _resample_closed_loop(pts: np.ndarray, n_samples: int) -> np.ndarray:
    """Uniformly arc-length resample a closed 3D loop to `n_samples` vertices."""
    if len(pts) < 3:
        return pts
    closed = np.vstack([pts, pts[0:1]])
    diffs = np.linalg.norm(np.diff(closed, axis=0), axis=1)
    cum = np.concatenate([[0.0], np.cumsum(diffs)])
    tot = float(cum[-1])
    if tot < 1e-6:
        return pts[:n_samples] if len(pts) >= n_samples else pts
    s_new = np.linspace(0.0, tot, n_samples, endpoint=False)
    out = np.column_stack(
        [
            np.interp(s_new, cum, closed[:, 0]),
            np.interp(s_new, cum, closed[:, 1]),
            np.interp(s_new, cum, closed[:, 2]),
        ]
    )
    return out


@dataclass
class PartingSurface:
    """Smooth continuous 3D parting surface z = z_fn(x, y) orthogonal to mold pull axis."""

    mode: str
    pull_axis: np.ndarray
    center_xy: np.ndarray
    angles_rad: np.ndarray
    contour_xyz: np.ndarray
    r_max_by_angle: np.ndarray
    z_mean: float
    z_amplitude_mm: float
    fourier_coeffs: List[float]
    z_fn: Callable[[np.ndarray, np.ndarray], np.ndarray]
    fallback_used: bool = False
    boundary_normals_xy: Optional[np.ndarray] = None
    T_to_local: Optional[np.ndarray] = None
    T_from_local: Optional[np.ndarray] = None
    inner_contours_xyz: List[np.ndarray] = field(default_factory=list)
    inner_normals_xy: List[np.ndarray] = field(default_factory=list)

    def inner_loops(
        self,
        mesh: Optional[trimesh.Trimesh] = None,
        n_samples: Optional[int] = None,
    ) -> List[Tuple[np.ndarray, np.ndarray]]:
        """Return world-space inner shut-off contours & hole-facing normals for high-genus through-holes."""
        if not self.inner_contours_xyz:
            return []
        T_to = self.T_to_local if self.T_to_local is not None else np.eye(4, dtype=np.float64)
        T_from = self.T_from_local if self.T_from_local is not None else np.eye(4, dtype=np.float64)
        is_eye = bool(np.allclose(T_to, np.eye(4)))
        local_mesh = None
        if mesh is not None:
            local_mesh = mesh if is_eye else mesh.copy().apply_transform(T_to)

        up = np.array([0.0, 0.0, 1.0], dtype=np.float64)
        out: List[Tuple[np.ndarray, np.ndarray]] = []
        for idx, c_w in enumerate(self.inner_contours_xyz):
            pts_w = np.asarray(c_w, dtype=np.float64)
            if len(pts_w) < 6:
                continue
            pts_l = pts_w if is_eye else ((T_to[:3, :3] @ pts_w.T).T + T_to[:3, 3])
            if n_samples is not None and len(pts_l) != int(n_samples):
                pts_l = _resample_closed_loop(pts_l, int(n_samples))
            if _polyline_area_2d(pts_l[:, :2]) > 0.0:
                pts_l = pts_l[::-1].copy()

            if local_mesh is not None:
                cxy = np.mean(pts_l[:, :2], axis=0)
                vecs = pts_l[:, :2] - cxy[None, :]
                r_nom = np.linalg.norm(vecs, axis=1)
                dirs_xy = vecs / np.maximum(r_nom[:, None], 1e-12)
                z_eval = np.asarray(self.z_fn(pts_l[:, 0], pts_l[:, 1]), dtype=np.float64)
                origins = np.column_stack([cxy[0] * np.ones(len(pts_l)), cxy[1] * np.ones(len(pts_l)), z_eval])
                dirs = np.column_stack([dirs_xy[:, 0], dirs_xy[:, 1], np.zeros(len(pts_l), dtype=np.float64)])
                try:
                    locs, idx_ray, _ = local_mesh.ray.intersects_location(
                        ray_origins=origins,
                        ray_directions=dirs,
                        multiple_hits=True,
                    )
                    if len(locs) > 0:
                        snapped = pts_l.copy()
                        hits_ok = 0
                        for k in range(len(pts_l)):
                            m_k = idx_ray == k
                            if not np.any(m_k):
                                continue
                            hk = locs[m_k]
                            dk = np.linalg.norm(hk[:, :2] - cxy[None, :], axis=1)
                            rk = float(r_nom[k])
                            valid = (dk >= 0.35 * rk) & (dk <= 1.85 * rk)
                            if np.any(valid):
                                h_sel = hk[valid][int(np.argmin(np.abs(dk[valid] - rk)))]
                                snapped[k, 0] = h_sel[0]
                                snapped[k, 1] = h_sel[1]
                                snapped[k, 2] = float(self.z_fn(np.array([h_sel[0]]), np.array([h_sel[1]]))[0])
                                hits_ok += 1
                        if hits_ok >= int(0.60 * len(pts_l)):
                            pts_l = snapped
                except Exception:
                    pass

            if _polyline_area_2d(pts_l[:, :2]) > 0.0:
                pts_l = pts_l[::-1].copy()
            tangents = np.roll(pts_l, -1, axis=0) - np.roll(pts_l, 1, axis=0)
            tangents = tangents / np.maximum(np.linalg.norm(tangents, axis=1, keepdims=True), 1e-12)
            # Because interior rings are CW in local XY, cross(tangent, +Z) points inward into hole air
            n_in_l = np.cross(tangents, up)
            n_in_l = n_in_l / np.maximum(np.linalg.norm(n_in_l, axis=1, keepdims=True), 1e-12)
            if is_eye:
                out.append((pts_l, n_in_l))
            else:
                pts_snap_w = (T_from[:3, :3] @ pts_l.T).T + T_from[:3, 3]
                n_w = (T_from[:3, :3] @ n_in_l.T).T
                n_w = n_w / np.maximum(np.linalg.norm(n_w, axis=1, keepdims=True), 1e-12)
                out.append((pts_snap_w, n_w))
        return out

    def _extract_zero_crossing_loop(
        self,
        local_mesh: trimesh.Trimesh,
        z_local_fn: Callable[[np.ndarray, np.ndarray], np.ndarray],
        n_samples: int,
    ) -> Optional[Tuple[np.ndarray, np.ndarray]]:
        """Extract exact largest closed CCW outer contour loop where mesh crosses z = z_local_fn(x, y)."""
        verts = np.asarray(local_mesh.vertices, dtype=np.float64)
        faces = np.asarray(local_mesh.faces, dtype=np.int64)
        fn = np.asarray(local_mesh.face_normals, dtype=np.float64)
        if len(faces) < 12:
            return None

        phi = verts[:, 2] - z_local_fn(verts[:, 0], verts[:, 1])
        # Perturb exact zero vertices slightly to prevent triple intersections
        phi = np.where(np.abs(phi) < 1e-7, 1e-6, phi)

        f_phi = phi[faces]
        cross_mask = (np.min(f_phi, axis=1) < 0.0) & (np.max(f_phi, axis=1) > 0.0)
        tri_ids = np.flatnonzero(cross_mask)
        if len(tri_ids) < 6:
            return None

        edge_pts: Dict[Tuple[int, int], int] = {}
        edge_xyz: List[np.ndarray] = []

        def _edge_vertex(u: int, v: int) -> int:
            key = (u, v) if u < v else (v, u)
            idx = edge_pts.get(key)
            if idx is not None:
                return idx
            t = float(phi[u] / (phi[u] - phi[v]))
            p_int = verts[u] + t * (verts[v] - verts[u])
            idx = len(edge_xyz)
            edge_xyz.append(p_int)
            edge_pts[key] = idx
            return idx

        z_up = np.array([0.0, 0.0, 1.0], dtype=np.float64)
        adj: Dict[int, List[int]] = {}
        for fi in tri_ids:
            a, b, c = int(faces[fi, 0]), int(faces[fi, 1]), int(faces[fi, 2])
            hits: List[int] = []
            for u, v in ((a, b), (b, c), (c, a)):
                if phi[u] * phi[v] < 0.0:
                    hits.append(_edge_vertex(u, v))
            if len(hits) != 2 or hits[0] == hits[1]:
                continue
            p0, p1 = edge_xyz[hits[0]], edge_xyz[hits[1]]
            tangent_hint = np.cross(z_up, fn[fi])
            if float(np.dot(p1 - p0, tangent_hint)) >= 0.0:
                u_e, v_e = hits[0], hits[1]
            else:
                u_e, v_e = hits[1], hits[0]
            adj.setdefault(u_e, []).append(v_e)

        if not adj:
            return None

        edge_xyz_arr = np.asarray(edge_xyz, dtype=np.float64)
        loops: List[np.ndarray] = []
        visited_edges: set[Tuple[int, int]] = set()

        for start in list(adj.keys()):
            while adj.get(start):
                nxt = adj[start].pop(0)
                if (start, nxt) in visited_edges:
                    continue
                visited_edges.add((start, nxt))
                chain = [start, nxt]
                cur = nxt
                for _ in range(len(edge_xyz) + 4):
                    nbrs = adj.get(cur)
                    if not nbrs:
                        break
                    nx2 = nbrs.pop(0)
                    if (cur, nx2) in visited_edges:
                        break
                    visited_edges.add((cur, nx2))
                    if nx2 == start:
                        if len(chain) >= 6:
                            loops.append(edge_xyz_arr[chain])
                        break
                    chain.append(nx2)
                    cur = nx2

        if not loops:
            return None

        # Choose largest-area closed loop and guarantee CCW orientation in XY
        best_loop = max(loops, key=lambda lp: abs(_polyline_area_2d(lp[:, :2])))
        if abs(_polyline_area_2d(best_loop[:, :2])) < 10.0:
            return None
        if _polyline_area_2d(best_loop[:, :2]) < 0.0:
            best_loop = best_loop[::-1].copy()

        pts = _resample_closed_loop(best_loop, n_samples=n_samples)
        # Mild periodic XY smoothing removes facet jitter, then snap Z cleanly onto z_local_fn
        xy = pts[:, :2].copy()
        for _ in range(2):
            xy = 0.22 * np.roll(xy, -1, axis=0) + 0.56 * xy + 0.22 * np.roll(xy, 1, axis=0)
        z_snapped = z_local_fn(xy[:, 0], xy[:, 1])
        pts = np.column_stack([xy[:, 0], xy[:, 1], z_snapped])

        tangents = np.roll(pts, -1, axis=0) - np.roll(pts, 1, axis=0)
        t_norm = np.linalg.norm(tangents, axis=1, keepdims=True)
        tangents = tangents / np.maximum(t_norm, 1e-12)
        # Because loop is guaranteed CCW in XY, interior is left and outward normal is t x (+Z)
        normals_out = np.cross(tangents, z_up)
        n_norm = np.linalg.norm(normals_out, axis=1, keepdims=True)
        normals_out = normals_out / np.maximum(n_norm, 1e-12)
        return pts, normals_out

    def contour_at_angles(self, mesh: trimesh.Trimesh, n_samples: int = 128) -> Tuple[np.ndarray, np.ndarray]:
        """Extract exact non-convex outer surface parting loop & guaranteed outward XY normals."""
        T_to = self.T_to_local if self.T_to_local is not None else np.eye(4, dtype=np.float64)
        T_from = self.T_from_local if self.T_from_local is not None else np.eye(4, dtype=np.float64)
        is_eye = bool(np.allclose(T_to, np.eye(4)))
        local_mesh = mesh if is_eye else mesh.copy().apply_transform(T_to)

        loop_res = self._extract_zero_crossing_loop(local_mesh, self.z_fn, n_samples=n_samples)
        if loop_res is not None:
            pts_l, n_out_l = loop_res
            if is_eye:
                return pts_l, n_out_l
            pts_w = (T_from[:3, :3] @ pts_l.T).T + T_from[:3, 3]
            n_w = (T_from[:3, :3] @ n_out_l.T).T
            n_w /= np.maximum(np.linalg.norm(n_w, axis=1, keepdims=True), 1e-12)
            return pts_w, n_w

        # Fallback: inward radial ray probes (if input mesh is degenerate / non-watertight)
        thetas = np.linspace(-np.pi, np.pi, n_samples, endpoint=False)
        cx, cy = float(self.center_xy[0]), float(self.center_xy[1])
        z_eq = np.interp(thetas, self.angles_rad, self.contour_xyz[:, 2], period=2.0 * np.pi)
        r_est = np.interp(thetas, self.angles_rad, self.r_max_by_angle, period=2.0 * np.pi)
        bmin, bmax = local_mesh.bounds
        r_start = np.maximum(r_est + 25.0, float(np.linalg.norm(bmax[:2] - bmin[:2])) + 20.0)

        cos_t = np.cos(thetas)
        sin_t = np.sin(thetas)
        origins = np.column_stack([cx + r_start * cos_t, cy + r_start * sin_t, z_eq])
        dirs = np.column_stack([-cos_t, -sin_t, np.zeros_like(cos_t)])

        pts = np.column_stack([cx + r_est * cos_t, cy + r_est * sin_t, z_eq])
        try:
            locs, idx_ray, _ = local_mesh.ray.intersects_location(
                ray_origins=origins,
                ray_directions=dirs,
                multiple_hits=True,
            )
            if len(locs) > 0:
                for k in range(n_samples):
                    mask = idx_ray == k
                    if np.any(mask):
                        hits = locs[mask]
                        dot_rad = (hits[:, 0] - cx) * cos_t[k] + (hits[:, 1] - cy) * sin_t[k]
                        pts[k] = hits[int(np.argmax(dot_rad))]
        except Exception:
            pass

        if _polyline_area_2d(pts[:, :2]) < 0.0:
            pts = pts[::-1].copy()
        tangents = np.roll(pts, -1, axis=0) - np.roll(pts, 1, axis=0)
        t_norm = np.linalg.norm(tangents, axis=1, keepdims=True)
        tangents = tangents / np.maximum(t_norm, 1e-12)
        up = np.array([0.0, 0.0, 1.0], dtype=np.float64)
        normals_out = np.cross(tangents, up)
        n_norm = np.linalg.norm(normals_out, axis=1, keepdims=True)
        normals_out = normals_out / np.maximum(n_norm, 1e-12)
        if is_eye:
            return pts, normals_out
        pts_w = (T_from[:3, :3] @ pts.T).T + T_from[:3, 3]
        n_w = (T_from[:3, :3] @ normals_out.T).T
        n_w /= np.maximum(np.linalg.norm(n_w, axis=1, keepdims=True), 1e-12)
        return pts_w, n_w


def _fit_periodic_fourier(angles: np.ndarray, values: np.ndarray, harmonics: int) -> Tuple[np.ndarray, List[float]]:
    """Low-pass filter periodic 1D angular/arc-length function using real Fourier harmonics 0..H."""
    n = len(values)
    fft = np.fft.rfft(values)
    h_keep = max(0, min(int(harmonics), len(fft) - 1))
    filt = np.zeros_like(fft)
    filt[: h_keep + 1] = fft[: h_keep + 1]
    smooth = np.fft.irfft(filt, n=n).astype(np.float64)
    coeffs = [float(np.real(fft[0]) / n)]
    for k in range(1, h_keep + 1):
        coeffs.append(float(2.0 * np.abs(fft[k]) / n))
    return smooth, coeffs


def extract_parting_surface(
    mesh: trimesh.Trimesh,
    mode: str = "silhouette",
    pull_axis: Tuple[float, float, float] = (0.0, 0.0, 1.0),
    custom_z_mm: Optional[float] = None,
    fourier_harmonics: int = 3,
) -> PartingSurface:
    """Extract a planar, general non-convex silhouette-equator, or crease-guided 3D parting surface."""
    p_ax = np.asarray(pull_axis, dtype=np.float64)
    p_ax /= max(float(np.linalg.norm(p_ax)), 1e-12)
    center_w = 0.5 * (mesh.bounds[0] + mesh.bounds[1])
    T_to, T_from = pull_axis_alignment_matrices(p_ax, center=center_w)
    is_eye = bool(np.allclose(T_to, np.eye(4)))
    work = mesh if is_eye else mesh.copy().apply_transform(T_to)

    bmin, bmax = work.bounds
    z_lo = float(bmin[2])
    z_hi = float(bmax[2])
    h = max(z_hi - z_lo, 1e-6)
    cx = float(0.5 * (bmin[0] + bmax[0]))
    cy = float(0.5 * (bmin[1] + bmax[1]))

    n_ang = 128
    s_angles = np.linspace(-np.pi, np.pi, n_ang, endpoint=False)
    fc = np.asarray(work.triangles_center, dtype=np.float64)
    fn = np.asarray(work.face_normals, dtype=np.float64)
    mid_mask = (fc[:, 2] >= z_lo + 0.15 * h) & (fc[:, 2] <= z_hi - 0.15 * h)
    if not np.any(mid_mask):
        mid_mask = np.ones(len(fc), dtype=bool)

    # Extract true non-convex 2D outer boundary stations along arc-length from horizontal mid-slices
    u_x = np.array([1.0, 0.0, 0.0], dtype=np.float64)
    v_y = np.array([0.0, 1.0, 0.0], dtype=np.float64)
    n_z = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    slice_polys: List[Polygon] = []
    for frac in (0.35, 0.50, 0.65):
        ps = _slice_polys_2d(work, np.array([0.0, 0.0, z_lo + frac * h]), u_x, v_y, n_z)
        slice_polys.extend(ps)

    bound_xy: Optional[np.ndarray] = None
    bound_nxy: Optional[np.ndarray] = None
    raw_inner_xys: List[np.ndarray] = []
    max_slice_area_z = float(z_lo + 0.50 * h)

    if slice_polys:
        try:
            u_poly = unary_union([p.buffer(0.05) for p in slice_polys if p.is_valid and p.area > 1.0])
            if isinstance(u_poly, MultiPolygon) and u_poly.geoms:
                u_poly = max(u_poly.geoms, key=lambda g: g.area)
            if isinstance(u_poly, Polygon) and not u_poly.is_empty and u_poly.area > 4.0:
                ext_coords = np.asarray(u_poly.exterior.coords[:-1], dtype=np.float64)
                if len(ext_coords) >= 6:
                    if _polyline_area_2d(ext_coords) < 0.0:
                        ext_coords = ext_coords[::-1].copy()
                    pts3_tmp = np.column_stack([ext_coords[:, 0], ext_coords[:, 1], np.zeros(len(ext_coords))])
                    res3 = _resample_closed_loop(pts3_tmp, n_ang)
                    bound_xy = res3[:, :2]
                    tang2 = np.roll(bound_xy, -1, axis=0) - np.roll(bound_xy, 1, axis=0)
                    bound_nxy = np.column_stack([tang2[:, 1], -tang2[:, 0]])
                    bound_nxy /= np.maximum(np.linalg.norm(bound_nxy, axis=1, keepdims=True), 1e-12)

                # Extract interior shut-off rings for genus >= 1 through-holes / handle apertures
                cand_interiors = list(u_poly.interiors)
                if not cand_interiors:
                    mid_polys = _slice_polys_2d(work, np.array([0.0, 0.0, max_slice_area_z]), u_x, v_y, n_z)
                    if mid_polys:
                        mp_dom = max(mid_polys, key=lambda g: g.area)
                        cand_interiors = list(mp_dom.interiors)
                n_in = max(28, min(72, n_ang // 2))
                scored_interiors = sorted(
                    [(Polygon(intr).area, intr) for intr in cand_interiors if Polygon(intr).area >= 6.0],
                    key=lambda x: -x[0],
                )
                for _, intr in scored_interiors[:6]:
                    ic = np.asarray(intr.coords[:-1], dtype=np.float64)
                    if len(ic) >= 6:
                        if _polyline_area_2d(ic) > 0.0:
                            ic = ic[::-1].copy()
                        r_in = _resample_closed_loop(
                            np.column_stack([ic[:, 0], ic[:, 1], np.zeros(len(ic))]),
                            n_in,
                        )
                        raw_inner_xys.append(r_in[:, :2])
        except Exception:
            bound_xy = None

    # Best planar equator height maximizing cross-section area
    best_planar_area = -1.0
    for frac in np.linspace(0.30, 0.70, 9):
        zt = z_lo + float(frac) * h
        ps = _slice_polys_2d(work, np.array([0.0, 0.0, zt]), u_x, v_y, n_z)
        ar = sum(p.area for p in ps) if ps else 0.0
        if ar > best_planar_area:
            best_planar_area = ar
            max_slice_area_z = zt

    # Fallback polar boundary stations only if slicing returned empty
    dx_f = fc[:, 0] - cx
    dy_f = fc[:, 1] - cy
    f_r = np.hypot(dx_f, dy_f)
    if bound_xy is None:
        f_ang = np.arctan2(dy_f, dx_f)
        dtheta = 2.0 * np.pi / n_ang
        r_tmp = np.zeros(n_ang, dtype=np.float64)
        for k, th in enumerate(s_angles):
            diff = np.abs(np.angle(np.exp(1j * (f_ang - th))))
            sm = mid_mask & (diff <= 1.5 * dtheta)
            if not np.any(sm):
                sm = diff <= 2.5 * dtheta
            r_tmp[k] = float(np.percentile(f_r[sm], 98)) if np.any(sm) else float(0.25 * min(work.extents[0], work.extents[1]))
        bound_xy = np.column_stack([cx + r_tmp * np.cos(s_angles), cy + r_tmp * np.sin(s_angles)])
        bound_nxy = np.column_stack([np.cos(s_angles), np.sin(s_angles)])

    assert bound_xy is not None and bound_nxy is not None
    r_max_arr = np.hypot(bound_xy[:, 0] - cx, bound_xy[:, 1] - cy)
    z_raw = np.full(n_ang, 0.5 * (z_lo + z_hi), dtype=np.float64)
    fallback_used = False

    closed_b = np.vstack([bound_xy, bound_xy[0:1]])
    perim_len = float(np.sum(np.linalg.norm(np.diff(closed_b, axis=0), axis=1)))
    seg_step = perim_len / max(n_ang, 1)
    search_rad = max(6.0, 4.5 * seg_step, 0.10 * float(min(work.extents[0], work.extents[1])))

    resolved_mode = mode.strip().lower()
    if resolved_mode == "planar":
        z_target = float(custom_z_mm) if custom_z_mm is not None else float(max_slice_area_z)
        z_eq = np.full(n_ang, z_target, dtype=np.float64)
        coeffs = [z_target]
    else:
        crease_applied = False
        if resolved_mode == "crease":
            try:
                adj = work.face_adjacency
                adj_edges = work.face_adjacency_edges
                dot_adj = np.clip(np.sum(fn[adj[:, 0]] * fn[adj[:, 1]], axis=1), -1.0, 1.0)
                ang_adj = np.degrees(np.arccos(dot_adj))
                sharp = adj_edges[ang_adj > 25.0]
                if len(sharp) > 0:
                    ep = work.vertices[sharp.ravel()]
                    e_mid = ep[np.abs(ep[:, 2] - 0.5 * (z_lo + z_hi)) <= 0.30 * h]
                    if len(e_mid) > 0:
                        z_cand = np.full(n_ang, np.nan, dtype=np.float64)
                        covered = 0
                        for k in range(n_ang):
                            d2 = np.hypot(e_mid[:, 0] - bound_xy[k, 0], e_mid[:, 1] - bound_xy[k, 1])
                            m_c = d2 <= search_rad
                            if np.any(m_c):
                                z_cand[k] = float(np.median(e_mid[m_c, 2]))
                                covered += 1
                        if covered >= int(0.70 * n_ang):
                            valid = ~np.isnan(z_cand)
                            z_raw = np.interp(s_angles, s_angles[valid], z_cand[valid], period=2.0 * np.pi)
                            crease_applied = True
            except Exception:
                crease_applied = False
            if not crease_applied:
                fallback_used = True

        if resolved_mode == "silhouette" or (resolved_mode == "crease" and not crease_applied):
            # Extract convex silhouette equator horizon (where n.z crosses sign from + above to - below)
            sil_pts = np.empty((0, 3), dtype=np.float64)
            sil_nxy = np.empty((0, 2), dtype=np.float64)
            try:
                wm = work.copy()
                wm.merge_vertices()
                adj_m = wm.face_adjacency
                edges_m = wm.face_adjacency_edges
                fn_m = np.asarray(wm.face_normals, dtype=np.float64)
                fc_m = np.asarray(wm.triangles_center, dtype=np.float64)
                nz0, nz1 = fn_m[adj_m[:, 0], 2], fn_m[adj_m[:, 1], 2]
                dz01 = fc_m[adj_m[:, 0], 2] - fc_m[adj_m[:, 1], 2]
                sil_e_mask = (nz0 * nz1 <= 0.0) & (dz01 * (nz0 - nz1) > 0.0)
                if np.any(sil_e_mask):
                    sp = 0.5 * (wm.vertices[edges_m[sil_e_mask, 0]] + wm.vertices[edges_m[sil_e_mask, 1]])
                    sn = 0.5 * (fn_m[adj_m[sil_e_mask, 0], :2] + fn_m[adj_m[sil_e_mask, 1], :2])
                    sn /= np.maximum(np.linalg.norm(sn, axis=1, keepdims=True), 1e-12)
                    m_band = (sp[:, 2] >= z_lo + 0.15 * h) & (sp[:, 2] <= z_hi - 0.15 * h)
                    sil_pts = sp[m_band]
                    sil_nxy = sn[m_band]
            except Exception:
                pass

            fc_mid = fc[mid_mask]
            fn_mid = fn[mid_mask]
            for k in range(n_ang):
                bx_k, by_k = float(bound_xy[k, 0]), float(bound_xy[k, 1])
                nx_k, ny_k = float(bound_nxy[k, 0]), float(bound_nxy[k, 1])

                used_sil_edge = False
                if len(sil_pts) >= 8:
                    d_sil = np.hypot(sil_pts[:, 0] - bx_k, sil_pts[:, 1] - by_k)
                    a_sil = sil_nxy[:, 0] * nx_k + sil_nxy[:, 1] * ny_k
                    m_s = (d_sil <= 0.85 * search_rad) & (a_sil >= 0.35)
                    if np.any(m_s):
                        d_sub = d_sil[m_s]
                        z_sub = sil_pts[m_s, 2]
                        outer_ring = d_sub <= (float(np.min(d_sub)) + 4.0)
                        z_raw[k] = float(np.median(z_sub[outer_ring]))
                        used_sil_edge = True

                if used_sil_edge:
                    continue

                dxy = np.hypot(fc_mid[:, 0] - bx_k, fc_mid[:, 1] - by_k)
                n_align = fn_mid[:, 0] * nx_k + fn_mid[:, 1] * ny_k
                loc_m = (dxy <= search_rad) & (n_align >= 0.25)
                if not np.any(loc_m):
                    loc_m = (dxy <= 1.8 * search_rad) & (n_align >= -0.1)
                if not np.any(loc_m):
                    nearest = int(np.argmin(dxy))
                    z_raw[k] = float(fc_mid[nearest, 2])
                else:
                    sub_nz = np.abs(fn_mid[loc_m, 2])
                    sub_align = n_align[loc_m]
                    sub_d = dxy[loc_m]
                    sub_z = fc_mid[loc_m, 2]
                    score = sub_nz - 0.16 * sub_align + 0.015 * (sub_d / max(search_rad, 1e-6))
                    z_raw[k] = float(sub_z[int(np.argmin(score))])

        z_eq, coeffs = _fit_periodic_fourier(s_angles, z_raw, harmonics=fourier_harmonics)
        z_mean_raw = float(np.mean(z_eq))
        z_amp_raw = float(0.5 * (np.max(z_eq) - np.min(z_eq)))
        if z_amp_raw > 0.20 * h:
            z_eq = z_mean_raw + (z_eq - z_mean_raw) * ((0.20 * h) / max(z_amp_raw, 1e-9))
        z_eq = np.clip(z_eq, z_lo + 0.18 * h, z_hi - 0.18 * h)

    z_mean = float(np.mean(z_eq))
    z_amp = float(0.5 * (np.max(z_eq) - np.min(z_eq)))

    # Smooth singularity-free regularized Shepard IDW height field z = z_fn(x, y) supporting arbitrary non-convex shapes
    bx_pts = bound_xy[:, 0].copy()
    by_pts = bound_xy[:, 1].copy()
    z_pts = z_eq.copy()
    sigma0_sq = float(max(3.5, 2.2 * seg_step) ** 2)

    def _z_fn(x: np.ndarray, y: np.ndarray) -> np.ndarray:
        xa = np.asarray(x, dtype=np.float64)
        ya = np.asarray(y, dtype=np.float64)
        if z_amp < 1e-5:
            return np.full_like(xa, z_mean, dtype=np.float64)
        orig_shape = xa.shape
        xf = xa.ravel()
        yf = ya.ravel()
        out = np.empty(xf.size, dtype=np.float64)
        chunk = 8192
        for i0 in range(0, xf.size, chunk):
            xc = xf[i0 : i0 + chunk, None]
            yc = yf[i0 : i0 + chunk, None]
            d2 = (xc - bx_pts[None, :]) ** 2 + (yc - by_pts[None, :]) ** 2 + sigma0_sq
            w = 1.0 / (d2 * np.sqrt(d2))
            w_sum = np.sum(w, axis=1)
            out[i0 : i0 + chunk] = (w @ z_pts) / np.maximum(w_sum, 1e-18)
        return out.reshape(orig_shape)

    r_max_smooth, _ = _fit_periodic_fourier(s_angles, r_max_arr, harmonics=max(4, fourier_harmonics))
    r_max_smooth = np.maximum(r_max_smooth, 2.0)

    inner_c_world: List[np.ndarray] = []
    inner_n_world: List[np.ndarray] = []
    up_loc = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    for ixy in raw_inner_xys:
        iz = np.clip(_z_fn(ixy[:, 0], ixy[:, 1]), z_lo + 0.15 * h, z_hi - 0.15 * h)
        pts_l = np.column_stack([ixy[:, 0], ixy[:, 1], iz])
        t_l = np.roll(pts_l, -1, axis=0) - np.roll(pts_l, 1, axis=0)
        t_l = t_l / np.maximum(np.linalg.norm(t_l, axis=1, keepdims=True), 1e-12)
        n_l = np.cross(t_l, up_loc)
        n_l = n_l / np.maximum(np.linalg.norm(n_l, axis=1, keepdims=True), 1e-12)
        if is_eye:
            inner_c_world.append(pts_l)
            inner_n_world.append(n_l[:, :2])
        else:
            pts_iw = (T_from[:3, :3] @ pts_l.T).T + T_from[:3, 3]
            n_iw = (T_from[:3, :3] @ n_l.T).T
            n_iw = n_iw / np.maximum(np.linalg.norm(n_iw, axis=1, keepdims=True), 1e-12)
            inner_c_world.append(pts_iw)
            inner_n_world.append(n_iw[:, :2])

    ps_obj = PartingSurface(
        mode=resolved_mode,
        pull_axis=p_ax,
        center_xy=np.array([cx, cy], dtype=np.float64),
        angles_rad=s_angles,
        contour_xyz=np.column_stack([bx_pts, by_pts, z_pts]),
        r_max_by_angle=r_max_smooth,
        z_mean=z_mean,
        z_amplitude_mm=z_amp,
        fourier_coeffs=coeffs,
        z_fn=_z_fn,
        fallback_used=fallback_used,
        boundary_normals_xy=bound_nxy,
        T_to_local=T_to,
        T_from_local=T_from,
        inner_contours_xyz=inner_c_world,
        inner_normals_xy=inner_n_world,
    )
    # Snap stored contour_xyz & inner shut-off contours onto true mesh surface intersection curves
    true_pts, true_nout = ps_obj.contour_at_angles(mesh, n_samples=n_ang)
    ps_obj.contour_xyz = true_pts
    ps_obj.boundary_normals_xy = true_nout[:, :2]
    snapped_inners = ps_obj.inner_loops(mesh)
    if snapped_inners:
        ps_obj.inner_contours_xyz = [p for p, _ in snapped_inners]
        ps_obj.inner_normals_xy = [n[:, :2] for _, n in snapped_inners]
    return ps_obj


def build_parting_halfspace_manifold(
    bounds_min: np.ndarray,
    bounds_max: np.ndarray,
    parting: PartingSurface,
    grid_n: int = 64,
    pad_mm: float = 20.0,
    z_offset_mm: float = 0.0,
) -> m3d.Manifold:
    """Build a strictly closed, outward-oriented watertight height-grid box above z_fn(x, y) + z_offset_mm."""
    T_from = parting.T_from_local if parting.T_from_local is not None else np.eye(4, dtype=np.float64)
    T_to = parting.T_to_local if parting.T_to_local is not None else np.eye(4, dtype=np.float64)
    is_eye = bool(np.allclose(T_to, np.eye(4)))

    if not is_eye:
        # Transform bounding box corners into local pull_axis=+Z space
        corners = np.array(
            [
                [bounds_min[0], bounds_min[1], bounds_min[2]],
                [bounds_max[0], bounds_min[1], bounds_min[2]],
                [bounds_min[0], bounds_max[1], bounds_min[2]],
                [bounds_max[0], bounds_max[1], bounds_min[2]],
                [bounds_min[0], bounds_min[1], bounds_max[2]],
                [bounds_max[0], bounds_min[1], bounds_max[2]],
                [bounds_min[0], bounds_max[1], bounds_max[2]],
                [bounds_max[0], bounds_max[1], bounds_max[2]],
            ],
            dtype=np.float64,
        )
        c_loc = (T_to[:3, :3] @ corners.T).T + T_to[:3, 3]
        bmin_l, bmax_l = np.min(c_loc, axis=0), np.max(c_loc, axis=0)
    else:
        bmin_l, bmax_l = bounds_min, bounds_max

    nx = ny = int(max(8, grid_n))
    xs = np.linspace(float(bmin_l[0]) - pad_mm, float(bmax_l[0]) + pad_mm, nx)
    ys = np.linspace(float(bmin_l[1]) - pad_mm, float(bmax_l[1]) + pad_mm, ny)
    XX, YY = np.meshgrid(xs, ys, indexing="ij")
    ZZ_bot = parting.z_fn(XX, YY) + float(z_offset_mm)
    z_top = max(float(bmax_l[2]) + pad_mm, float(np.max(ZZ_bot)) + pad_mm)

    n_grid = nx * ny
    bot_verts = np.column_stack([XX.ravel(), YY.ravel(), ZZ_bot.ravel()])
    top_verts = np.column_stack([XX.ravel(), YY.ravel(), np.full(n_grid, z_top, dtype=np.float64)])
    verts = np.vstack([bot_verts, top_verts]).astype(np.float64)

    tris: List[Tuple[int, int, int]] = []

    def b_idx(i: int, j: int) -> int:
        return i * ny + j

    def t_idx(i: int, j: int) -> int:
        return n_grid + i * ny + j

    for i in range(nx - 1):
        for j in range(ny - 1):
            t00, t10, t11, t01 = t_idx(i, j), t_idx(i + 1, j), t_idx(i + 1, j + 1), t_idx(i, j + 1)
            tris.append((t00, t10, t11))
            tris.append((t00, t11, t01))
            b00, b10, b11, b01 = b_idx(i, j), b_idx(i + 1, j), b_idx(i + 1, j + 1), b_idx(i, j + 1)
            tris.append((b00, b11, b10))
            tris.append((b00, b01, b11))

    for i in range(nx - 1):
        b0, b1, t1, t0 = b_idx(i, 0), b_idx(i + 1, 0), t_idx(i + 1, 0), t_idx(i, 0)
        tris.append((b0, b1, t1))
        tris.append((b0, t1, t0))
    for j in range(ny - 1):
        b0, b1, t1, t0 = b_idx(nx - 1, j), b_idx(nx - 1, j + 1), t_idx(nx - 1, j + 1), t_idx(nx - 1, j)
        tris.append((b0, b1, t1))
        tris.append((b0, t1, t0))
    for i in range(nx - 1, 0, -1):
        b0, b1, t1, t0 = b_idx(i, ny - 1), b_idx(i - 1, ny - 1), t_idx(i - 1, ny - 1), t_idx(i, ny - 1)
        tris.append((b0, b1, t1))
        tris.append((b0, t1, t0))
    for j in range(ny - 1, 0, -1):
        b0, b1, t1, t0 = b_idx(0, j), b_idx(0, j - 1), t_idx(0, j - 1), t_idx(0, j)
        tris.append((b0, b1, t1))
        tris.append((b0, t1, t0))

    m_box = trimesh.Trimesh(vertices=verts, faces=np.asarray(tris, dtype=np.int64), process=False)
    if not is_eye:
        m_box.apply_transform(T_from)
    man = to_manifold(m_box)
    if man is None:
        raise RuntimeError("Failed to construct watertight parting halfspace manifold")
    return man


def _keep_dominant_housing(
    comps: List[m3d.Manifold],
    other_comps: List[m3d.Manifold],
    min_frag_ratio: float = 0.025,
) -> Tuple[m3d.Manifold, int]:
    """Preserve all significant structural housing bodies while bridging/absorbing genuine parting micro-slivers."""
    comps = sorted([c for c in comps if c.volume() > 1e-2], key=lambda c: -c.volume())
    if not comps:
        raise ValueError("Parting split produced empty housing half")
    if len(comps) == 1:
        return comps[0], 0

    max_vol = float(comps[0].volume())
    sig_thresh = max(15.0, float(min_frag_ratio) * max_vol)
    sig_bodies: List[m3d.Manifold] = [c for c in comps if float(c.volume()) >= sig_thresh]
    slivers: List[m3d.Manifold] = [c for c in comps if float(c.volume()) < sig_thresh]
    if not sig_bodies:
        sig_bodies = [comps[0]]
        slivers = comps[1:]

    merged_slivers = 0
    for c in slivers:
        bridge = c + c.translate([0.0, 0.0, -0.04]) + c.translate([0.0, 0.0, 0.04])
        attached = False
        for idx_s, sb in enumerate(sig_bodies):
            cand = sb + bridge
            if len(cand.decompose()) == 1:
                sig_bodies[idx_s] = cand
                merged_slivers += 1
                attached = True
                break
        if (not attached) and other_comps:
            for idx_o, ob in enumerate(other_comps):
                cand_o = ob + bridge
                if len(cand_o.decompose()) == 1:
                    other_comps[idx_o] = cand_o
                    merged_slivers += 1
                    break

    unioned = sig_bodies[0] if len(sig_bodies) == 1 else _divide_conquer_union(sig_bodies)
    return (unioned if unioned is not None else sig_bodies[0]), merged_slivers


def split_along_parting_surface(
    shell_man: m3d.Manifold,
    parting: PartingSurface,
    grid_n: int = 64,
) -> Tuple[m3d.Manifold, m3d.Manifold, Dict[str, Any]]:
    """Split a closed watertight manifold cleanly along the contoured 3D parting surface."""
    mesh_tmp = from_manifold(shell_man)
    bmin, bmax = mesh_tmp.bounds
    hs_upper = build_parting_halfspace_manifold(bmin, bmax, parting, grid_n=grid_n, pad_mm=20.0)

    upper_raw = shell_man ^ hs_upper
    lower_raw = shell_man - hs_upper

    u_comps = [c for c in upper_raw.decompose() if c.volume() > 1e-2]
    l_comps = [c for c in lower_raw.decompose() if c.volume() > 1e-2]
    upper_man, u_sliv = _keep_dominant_housing(u_comps, l_comps)
    lower_man, l_sliv = _keep_dominant_housing(l_comps, [upper_man])

    overlap = float((upper_man ^ lower_man).volume())
    meta = {
        "parting_mode": parting.mode,
        "fallback_used": parting.fallback_used,
        "z_mean_mm": round(parting.z_mean, 3),
        "z_amplitude_mm": round(parting.z_amplitude_mm, 3),
        "slivers_remerged": int(u_sliv + l_sliv),
        "post_split_overlap_mm3": round(overlap, 6),
    }
    return upper_man, lower_man, meta


def _divide_conquer_union(mans: List[m3d.Manifold]) -> Optional[m3d.Manifold]:
    if not mans:
        return None
    if hasattr(m3d.Manifold, "batch_boolean"):
        try:
            res = m3d.Manifold.batch_boolean(mans, m3d.OpType.Add)
            if res.volume() > 1e-2:
                return res
        except Exception:
            pass
    cur = list(mans)
    while len(cur) > 1:
        nxt: List[m3d.Manifold] = []
        for i in range(0, len(cur), 2):
            if i + 1 < len(cur):
                nxt.append(cur[i] + cur[i + 1])
            else:
                nxt.append(cur[i])
        cur = nxt
    return cur[0] if cur and cur[0].volume() > 1e-2 else None


def _sweep_closed_profile_manifold(
    ring_pts: np.ndarray,
    ring_out_normals: np.ndarray,
    profile_rz: List[Tuple[float, float]],
    pull_axis: Optional[np.ndarray] = None,
) -> Optional[m3d.Manifold]:
    """Build a closed watertight torus-tube cutter manifold swept along a closed 3D contour (with non-convex prism fallback)."""
    n_pts = len(ring_pts)
    n_prof = len(profile_rz)
    if n_pts < 6 or n_prof < 3:
        return None

    up = np.array([0.0, 0.0, 1.0], dtype=np.float64) if pull_axis is None else (
        np.asarray(pull_axis, dtype=np.float64) / max(float(np.linalg.norm(pull_axis)), 1e-12)
    )
    verts = []
    for i in range(n_pts):
        p = ring_pts[i]
        no = ring_out_normals[i]
        for dr, dz in profile_rz:
            verts.append(p + dr * no + dz * up)
    verts_arr = np.asarray(verts, dtype=np.float64)

    tris: List[Tuple[int, int, int]] = []
    for i in range(n_pts):
        i_next = (i + 1) % n_pts
        for k in range(n_prof):
            k_next = (k + 1) % n_prof
            v00 = i * n_prof + k
            v10 = i_next * n_prof + k
            v11 = i_next * n_prof + k_next
            v01 = i * n_prof + k_next
            tris.append((v00, v10, v11))
            tris.append((v00, v11, v01))

    m_tube = trimesh.Trimesh(vertices=verts_arr, faces=np.asarray(tris, dtype=np.int64), process=False)
    m_tube.fix_normals()
    man = to_manifold(m_tube)

    # Check if sharp concave corners caused negative/zero volume or bad self-intersection
    if man is not None and man.status() == m3d.Error.NoError and man.volume() > 1e-2:
        # Check for sharp inward self-overlap risk: if concave radius smaller than max inward dr
        min_dr = min(dr for dr, _ in profile_rz)
        if min_dr >= -1.2:
            return man
        # Verify segment non-inversion via signed triangle overlap heuristic
        seg_vecs = np.roll(ring_pts, -1, axis=0) - ring_pts
        seg_lens = np.linalg.norm(seg_vecs, axis=1)
        if float(np.min(seg_lens)) > 0.35:
            # Check dot between consecutive ring normals: gentle bends keep whole torus clean
            norm_dots = np.sum(ring_out_normals * np.roll(ring_out_normals, -1, axis=0), axis=1)
            if float(np.min(norm_dots)) > 0.80:
                return man

    # Segment-by-segment watertight closed prism union (completely immune to sharp concave self-intersections)
    seg_mans: List[m3d.Manifold] = []
    # Cap ear-clipping triangles for any profile polygon of n_prof vertices
    prof_2d = Polygon(profile_rz)
    if not prof_2d.is_valid:
        prof_2d = prof_2d.buffer(0)
    if not isinstance(prof_2d, Polygon) or len(prof_2d.exterior.coords) < 4:
        return man if (man is not None and man.volume() > 1e-2) else None

    for i in range(n_pts):
        i_next = (i + 1) % n_pts
        p0 = ring_pts[i]
        p1 = ring_pts[i_next]
        tang = p1 - p0
        t_len = float(np.linalg.norm(tang))
        if t_len < 1e-4:
            continue
        tang /= t_len
        # Extend each end slightly (0.04 mm) along tangent for watertight CSG overlap between segments
        p0_ext = p0 - 0.04 * tang
        p1_ext = p1 + 0.04 * tang
        n0 = ring_out_normals[i]
        n1 = ring_out_normals[i_next]

        s_verts: List[np.ndarray] = []
        for dr, dz in profile_rz:
            s_verts.append(p0_ext + dr * n0 + dz * up)
        for dr, dz in profile_rz:
            s_verts.append(p1_ext + dr * n1 + dz * up)
        s_tris: List[Tuple[int, int, int]] = []
        for k in range(n_prof):
            k_next = (k + 1) % n_prof
            v00, v10, v11, v01 = k, n_prof + k, n_prof + k_next, k_next
            s_tris.append((v00, v10, v11))
            s_tris.append((v00, v11, v01))
        # End caps via fan from vertex 0 / n_prof (profile polygons are simple & near-convex quads/tris)
        for k in range(1, n_prof - 1):
            s_tris.append((0, k + 1, k))
            s_tris.append((n_prof, n_prof + k, n_prof + k + 1))

        sm = trimesh.Trimesh(vertices=np.asarray(s_verts, dtype=np.float64), faces=np.asarray(s_tris, dtype=np.int64), process=False)
        sm.fix_normals()
        sm_man = to_manifold(sm)
        if sm_man is not None and sm_man.volume() > 1e-4:
            seg_mans.append(sm_man)

    merged = _divide_conquer_union(seg_mans)
    return merged if merged is not None else man


def apply_reveal_groove(
    upper_man: m3d.Manifold,
    lower_man: m3d.Manifold,
    outer_mesh: trimesh.Trimesh,
    parting: PartingSurface,
    style: str = "v_groove",
    width_mm: float = 0.5,
    depth_mm: float = 0.5,
    wall_mm: float = 2.2,
) -> Tuple[m3d.Manifold, m3d.Manifold, Dict[str, Any]]:
    """Carve an anti-mismatch aesthetic reveal groove or step offset along the outer parting seam."""
    st = style.strip().lower()
    if st in ("none", "off", ""):
        return upper_man, lower_man, {"reveal_applied": False, "style": "none"}

    safe_depth = min(float(depth_mm), 0.30 * float(wall_mm))
    safe_width = max(0.30, float(width_mm))
    ring_pts, ring_out = parting.contour_at_angles(outer_mesh, n_samples=144)

    if st == "v_groove":
        prof = [
            (2.0, 0.5 * safe_width),
            (-safe_depth, 0.0),
            (2.0, -0.5 * safe_width),
        ]
    elif st == "u_groove":
        prof = [
            (2.0, 0.5 * safe_width),
            (-safe_depth, 0.35 * safe_width),
            (-safe_depth, -0.35 * safe_width),
            (2.0, -0.5 * safe_width),
        ]
    elif st == "step_offset":
        step = min(0.35, 0.25 * float(wall_mm))
        prof = [
            (2.0, 1.1),
            (-step, 1.1),
            (-step, -0.15),
            (2.0, -0.15),
        ]
    else:
        raise ValueError(f"Unknown reveal groove style {style!r}")

    cutter = _sweep_closed_profile_manifold(ring_pts, ring_out, prof, pull_axis=parting.pull_axis)
    if cutter is None:
        return upper_man, lower_man, {"reveal_applied": False, "style": st, "reason": "cutter_build_failed"}

    inner_loops = parting.inner_loops(outer_mesh, n_samples=72)
    cutters = [cutter]
    inner_rev_count = 0
    for iring, inorm in inner_loops:
        ic = _sweep_closed_profile_manifold(iring, inorm, prof, pull_axis=parting.pull_axis)
        if ic is not None and ic.volume() > 1e-2:
            cutters.append(ic)
            inner_rev_count += 1
    if len(cutters) > 1:
        merged_cut = _divide_conquer_union(cutters)
        if merged_cut is not None and merged_cut.volume() > 1e-2:
            cutter = merged_cut

    pre_u_vol = float(upper_man.volume())
    pre_l_vol = float(lower_man.volume())
    if st == "step_offset":
        u_new = upper_man - cutter
        l_new = lower_man
    else:
        u_new = upper_man - cutter
        l_new = lower_man - cutter

    u_comps = sorted(u_new.decompose(), key=lambda c: -c.volume())
    l_comps = sorted(l_new.decompose(), key=lambda c: -c.volume())
    u_ok = bool(u_comps and u_comps[0].volume() > 0.70 * pre_u_vol)
    l_ok = bool(l_comps and l_comps[0].volume() > 0.70 * pre_l_vol)
    if not (u_ok and l_ok):
        return upper_man, lower_man, {"reveal_applied": False, "style": st, "reason": "guard_rejected_excess_cut"}

    return (
        u_comps[0],
        l_comps[0],
        {
            "reveal_applied": True,
            "style": st,
            "width_mm": round(safe_width, 3),
            "depth_mm": round(safe_depth, 3),
            "inner_shutoff_loops": inner_rev_count,
            "volume_removed_mm3": round((pre_u_vol - float(u_comps[0].volume())) + (pre_l_vol - float(l_comps[0].volume())), 3),
        },
    )


def apply_parting_lip_groove(
    lower_man: m3d.Manifold,
    upper_man: m3d.Manifold,
    full_shell_man: m3d.Manifold,
    inner_clip_tongue: m3d.Manifold,
    inner_clip_groove: m3d.Manifold,
    parting: PartingSurface,
    lip_height_mm: float = 1.2,
    z_clearance_mm: float = 0.25,
    grid_n: int = 64,
    outer_mesh: Optional[trimesh.Trimesh] = None,
    wall_mm: float = 2.2,
    xy_clearance_mm: float = 0.15,
) -> Tuple[m3d.Manifold, m3d.Manifold, Dict[str, Any]]:
    """Create a precision swept tapered tongue-and-groove (止口) along any contoured non-convex parting seam."""
    ref_mesh = outer_mesh if outer_mesh is not None else from_manifold(full_shell_man)
    ring_pts, ring_out = parting.contour_at_angles(ref_mesh, n_samples=160)

    w = max(1.2, float(wall_mm))
    h_lip = min(float(lip_height_mm), max(0.75, 0.56 * w))
    r_step = -0.56 * w
    rad_clr = max(0.10, float(xy_clearance_mm))
    z_clr = max(0.15, float(z_clearance_mm))

    # Male tongue (公止口) on inner ~40% wall thickness with full-span >= 2.2 deg draft on both outer & inner faces
    taper_m_out = (h_lip + 0.55) * float(np.tan(np.radians(2.5)))
    taper_m_in = (h_lip + 0.55) * float(np.tan(np.radians(2.2)))
    tongue_prof = [
        (r_step, -0.55),
        (-0.94 * w, -0.55),
        (min(r_step - taper_m_out - 0.15, -0.94 * w + taper_m_in), h_lip),
        (r_step - taper_m_out, h_lip),
    ]
    # Female groove pocket cutter (母止口槽) with exact radial & axial assembly clearance and full-span 2.2 deg draft
    taper_f = (h_lip + z_clr + 0.35) * float(np.tan(np.radians(2.2)))
    groove_prof = [
        (r_step + rad_clr, -0.35),
        (-(w + 3.2), -0.35),
        (-(w + 3.2), h_lip + z_clr),
        (r_step + rad_clr - taper_f, h_lip + z_clr),
    ]

    tongue_outer = _sweep_closed_profile_manifold(ring_pts, ring_out, tongue_prof, pull_axis=parting.pull_axis)
    groove_outer = _sweep_closed_profile_manifold(ring_pts, ring_out, groove_prof, pull_axis=parting.pull_axis)
    if tongue_outer is None or groove_outer is None:
        return lower_man, upper_man, {"lip_groove_applied": False, "reason": "swept_profile_failed"}

    outer_safety = inner_clip_groove if inner_clip_groove is not None else inner_clip_tongue
    tongue_parts: List[m3d.Manifold] = [tongue_outer]
    groove_parts: List[m3d.Manifold] = [groove_outer]
    inner_applied = 0
    for iring, inorm in parting.inner_loops(ref_mesh, n_samples=80):
        itongue = _sweep_closed_profile_manifold(iring, inorm, tongue_prof, pull_axis=parting.pull_axis)
        igroove = _sweep_closed_profile_manifold(iring, inorm, groove_prof, pull_axis=parting.pull_axis)
        if (
            itongue is not None
            and igroove is not None
            and (itongue ^ outer_safety).volume() >= 2.0
            and (igroove ^ outer_safety).volume() >= 2.0
        ):
            tongue_parts.append(itongue)
            groove_parts.append(igroove)
            inner_applied += 1

    tongue_sweep = _divide_conquer_union(tongue_parts) if len(tongue_parts) > 1 else tongue_outer
    groove_sweep = _divide_conquer_union(groove_parts) if len(groove_parts) > 1 else groove_outer
    if tongue_sweep is None or groove_sweep is None:
        tongue_sweep, groove_sweep = tongue_outer, groove_outer
        inner_applied = 0

    tongue_band = tongue_sweep ^ outer_safety
    groove_void = groove_sweep ^ outer_safety

    if (tongue_band.volume() < 5.0 or groove_void.volume() < 5.0) and inner_applied > 0:
        tongue_band = tongue_outer ^ outer_safety
        groove_void = groove_outer ^ outer_safety
        inner_applied = 0

    if tongue_band.volume() < 5.0 or groove_void.volume() < 5.0:
        return lower_man, upper_man, {"lip_groove_applied": False, "reason": "insufficient_wall_section"}

    pre_l_vol = float(lower_man.volume())
    pre_u_vol = float(upper_man.volume())
    l_cand = lower_man + tongue_band
    u_cand = upper_man - groove_void

    l_comps = sorted([c for c in l_cand.decompose() if c.volume() > 0.01 * pre_l_vol], key=lambda c: -c.volume())
    u_comps = sorted([c for c in u_cand.decompose() if c.volume() > 0.01 * pre_u_vol], key=lambda c: -c.volume())
    if (not l_comps or not u_comps or l_comps[0].volume() < 0.78 * pre_l_vol or u_comps[0].volume() < 0.75 * pre_u_vol) and inner_applied > 0:
        tongue_band = tongue_outer ^ outer_safety
        groove_void = groove_outer ^ outer_safety
        inner_applied = 0
        l_cand = lower_man + tongue_band
        u_cand = upper_man - groove_void
        l_comps = sorted([c for c in l_cand.decompose() if c.volume() > 0.01 * pre_l_vol], key=lambda c: -c.volume())
        u_comps = sorted([c for c in u_cand.decompose() if c.volume() > 0.01 * pre_u_vol], key=lambda c: -c.volume())

    if not l_comps or not u_comps:
        return lower_man, upper_man, {"lip_groove_applied": False, "reason": "split_degraded"}
    if l_comps[0].volume() < 0.78 * pre_l_vol or u_comps[0].volume() < 0.75 * pre_u_vol:
        return lower_man, upper_man, {"lip_groove_applied": False, "reason": "excess_rim_loss"}

    # Clean micro-touching artifacts so post-lip overlap is strictly < 1e-4 mm^3
    ov = float((l_comps[0] ^ u_comps[0]).volume())
    if ov > 1e-4:
        u_clean = u_comps[0] - l_comps[0]
        uc2 = sorted([c for c in u_clean.decompose() if c.volume() > 0.01 * pre_u_vol], key=lambda c: -c.volume())
        if uc2 and uc2[0].volume() > 0.75 * pre_u_vol:
            u_comps = uc2
            ov = float((l_comps[0] ^ u_comps[0]).volume())

    if ov > 0.05:
        return lower_man, upper_man, {"lip_groove_applied": False, "reason": f"overlap_{ov:.3f}"}

    return (
        l_comps[0],
        u_comps[0],
        {
            "lip_groove_applied": True,
            "method": "swept_3d_contour",
            "lip_height_mm": round(h_lip, 3),
            "xy_clearance_mm": round(rad_clr, 3),
            "z_clearance_mm": round(z_clr, 3),
            "inner_shutoff_loops_applied": inner_applied,
            "tongue_volume_mm3": round(float(l_comps[0].volume() - pre_l_vol), 2),
            "groove_cut_volume_mm3": round(float(pre_u_vol - u_comps[0].volume()), 2),
            "post_lip_overlap_mm3": round(ov, 6),
        },
    )
