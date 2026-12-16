"""Stage 3: Vectorized hybrid feature-preserving mesh denoising & crease restoration.

Combines:
1. Vertex-star consistency guidance (Zhang et al. 2015 approximation) to isolate
   each triangle's guidance normal from cross-crease contamination.
2. Vectorized bilateral normal filtering (Zheng et al. 2011) over extended dual-graph
   neighborhoods (edge + vertex-sharing face pairs).
3. Damped Sun et al. (2007) vertex integration with fidelity anchoring and strict
   face-flip (fold-over) prevention.
4. Selective shrinkage-free Taubin pass (lambda=0.5, mu=-0.53) restricted to
   smooth organic regions away from sharp features.
"""

from __future__ import annotations

from typing import Any, Dict, List, Optional, Tuple

import numpy as np
from scipy.sparse import csr_matrix
from scipy.spatial import cKDTree
import trimesh

from .config import OptimizationConfig
from .diagnostics import compute_normal_noise_index


def _compute_face_geometry(v: np.ndarray, f: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Compute centroids, unit face normals, and positive face areas (vectorized)."""
    p0 = v[f[:, 0]]
    p1 = v[f[:, 1]]
    p2 = v[f[:, 2]]
    centroids = (p0 + p1 + p2) / 3.0
    cross = np.cross(p1 - p0, p2 - p0)
    dbl_area = np.linalg.norm(cross, axis=1)
    areas = 0.5 * dbl_area
    normals = np.divide(cross, np.maximum(dbl_area[:, None], 1e-15))
    return centroids, normals, areas


def _build_dual_neighbors(f: np.ndarray, adj_pairs: np.ndarray, hops: int = 2) -> Tuple[np.ndarray, np.ndarray]:
    """Build directed k-hop (2 or 3) dual-graph neighbor pairs (src -> dst) cleanly via sparse graph powers."""
    n_f = len(f)
    if len(adj_pairs) == 0:
        idx = np.arange(n_f, dtype=np.int64)
        return idx, idx

    e_src = np.concatenate([adj_pairs[:, 0], adj_pairs[:, 1]])
    e_dst = np.concatenate([adj_pairs[:, 1], adj_pairs[:, 0]])
    data = np.ones(len(e_src), dtype=np.int8)
    G = csr_matrix((data, (e_src, e_dst)), shape=(n_f, n_f))
    G_pow = G + (G @ G)
    if hops >= 3:
        G_pow = G_pow + (G_pow @ G)
    G2 = G_pow.tocoo()
    mask = G2.row != G2.col
    self_idx = np.arange(n_f, dtype=np.int64)
    src = np.concatenate([G2.row[mask].astype(np.int64), self_idx])
    dst = np.concatenate([G2.col[mask].astype(np.int64), self_idx])
    return src, dst


def _compute_guidance_normals(
    v_count: int,
    f: np.ndarray,
    normals: np.ndarray,
    areas: np.ndarray,
) -> np.ndarray:
    """Compute Zhang et al. (2015) style minimum-variance vertex-star guidance normals.

    For each vertex, pools incident face normals (weighted by area) and measures local
    normal variance (1 - ||mean_n||). For each face, selects the incident vertex whose
    star has the lowest normal variance—preventing guidance normals from bleeding across
    sharp edges and actively sharpening slightly blurry bevels.
    """
    n_f = len(f)
    flat_v = f.ravel()  # (3F,)
    flat_f = np.repeat(np.arange(n_f, dtype=np.int64), 3)

    w_n = normals[flat_f] * areas[flat_f, None]
    sum_wn = np.zeros((v_count, 3), dtype=np.float64)
    sum_w = np.zeros(v_count, dtype=np.float64)
    np.add.at(sum_wn, flat_v, w_n)
    np.add.at(sum_w, flat_v, areas[flat_f])

    norm_len = np.linalg.norm(sum_wn, axis=1)
    # Variance proxy: 0 = completely flat star, larger = spans crease
    coherence = np.divide(norm_len, np.maximum(sum_w, 1e-15))
    v_normals = np.divide(sum_wn, np.maximum(norm_len[:, None], 1e-15))

    # For each face, pick incident vertex with maximum coherence (lowest variance)
    face_v_coh = coherence[f]  # (F, 3)
    best_local = np.argmax(face_v_coh, axis=1)
    best_v = f[np.arange(n_f), best_local]
    guidance = v_normals[best_v]
    g_len = np.linalg.norm(guidance, axis=1, keepdims=True)
    return np.divide(guidance, np.maximum(g_len, 1e-15))


def _compute_vertex_normals(v_count: int, f: np.ndarray, normals: np.ndarray, areas: np.ndarray) -> np.ndarray:
    """Compute area-weighted unit vertex normals."""
    flat_v = f.ravel()
    flat_f = np.repeat(np.arange(len(f), dtype=np.int64), 3)
    acc = np.zeros((v_count, 3), dtype=np.float64)
    np.add.at(acc, flat_v, normals[flat_f] * areas[flat_f, None])
    nlen = np.linalg.norm(acc, axis=1, keepdims=True)
    return np.divide(acc, np.maximum(nlen, 1e-15))


def _compute_fading_ridge_protection(
    v_count: int,
    f: np.ndarray,
    adj: np.ndarray,
    normals: np.ndarray,
    areas: np.ndarray,
    crease_angle_deg: float,
) -> np.ndarray:
    """Detect coherent fading character ridges/valleys via vertex-star normal covariance anisotropy."""
    if v_count == 0 or len(f) == 0 or len(adj) == 0:
        return np.zeros(v_count, dtype=np.float64)

    flat_v = f.ravel()
    flat_f = np.repeat(np.arange(len(f), dtype=np.int64), 3)
    w_outer = areas[:, None, None] * (normals[:, :, None] * normals[:, None, :])
    cov_v = np.zeros((v_count, 3, 3), dtype=np.float64)
    w_sum = np.zeros(v_count, dtype=np.float64)
    np.add.at(cov_v, flat_v, w_outer[flat_f])
    np.add.at(w_sum, flat_v, areas[flat_f])
    cov_v /= np.maximum(w_sum[:, None, None], 1e-15)

    eigvals = np.linalg.eigvalsh(cov_v)  # ascending l0 <= l1 <= l2
    l0 = np.maximum(eigvals[:, 0], 0.0)
    l1 = np.maximum(eigvals[:, 1], 0.0)
    aniso = (l1 - l0) / np.maximum(l1 + l0, 1e-6)
    curv = np.sqrt(l1)
    raw_score = np.clip((aniso - 0.50) / 0.35, 0.0, 1.0) * np.clip((curv - 0.045) / 0.14, 0.0, 1.0)

    # Seed only coherent ridge/valley chains and propagate through anisotropic neighborhood rings
    dots = np.clip(np.einsum("ij,ij->i", normals[adj[:, 0]], normals[adj[:, 1]]), -1.0, 1.0)
    ang = np.degrees(np.arccos(dots))
    seed_mask = ang >= max(9.0, 0.35 * float(crease_angle_deg))
    seed_v = np.zeros(v_count, dtype=bool)
    if np.any(seed_mask):
        f0 = f[adj[seed_mask, 0]]
        f1 = f[adj[seed_mask, 1]]
        for col in range(3):
            vc = f0[:, col]
            in_f1 = (vc[:, None] == f1).any(axis=1)
            seed_v[vc[in_f1]] = True
    seed_v &= (aniso >= 0.48) & (curv >= 0.04)

    chain = seed_v.copy()
    if np.any(chain):
        for _ in range(3):
            tri_hit = chain[f].any(axis=1)
            grow = np.zeros(v_count, dtype=bool)
            grow[f[tri_hit].ravel()] = True
            chain |= grow & (aniso >= 0.45)

    return np.where(chain, raw_score, 0.0)


def _compute_organic_vertex_weights(
    v_count: int,
    f: np.ndarray,
    adj: np.ndarray,
    normals: np.ndarray,
    crease_angle_deg: float,
    mode: str,
    areas: Optional[np.ndarray] = None,
    preserve_fading_ridges: bool = True,
) -> Tuple[np.ndarray, np.ndarray]:
    """Compute per-vertex Taubin weights in [0, 1] and fading-ridge protection mask."""
    if mode == "hard-surface":
        zeros = np.zeros(v_count, dtype=np.float64)
        return zeros, zeros

    # Mark vertices on or within 1 ring of detected sharp creases as weight=0
    crease_v = np.zeros(v_count, dtype=bool)
    if len(adj) > 0:
        dots = np.clip(np.einsum("ij,ij->i", normals[adj[:, 0]], normals[adj[:, 1]]), -1.0, 1.0)
        ang = np.degrees(np.arccos(dots))
        sharp = ang >= crease_angle_deg
        if np.any(sharp):
            # Find shared vertices of sharp adjacent face pairs
            f0 = f[adj[sharp, 0]]
            f1 = f[adj[sharp, 1]]
            for col in range(3):
                v_cand = f0[:, col]
                in_f1 = (v_cand[:, None] == f1).any(axis=1)
                crease_v[v_cand[in_f1]] = True

            # Dilate crease mask by 1 ring so crease transition stays crisp
            dilated = crease_v.copy()
            face_has_crease = crease_v[f].any(axis=1)
            dilated[f[face_has_crease].ravel()] = True
            crease_v = dilated

    # Estimate normal variation per vertex to identify broad curved organic regions vs sharp corners
    flat_v = f.ravel()
    flat_f = np.repeat(np.arange(len(f), dtype=np.int64), 3)
    vn_sum = np.zeros((v_count, 3), dtype=np.float64)
    np.add.at(vn_sum, flat_v, normals[flat_f])
    deg = np.bincount(flat_v, minlength=v_count).astype(np.float64)
    coh = np.linalg.norm(vn_sum, axis=1) / np.maximum(deg, 1.0)

    # Organic regions have smooth local stars (coh >= 0.85) and are away from creases
    w = np.clip((coh - 0.82) / 0.14, 0.0, 1.0)
    if mode == "organic":
        w = np.maximum(w, 0.75)

    ridge_prot = np.zeros(v_count, dtype=np.float64)
    if preserve_fading_ridges and areas is not None:
        ridge_prot = _compute_fading_ridge_protection(v_count, f, adj, normals, areas, crease_angle_deg)
        w = w * (1.0 - 0.88 * ridge_prot)

    w[crease_v] = 0.0
    return w, ridge_prot


def _taubin_selective(
    v: np.ndarray,
    edges: np.ndarray,
    weights: np.ndarray,
    iters: int,
    lam: float = 0.5,
    mu: float = -0.53,
) -> np.ndarray:
    """Vectorized shrinkage-free Taubin smoothing weighted per vertex."""
    if iters <= 0 or len(edges) == 0 or float(np.max(weights)) <= 1e-6:
        return v
    cur = v.copy()
    n_v = len(cur)
    e0 = edges[:, 0]
    e1 = edges[:, 1]
    src = np.concatenate([e0, e1])
    dst = np.concatenate([e1, e0])

    deg = np.bincount(src, minlength=n_v).astype(np.float64)
    inv_deg = 1.0 / np.maximum(deg, 1.0)

    for _ in range(iters):
        for step in (lam, mu):
            nbr_sum = np.zeros_like(cur)
            np.add.at(nbr_sum, src, cur[dst])
            lap = nbr_sum * inv_deg[:, None] - cur
            cur = cur + (step * weights)[:, None] * lap
    return cur


def _bilateral_normal_step_chunked(
    centroids: np.ndarray,
    guidance: np.ndarray,
    n_filt: np.ndarray,
    areas: np.ndarray,
    src: np.ndarray,
    dst: np.ndarray,
    inv_2ss: float,
    inv_2sr: float,
    chunk_size: int = 2_000_000,
) -> np.ndarray:
    """Memory-bounded bilateral normal aggregation over edge pairs."""
    acc = np.zeros_like(n_filt)
    n_pairs = len(src)
    for start in range(0, n_pairs, chunk_size):
        end = min(n_pairs, start + chunk_size)
        s_sl = src[start:end]
        d_sl = dst[start:end]
        diff_c = centroids[s_sl] - centroids[d_sl]
        w_sp = areas[d_sl] * np.exp(-np.einsum("ij,ij->i", diff_c, diff_c) * inv_2ss)
        diff_n = guidance[s_sl] - n_filt[d_sl]
        w_rg = np.exp(-np.einsum("ij,ij->i", diff_n, diff_n) * inv_2sr)
        w = w_sp * w_rg
        np.add.at(acc, s_sl, w[:, None] * n_filt[d_sl])
    acc_len = np.linalg.norm(acc, axis=1, keepdims=True)
    return np.divide(acc, np.maximum(acc_len, 1e-15))


def denoise_hybrid(
    mesh: trimesh.Trimesh,
    config: OptimizationConfig,
    resolved_mode: str = "hybrid",
    source_profile: Optional[str] = None,
    vertex_mobility: Optional[np.ndarray] = None,
) -> Tuple[trimesh.Trimesh, Dict[str, Any]]:
    """Apply hybrid feature-preserving normal filtering, position integration, and organic Taubin pass."""
    v0 = np.asarray(mesh.vertices, dtype=np.float64).copy()
    f = np.asarray(mesh.faces, dtype=np.int64)
    if len(f) == 0:
        return mesh.copy(), {"nni_deg_rms_before": 0.0, "nni_deg_rms_after": 0.0, "seam_locked_vertices": 0}

    mob: Optional[np.ndarray] = None
    if vertex_mobility is not None:
        m_arr = np.asarray(vertex_mobility, dtype=np.float64).ravel()
        if len(m_arr) == len(v0):
            mob = np.clip(m_arr, 0.0, 1.0)

    nni_before = compute_normal_noise_index(mesh, crease_angle_deg=config.crease_angle_deg)
    adj = np.asarray(mesh.face_adjacency, dtype=np.int64)

    # Mean edge length determines spatial Gaussian scale; 120k-320k dense meshes use 3-hop neighborhood,
    # while >320k H3.5 auto-capped meshes stay on 2-hop to prevent O(16M+) dual-graph expansion.
    edges = np.asarray(mesh.edges_unique, dtype=np.int64)
    edge_lens = np.linalg.norm(v0[edges[:, 1]] - v0[edges[:, 0]], axis=1) if len(edges) else np.array([1.0])
    l_mean = float(np.mean(edge_lens))
    diag = max(float(np.linalg.norm(np.ptp(v0, axis=0))), 1e-6)
    p2_guard = source_profile == "tripo_p2_quad"
    hops = 3 if (not p2_guard and 120000 <= len(f) <= 320000 and l_mean < 0.0022 * diag) else 2
    src, dst = _build_dual_neighbors(f, adj, hops=hops)
    density_boost = float(np.clip((0.0035 * diag) / max(l_mean, 1e-9), 1.0, 2.5))
    sigma_s = max(config.sigma_s_ratio * l_mean, 0.0030 * diag, 1e-9)

    sigma_r = float(config.sigma_r)
    normal_iters = int(np.clip(round(config.normal_iters * (0.85 + 0.50 * (density_boost - 1.0))), config.normal_iters, 24))
    pos_iters = int(config.pos_iters)
    taubin_iters = int(config.organic_taubin_iters)
    fid_w = float(config.fidelity_weight)

    if resolved_mode == "hard-surface":
        sigma_r = min(sigma_r, 0.28)
        taubin_iters = 0
    elif resolved_mode == "organic":
        sigma_r = max(sigma_r, 0.45)
        if taubin_iters > 0:
            taubin_iters = int(np.clip(round(taubin_iters * density_boost), taubin_iters, 32))
    else:
        if taubin_iters > 0:
            taubin_iters = int(np.clip(round(taubin_iters * (0.75 + 0.40 * (density_boost - 1.0))), taubin_iters, 24))

    if p2_guard:
        normal_iters = min(normal_iters, 4)
        pos_iters = min(pos_iters, 8)
        taubin_iters = 0
        fid_w = max(fid_w, 0.08)

    centroids, normals, areas = _compute_face_geometry(v0, f)
    orig_normals = normals.copy()

    # Optional dual-band micro-detail extraction before filtering (high-frequency relief scalar)
    micro_strength = float(np.clip(getattr(config, "micro_detail_strength", 0.0), 0.0, 1.0))
    hf_scalar: Optional[np.ndarray] = None
    if micro_strength > 1e-6 and len(edges) > 0:
        vn0 = _compute_vertex_normals(len(v0), f, normals, areas)
        v_umb = _taubin_selective(v0, edges, np.ones(len(v0), dtype=np.float64), iters=2, lam=0.45, mu=0.0)
        hf_raw = np.einsum("ij,ij->i", v0 - v_umb, vn0)
        p99_lim = max(float(np.percentile(np.abs(hf_raw), 99)), 1e-6)
        hf_scalar = np.clip(hf_raw, -p99_lim, p99_lim)

    # 1. Guided + Bilateral Normal Filtering (vectorized or chunked when >4M pairs)
    n_filt = normals.copy()
    inv_2ss = 1.0 / (2.0 * sigma_s * sigma_s)
    inv_2sr = 1.0 / (2.0 * sigma_r * sigma_r)
    use_chunked = len(src) > 4_000_000

    if not use_chunked:
        diff_c = centroids[src] - centroids[dst]
        w_spatial = areas[dst] * np.exp(-np.einsum("ij,ij->i", diff_c, diff_c) * inv_2ss)
        for _ in range(normal_iters):
            guidance = _compute_guidance_normals(len(v0), f, n_filt, areas)
            diff_n = guidance[src] - n_filt[dst]
            w_range = np.exp(-np.einsum("ij,ij->i", diff_n, diff_n) * inv_2sr)
            w = w_spatial * w_range

            acc = np.zeros_like(n_filt)
            np.add.at(acc, src, w[:, None] * n_filt[dst])
            acc_len = np.linalg.norm(acc, axis=1, keepdims=True)
            n_filt = np.divide(acc, np.maximum(acc_len, 1e-15))
    else:
        for _ in range(normal_iters):
            guidance = _compute_guidance_normals(len(v0), f, n_filt, areas)
            n_filt = _bilateral_normal_step_chunked(
                centroids, guidance, n_filt, areas, src, dst, inv_2ss, inv_2sr
            )

    # 2. Vectorized Vertex Position Update (Sun et al. 2007 with fidelity & fold-over guard)
    v = v0.copy()
    flat_v = f.ravel()
    flat_f = np.repeat(np.arange(len(f), dtype=np.int64), 3)
    v_area_sum = np.zeros(len(v), dtype=np.float64)
    np.add.at(v_area_sum, flat_v, areas[flat_f])
    v_area_sum = np.maximum(v_area_sum, 1e-15)

    alpha = 0.65
    fold_reverts = 0

    for _ in range(pos_iters):
        c_cur, _, _ = _compute_face_geometry(v, f)
        # Signed distance from each corner vertex to face plane through centroid
        c_rep = c_cur[flat_f]
        n_rep = n_filt[flat_f]
        a_rep = areas[flat_f]
        proj_dist = np.einsum("ij,ij->i", n_rep, c_rep - v[flat_v])
        disp = a_rep[:, None] * proj_dist[:, None] * n_rep

        v_disp = np.zeros_like(v)
        np.add.at(v_disp, flat_v, disp)
        v_step = v_disp / v_area_sum[:, None] + fid_w * (v0 - v)
        if mob is not None:
            v_step = v_step * mob[:, None]
        v_cand = v + alpha * v_step

        # Fold-over guard: verify no face flips relative to original normal
        _, n_cand, a_cand = _compute_face_geometry(v_cand, f)
        bad_faces = (np.einsum("ij,ij->i", n_cand, orig_normals) < 0.05) | (a_cand <= 1e-14)
        if np.any(bad_faces):
            bad_verts = np.unique(f[bad_faces].ravel())
            v_cand[bad_verts] = v[bad_verts]
            fold_reverts += int(len(bad_verts))
        v = v_cand

    # 3. Selective Organic Taubin Smoothing (shrinkage-free ripple removal on smooth A-surfaces)
    ridge_prot = np.zeros(len(v), dtype=np.float64)
    preserve_ridges = bool(getattr(config, "preserve_fading_ridges", True))
    if taubin_iters > 0:
        _, n_post, a_post = _compute_face_geometry(v, f)
        org_w, ridge_prot = _compute_organic_vertex_weights(
            len(v),
            f,
            adj,
            n_post,
            crease_angle_deg=config.crease_angle_deg,
            mode=resolved_mode,
            areas=a_post,
            preserve_fading_ridges=preserve_ridges,
        )
        if mob is not None:
            org_w = org_w * mob
        v_taubin = _taubin_selective(v, edges, org_w, iters=taubin_iters)
        _, n_t, a_t = _compute_face_geometry(v_taubin, f)
        bad_faces = (np.einsum("ij,ij->i", n_t, orig_normals) < 0.05) | (a_t <= 1e-14)
        if np.any(bad_faces):
            bad_verts = np.unique(f[bad_faces].ravel())
            v_taubin[bad_verts] = v[bad_verts]
        v = v_taubin

    # Guard against cross-strut NNI degradation on thin high-genus geometry before micro-detail re-injection
    nni_mid = compute_normal_noise_index(
        trimesh.Trimesh(vertices=v, faces=f, process=False),
        crease_angle_deg=config.crease_angle_deg,
    )
    if nni_mid["nni_deg_rms"] > nni_before["nni_deg_rms"] * 0.995 and len(edges) > 0:
        _, n_orig_w, a_orig_w = _compute_face_geometry(v0, f)
        fb_iters = max(6, min(max(taubin_iters, 6), 14))
        org_w_fb, rp_fb = _compute_organic_vertex_weights(
            len(v0),
            f,
            adj,
            n_orig_w,
            crease_angle_deg=config.crease_angle_deg,
            mode=resolved_mode,
            areas=a_orig_w,
            preserve_fading_ridges=preserve_ridges,
        )
        if resolved_mode == "hard-surface":
            org_w_fb = np.full(len(v0), 0.35, dtype=np.float64)
        if mob is not None:
            org_w_fb = org_w_fb * mob
        v_fb = _taubin_selective(v0, edges, org_w_fb, iters=fb_iters, lam=0.45, mu=-0.47)
        _, n_fb, a_fb = _compute_face_geometry(v_fb, f)
        bad_fb = (np.einsum("ij,ij->i", n_fb, orig_normals) < 0.05) | (a_fb <= 1e-14)
        if np.any(bad_fb):
            v_fb[np.unique(f[bad_fb].ravel())] = v0[np.unique(f[bad_fb].ravel())]
        nni_fb = compute_normal_noise_index(
            trimesh.Trimesh(vertices=v_fb, faces=f, process=False),
            crease_angle_deg=config.crease_angle_deg,
        )
        if nni_fb["nni_deg_rms"] < nni_mid["nni_deg_rms"]:
            v = v_fb
            ridge_prot = rp_fb
            nni_mid = nni_fb

    # 4. Dual-band high-frequency micro-detail re-injection with strict NNI non-degradation gate
    if hf_scalar is not None and micro_strength > 1e-6:
        _, n_sm, a_sm = _compute_face_geometry(v, f)
        vn_sm = _compute_vertex_normals(len(v), f, n_sm, a_sm)
        eff_mob = mob if mob is not None else np.ones(len(v), dtype=np.float64)
        for scale_try in (1.0, 0.25):
            v_det = v + (scale_try * micro_strength * eff_mob * hf_scalar)[:, None] * vn_sm
            _, n_det, a_det = _compute_face_geometry(v_det, f)
            bad_d = (np.einsum("ij,ij->i", n_det, orig_normals) < 0.05) | (a_det <= 1e-14)
            if np.any(bad_d):
                bad_vd = np.unique(f[bad_d].ravel())
                v_det[bad_vd] = v[bad_vd]
            nni_det = compute_normal_noise_index(
                trimesh.Trimesh(vertices=v_det, faces=f, process=False),
                crease_angle_deg=config.crease_angle_deg,
            )
            if nni_det["nni_deg_rms"] <= min(nni_before["nni_deg_rms"] * 0.96, nni_before["nni_deg_rms"]) or (
                scale_try < 0.5 and nni_det["nni_deg_rms"] <= nni_before["nni_deg_rms"]
            ):
                v = v_det
                break

    out = trimesh.Trimesh(vertices=v, faces=f, process=False)
    out.fix_normals()
    nni_after = compute_normal_noise_index(out, crease_angle_deg=config.crease_angle_deg)

    disp_mm = np.linalg.norm(v - v0, axis=1)
    nni_b = max(nni_before["nni_deg_rms"], 1e-9)
    reduction_pct = float(100.0 * (nni_before["nni_deg_rms"] - nni_after["nni_deg_rms"]) / nni_b)

    meta = {
        "resolved_mode": resolved_mode,
        "sigma_s_mm": float(sigma_s),
        "sigma_r": float(sigma_r),
        "nni_deg_rms_before": float(nni_before["nni_deg_rms"]),
        "nni_deg_rms_after": float(nni_after["nni_deg_rms"]),
        "nni_deg_p90_before": float(nni_before["nni_deg_p90"]),
        "nni_deg_p90_after": float(nni_after["nni_deg_p90"]),
        "nni_reduction_pct": reduction_pct,
        "n_crease_edges_before": int(nni_before["n_crease_edges"]),
        "n_crease_edges_after": int(nni_after["n_crease_edges"]),
        "mean_vertex_disp_mm": float(np.mean(disp_mm)),
        "max_vertex_disp_mm": float(np.max(disp_mm)),
        "fold_guard_reverts": fold_reverts,
        "hops_used": int(hops),
        "p2_lowpoly_guard": bool(p2_guard),
        "chunked_bilateral": bool(use_chunked),
        "seam_locked_vertices": int(np.sum(mob <= 1e-6)) if mob is not None else 0,
        "fading_ridge_protected_vertices": int(np.sum(ridge_prot > 0.20)),
        "micro_detail_strength": micro_strength,
    }
    return out, meta


def denoise_parts_seam_locked(
    parts: List[Tuple[str, trimesh.Trimesh]],
    config: OptimizationConfig,
    resolved_mode: str = "hybrid",
    source_profile: Optional[str] = None,
    seam_radius_mm: Optional[float] = None,
) -> Tuple[List[Tuple[str, trimesh.Trimesh]], Dict[str, Any]]:
    """Co-denoise multi-part assemblies while zero-mobility locking mating seam boundary vertices."""
    if not parts:
        return [], {"parts_count": 0, "seam_locked_vertices_total": 0}
    if len(parts) == 1:
        name0, m0 = parts[0]
        d0, m0_meta = denoise_hybrid(m0, config, resolved_mode=resolved_mode, source_profile=source_profile)
        return [(name0, d0)], {
            "parts_count": 1,
            "seam_locked_vertices_total": 0,
            "mean_nni_reduction_pct": float(m0_meta.get("nni_reduction_pct", 0.0)),
        }

    bmins = np.array([m.bounds[0] for _, m in parts], dtype=np.float64)
    bmaxs = np.array([m.bounds[1] for _, m in parts], dtype=np.float64)
    all_min = np.min(bmins, axis=0)
    all_max = np.max(bmaxs, axis=0)
    diag = max(float(np.linalg.norm(all_max - all_min)), 1e-6)

    r_lock = float(seam_radius_mm) if seam_radius_mm is not None else float(np.clip(0.012 * diag, 0.8, 3.0))
    r_blend = max(r_lock + 1.0, 2.5 * r_lock)
    trees: List[Optional[cKDTree]] = []
    for _, m in parts:
        mv = np.asarray(m.vertices, dtype=np.float64)
        if len(mv) == 0 or len(m.faces) == 0:
            trees.append(None)
            continue
        try:
            n_samp = min(6000, max(1200, len(m.faces) * 4))
            ms, _ = trimesh.sample.sample_surface(m, n_samp, seed=7)
            pts_tree = np.vstack([mv, np.asarray(ms, dtype=np.float64)])
        except Exception:
            pts_tree = mv
        trees.append(cKDTree(pts_tree))

    denoised_parts: List[Tuple[str, trimesh.Trimesh]] = []
    total_locked = 0
    red_pcts: List[float] = []
    for i, (pname, pm) in enumerate(parts):
        verts_i = np.asarray(pm.vertices, dtype=np.float64)
        if len(verts_i) == 0:
            denoised_parts.append((pname, pm.copy()))
            continue
        if len(pm.faces) < 120:
            denoised_parts.append((pname, pm.copy()))
            total_locked += len(verts_i)
            red_pcts.append(0.0)
            continue
        d_min = np.full(len(verts_i), np.inf, dtype=np.float64)
        for j in range(len(parts)):
            if j == i or trees[j] is None:
                continue
            if np.any(bmins[j] - r_blend > bmaxs[i]) or np.any(bmaxs[j] + r_blend < bmins[i]):
                continue
            dj, _ = trees[j].query(verts_i, distance_upper_bound=r_blend + 1e-6)
            d_min = np.minimum(d_min, dj)

        mob = np.clip((d_min - r_lock) / max(r_blend - r_lock, 1e-6), 0.0, 1.0)
        p_out, p_meta = denoise_hybrid(
            pm,
            config,
            resolved_mode=resolved_mode,
            source_profile=source_profile,
            vertex_mobility=mob,
        )
        denoised_parts.append((pname, p_out))
        total_locked += int(p_meta.get("seam_locked_vertices", 0))
        red_pcts.append(float(p_meta.get("nni_reduction_pct", 0.0)))

    return denoised_parts, {
        "parts_count": len(parts),
        "seam_lock_radius_mm": round(r_lock, 3),
        "seam_blend_radius_mm": round(r_blend, 3),
        "seam_locked_vertices_total": int(total_locked),
        "mean_nni_reduction_pct": round(float(np.mean(red_pcts)) if red_pcts else 0.0, 2),
    }
