"""Stage 5E: 2K Soft-Touch TPE/TPU Overmolding Grip Synthesis for organic & ergonomic housings."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Tuple

import manifold3d as m3d
import numpy as np
from scipy.ndimage import distance_transform_edt, gaussian_filter
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree
import trimesh

from .injection_dfm import SDFVolumeCache, build_inner_clip_manifold
from .parting_line import PartingSurface
from .preprocess import from_manifold, to_manifold, vtk_isosurface


@dataclass(frozen=True)
class ElastomerMaterial:
    """Injection-overmolding elastomer specification (2K two-shot tooling)."""

    name: str
    display_name: str
    shore_hardness: str
    density_g_cm3: float
    min_depth_mm: float
    default_depth_mm: float
    chemical_bond_substrates: Tuple[str, ...]


OVERMOLD_ELASTOMERS: Dict[str, ElastomerMaterial] = {
    "TPE_65A": ElastomerMaterial(
        name="TPE_65A",
        display_name="TPE-S 65 Shore A (Soft-Touch Grip)",
        shore_hardness="65A",
        density_g_cm3=1.14,
        min_depth_mm=0.60,
        default_depth_mm=0.90,
        chemical_bond_substrates=("ABS", "PC_ABS", "PP", "PA66_GF30"),
    ),
    "TPU_85A": ElastomerMaterial(
        name="TPU_85A",
        display_name="TPU 85 Shore A (High-Wear Bumper)",
        shore_hardness="85A",
        density_g_cm3=1.19,
        min_depth_mm=0.70,
        default_depth_mm=1.00,
        chemical_bond_substrates=("PC", "PC_ABS", "ABS", "PA66_GF30"),
    ),
    "TPV_70A": ElastomerMaterial(
        name="TPV_70A",
        display_name="TPV 70 Shore A (Weather/Chemical Seal)",
        shore_hardness="70A",
        density_g_cm3=0.97,
        min_depth_mm=0.60,
        default_depth_mm=0.90,
        chemical_bond_substrates=("PP", "PA66_GF30"),
    ),
}


def get_overmold_elastomer(name: str = "TPE_65A") -> ElastomerMaterial:
    """Resolve elastomer material preset by case-insensitive key."""
    key = name.strip().upper().replace("-", "_")
    if key not in OVERMOLD_ELASTOMERS:
        raise ValueError(f"Unknown overmold elastomer '{name}'. Valid: {sorted(OVERMOLD_ELASTOMERS)}")
    return OVERMOLD_ELASTOMERS[key]


def _normal_to_euler_deg(normal_dir: np.ndarray) -> Tuple[float, float, float]:
    z_axis = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    n = normal_dir / max(float(np.linalg.norm(normal_dir)), 1e-12)
    d = float(np.clip(np.dot(z_axis, n), -1.0, 1.0))
    if d > 0.999999:
        return (0.0, 0.0, 0.0)
    if d < -0.999999:
        return (180.0, 0.0, 0.0)
    v = np.cross(z_axis, n)
    ang = float(np.arccos(d))
    K = np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]], dtype=np.float64)
    R = np.eye(3) + K + (K @ K) * ((1.0 - d) / max(float(np.dot(v, v)), 1e-15))
    M = np.eye(4)
    M[:3, :3] = R
    euler = trimesh.transformations.euler_from_matrix(M, "sxyz")
    return tuple(float(np.degrees(x)) for x in euler)


def _build_cluster_mask_manifold(
    cluster_pts: np.ndarray,
    pad_mm: float,
    pitch_mm: float,
) -> Optional[m3d.Manifold]:
    """Build a smooth closed 3D envelope around grip surface points without jagged triangle steps."""
    if len(cluster_pts) < 6:
        return None
    bmin = np.min(cluster_pts, axis=0) - (pad_mm + 2.0 * pitch_mm)
    bmax = np.max(cluster_pts, axis=0) + (pad_mm + 2.0 * pitch_mm)
    shape = np.ceil((bmax - bmin) / pitch_mm).astype(int) + 1
    if np.prod(shape) > 96**3:
        scale = float((np.prod(shape) / (76**3)) ** (1.0 / 3.0))
        pitch_mm *= scale
        shape = np.ceil((bmax - bmin) / pitch_mm).astype(int) + 1

    xs = bmin[0] + np.arange(shape[0], dtype=np.float64) * pitch_mm
    ys = bmin[1] + np.arange(shape[1], dtype=np.float64) * pitch_mm
    zs = bmin[2] + np.arange(shape[2], dtype=np.float64) * pitch_mm
    XX, YY, ZZ = np.meshgrid(xs, ys, zs, indexing="ij")
    pts_grid = np.column_stack([XX.ravel(), YY.ravel(), ZZ.ravel()])

    tree = cKDTree(cluster_pts)
    dists, _ = tree.query(pts_grid, k=1, distance_upper_bound=pad_mm + 2.0 * pitch_mm)
    occ = dists.reshape(shape) <= float(pad_mm)
    if not np.any(occ):
        return None
    sdf = (distance_transform_edt(~occ) - distance_transform_edt(occ)).astype(np.float32) * np.float32(pitch_mm)
    sdf = gaussian_filter(sdf, sigma=1.6).astype(np.float32)
    mask_mesh = vtk_isosurface(-sdf, origin=bmin, spacing=pitch_mm, level=0.0)
    if len(mask_mesh.faces) < 12:
        return None
    man = to_manifold(mask_mesh)
    if man is None or man.volume() <= 1e-2:
        return None
    comps = sorted(man.decompose(), key=lambda c: -c.volume())
    return comps[0]


def synthesize_2k_overmold_grip(
    upper_man: m3d.Manifold,
    lower_man: m3d.Manifold,
    full_shell_man: m3d.Manifold,
    outer_skin_mesh: trimesh.Trimesh,
    parting: PartingSurface,
    wall_mm: float = 2.2,
    overmold_depth_mm: float = 0.9,
    elastomer_name: str = "TPE_65A",
    sdf_cache: Optional[SDFVolumeCache] = None,
    draft_envelope: Optional[Any] = None,
    port_keepout_man: Optional[m3d.Manifold] = None,
) -> Tuple[m3d.Manifold, m3d.Manifold, List[Tuple[str, m3d.Manifold]], Dict[str, Any]]:
    """Recess ergonomic A-surface grip zones on Upper/Lower housings & synthesize mating TPE pads + interlocks."""
    elastomer = get_overmold_elastomer(elastomer_name)
    w = max(1.4, float(wall_mm))
    t_tpe = float(np.clip(float(overmold_depth_mm), max(elastomer.min_depth_mm, 0.50), min(1.50, 0.42 * w)))
    interlock_d = float(min(0.38, 0.16 * w))

    fc = np.asarray(outer_skin_mesh.triangles_center, dtype=np.float64)
    fn = np.asarray(outer_skin_mesh.face_normals, dtype=np.float64)
    fa = np.asarray(outer_skin_mesh.area_faces, dtype=np.float64)
    n_f = len(outer_skin_mesh.faces)
    if n_f < 24:
        return upper_man, lower_man, [], {"overmolding_applied": False, "reason": "insufficient_faces"}

    # Transform centroids AND face normals to parting/mold local frame so side grips work under rotated pull axes
    T_to = parting.T_to_local if parting.T_to_local is not None else np.eye(4, dtype=np.float64)
    is_eye_om = bool(np.allclose(T_to, np.eye(4)))
    fc_loc = fc if is_eye_om else ((T_to[:3, :3] @ fc.T).T + T_to[:3, 3])
    fn_loc = fn if is_eye_om else ((T_to[:3, :3] @ fn.T).T)
    z_part = np.asarray(parting.z_fn(fc_loc[:, 0], fc_loc[:, 1]), dtype=np.float64)
    bmin_loc = np.min(fc_loc, axis=0)
    bmax_loc = np.max(fc_loc, axis=0)
    ext_loc = np.maximum(bmax_loc - bmin_loc, 1e-6)
    z_standoff = max(2.8, 1.25 * w)
    dist_to_part = np.abs(fc_loc[:, 2] - z_part)

    # On wide dual-grip handhelds/consoles, restrict ergonomic grip pads to outer left/right wings (never cover central screen!)
    wing_mask = np.ones(n_f, dtype=bool)
    if max(float(ext_loc[0]), float(ext_loc[1])) >= 1.65 * min(float(ext_loc[0]), float(ext_loc[1])):
        maj = 0 if ext_loc[0] >= ext_loc[1] else 1
        c_maj = 0.5 * float(bmin_loc[maj] + bmax_loc[maj])
        wing_cand = np.abs(fc_loc[:, maj] - c_maj) >= 0.27 * float(ext_loc[maj])
        if int(np.sum(wing_cand)) >= 24:
            wing_mask = wing_cand

    port_far = np.ones(n_f, dtype=bool)
    if port_keepout_man is not None and port_keepout_man.volume() > 1e-2:
        try:
            pm = from_manifold(port_keepout_man)
            ptree = cKDTree(np.asarray(pm.vertices, dtype=np.float64))
            dp, _ = ptree.query(fc, k=1)
            port_far = dp >= 2.2
        except Exception:
            pass

    grip_f = (
        (np.abs(fn_loc[:, 2]) <= 0.80)
        & (np.abs(fn_loc[:, 2]) >= 0.05)
        & (fc_loc[:, 2] >= float(bmin_loc[2]) + 3.2)
        & (fc_loc[:, 2] <= float(bmax_loc[2]) - 2.0)
        & (dist_to_part >= z_standoff)
        & wing_mask
        & port_far
    )
    if int(np.sum(grip_f)) < 12:
        # Relax slightly for compact housings while keeping wing guard
        z_standoff = max(2.0, 0.90 * w)
        grip_f = (
            (np.abs(fn_loc[:, 2]) <= 0.86)
            & (fc_loc[:, 2] >= float(bmin_loc[2]) + 2.2)
            & (dist_to_part >= z_standoff)
            & wing_mask
            & port_far
        )
    if int(np.sum(grip_f)) < 12:
        return upper_man, lower_man, [], {"overmolding_applied": False, "reason": "no_ergonomic_grip_zone"}

    adj = np.asarray(outer_skin_mesh.face_adjacency, dtype=np.int64)
    if len(adj) == 0:
        return upper_man, lower_man, [], {"overmolding_applied": False, "reason": "no_adjacency"}

    sub_e = adj[grip_f[adj[:, 0]] & grip_f[adj[:, 1]]]
    if len(sub_e) == 0:
        return upper_man, lower_man, [], {"overmolding_applied": False, "reason": "fragmented_grip_zone"}

    rows = np.concatenate([sub_e[:, 0], sub_e[:, 1]])
    cols = np.concatenate([sub_e[:, 1], sub_e[:, 0]])
    g = csr_matrix((np.ones(len(rows), dtype=np.int8), (rows, cols)), shape=(n_f, n_f))
    _, comp_lbl = connected_components(g, directed=False, return_labels=True)

    cand_idx = np.where(grip_f)[0]
    clusters: List[Tuple[float, np.ndarray]] = []
    for cl in np.unique(comp_lbl[cand_idx]):
        cf = cand_idx[comp_lbl[cand_idx] == cl]
        ar = float(np.sum(fa[cf]))
        if ar >= 45.0 and len(cf) >= 8:
            clusters.append((ar, cf))
    clusters.sort(key=lambda t: -t[0])
    if not clusters:
        return upper_man, lower_man, [], {"overmolding_applied": False, "reason": "grip_area_too_small"}

    # Select top 1 or symmetric 2 grip clusters
    chosen = [clusters[0]]
    if len(clusters) >= 2 and clusters[1][0] >= 0.45 * clusters[0][0]:
        chosen.append(clusters[1])

    diag = max(float(np.linalg.norm(outer_skin_mesh.extents)), 10.0)
    vox_clip = float(np.clip(t_tpe * 0.55, 0.38, 0.75))
    inner_clip_tpe = build_inner_clip_manifold(
        outer_skin_mesh,
        inset_mm=t_tpe,
        voxel_mm=vox_clip,
        sdf_cache=sdf_cache,
        draft_envelope=draft_envelope,
    )
    outer_band = full_shell_man - inner_clip_tpe
    inner_clip_stud = build_inner_clip_manifold(
        outer_skin_mesh,
        inset_mm=t_tpe + interlock_d,
        voxel_mm=vox_clip,
        sdf_cache=sdf_cache,
        draft_envelope=draft_envelope,
    )
    stud_band = full_shell_man - inner_clip_stud

    housing_space = upper_man + lower_man
    tpe_base_space = housing_space ^ outer_band
    stud_base_space = housing_space ^ stud_band
    if tpe_base_space.volume() < 20.0:
        return upper_man, lower_man, [], {"overmolding_applied": False, "reason": "insufficient_outer_band"}

    pitch_mask = float(np.clip(diag / 135.0, 0.60, 1.25))
    tpe_parts: List[Tuple[str, m3d.Manifold]] = []
    tpe_union: Optional[m3d.Manifold] = None
    interlock_pins = 0

    for k_idx, (_, cf) in enumerate(chosen):
        c_pts = fc[cf]
        c_norms = fn[cf]
        c_areas = fa[cf]
        mask_k = _build_cluster_mask_manifold(c_pts, pad_mm=max(3.2, 1.4 * t_tpe), pitch_mm=pitch_mask)
        if mask_k is None:
            continue
        pad_k = tpe_base_space ^ mask_k
        if port_keepout_man is not None and port_keepout_man.volume() > 1e-2:
            pad_k = pad_k - port_keepout_man

        p_comps = sorted([c for c in pad_k.decompose() if c.volume() >= 18.0], key=lambda c: -c.volume())
        if not p_comps:
            continue
        pad_main = p_comps[0]

        # Add blind mechanical interlock studs anchoring TPE into substrate without piercing B-side cavity
        stud_r = float(np.clip(1.4, 1.1, 1.8))
        stud_h = float(t_tpe + interlock_d + 1.8)
        order_f = np.argsort(-c_areas)
        picked_pts: List[np.ndarray] = []
        studs_added: List[m3d.Manifold] = []
        for f_row in order_f[:: max(1, len(order_f) // 24)]:
            pt_f = c_pts[f_row]
            n_f_in = -c_norms[f_row]
            if any(float(np.linalg.norm(pt_f - q)) < 11.0 for q in picked_pts):
                continue
            picked_pts.append(pt_f)
            euler = _normal_to_euler_deg(n_f_in)
            pin = (
                m3d.Manifold.cylinder(stud_h, stud_r, stud_r * 0.90, 24, True)
                .rotate(list(euler))
                .translate((pt_f + 0.5 * (t_tpe + interlock_d) * n_f_in).tolist())
            )
            pin_clipped = (stud_base_space ^ mask_k) ^ pin
            if pin_clipped.status() == m3d.Error.NoError and pin_clipped.volume() > 0.4:
                studs_added.append(pin_clipped)
            if len(studs_added) >= 3:
                break

        for st_m in studs_added:
            cand_u = pad_main + st_m
            if cand_u.status() == m3d.Error.NoError and cand_u.volume() > pad_main.volume():
                pad_main = cand_u
                interlock_pins += 1

        pad_comps = sorted([c for c in pad_main.decompose() if c.volume() >= 15.0], key=lambda c: -c.volume())
        if not pad_comps:
            continue
        pad_final = pad_comps[0]
        tpe_parts.append((f"Overmold_{elastomer.name}_{k_idx:02d}", pad_final))
        tpe_union = pad_final if tpe_union is None else (tpe_union + pad_final)

    if tpe_union is None or not tpe_parts:
        return upper_man, lower_man, [], {"overmolding_applied": False, "reason": "pad_boolean_empty"}

    pre_u_vol = float(upper_man.volume())
    pre_l_vol = float(lower_man.volume())
    u_rec = upper_man - tpe_union
    l_rec = lower_man - tpe_union

    u_c = sorted([c for c in u_rec.decompose() if c.volume() > 1e-1], key=lambda c: -c.volume())
    l_c = sorted([c for c in l_rec.decompose() if c.volume() > 1e-1], key=lambda c: -c.volume())
    if not u_c or not l_c or u_c[0].volume() < 0.55 * pre_u_vol or l_c[0].volume() < 0.55 * pre_l_vol:
        return upper_man, lower_man, [], {"overmolding_applied": False, "reason": "guard_rejected_excess_recess"}

    # Clean exact micro-intersection sliver if any
    ov_u = float((u_c[0] ^ tpe_union).volume())
    ov_l = float((l_c[0] ^ tpe_union).volume())
    if ov_u > 1e-4:
        u_c2 = sorted([c for c in (u_c[0] - tpe_union).decompose() if c.volume() > 1e-1], key=lambda c: -c.volume())
        if u_c2:
            u_c = u_c2
            ov_u = float((u_c[0] ^ tpe_union).volume())
    if ov_l > 1e-4:
        l_c2 = sorted([c for c in (l_c[0] - tpe_union).decompose() if c.volume() > 1e-1], key=lambda c: -c.volume())
        if l_c2:
            l_c = l_c2
            ov_l = float((l_c[0] ^ tpe_union).volume())

    tpe_vol = sum(float(p.volume()) for _, p in tpe_parts)
    tpe_mass_g = (tpe_vol / 1000.0) * elastomer.density_g_cm3
    return (
        u_c[0],
        l_c[0],
        tpe_parts,
        {
            "overmolding_applied": True,
            "elastomer": elastomer.name,
            "shore_hardness": elastomer.shore_hardness,
            "recess_depth_mm": round(t_tpe, 3),
            "substrate_min_remaining_mm": round(w - t_tpe, 3),
            "interlock_pins_added": int(interlock_pins),
            "pads_count": len(tpe_parts),
            "tpe_total_volume_mm3": round(tpe_vol, 2),
            "tpe_est_mass_g": round(tpe_mass_g, 2),
            "max_tpe_collision_mm3": round(max(ov_u, ov_l), 6),
        },
    )
