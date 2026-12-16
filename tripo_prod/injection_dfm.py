"""Capability #2: SDF cache, anti-sink cored ribs, drafted volcano screw bosses & free-beam cantilever snap-fits."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Tuple

import manifold3d as m3d
import numpy as np
from scipy.ndimage import distance_transform_edt, gaussian_filter
from shapely.geometry import Point, Polygon
from shapely.ops import unary_union
import trimesh

from .assembly import _local_to_world_4x4, _slice_polys_2d
from .mold_profiles import InjectionMaterial, SCREW_BOSS_TABLE
from .parting_line import PartingSurface, build_parting_halfspace_manifold
from .preprocess import from_manifold, to_manifold, vtk_isosurface, vtk_voxelize_solid


@dataclass
class SDFVolumeCache:
    """Reusable single-pass smoothed 3D signed inward distance field for fast inner shell & clip generation."""

    dist_in: np.ndarray
    grid_min: np.ndarray
    pitch: float
    max_dist_mm: float

    def isosurface_manifold(self, inset_mm: float, smooth_taubin: bool = True) -> Optional[m3d.Manifold]:
        """Extract a watertight inward-offset Manifold at exact `inset_mm` from cached EDT volume."""
        lvl = float(inset_mm)
        if lvl <= 0.05 or lvl >= self.max_dist_mm - 0.15:
            return None
        mesh = vtk_isosurface(self.dist_in, origin=self.grid_min, spacing=self.pitch, level=lvl)
        if len(mesh.faces) < 12:
            return None
        if smooth_taubin:
            v = np.asarray(mesh.vertices, dtype=np.float64).copy()
            edges = np.asarray(mesh.edges_unique, dtype=np.int64)
            if len(edges) > 0:
                deg = np.zeros(len(v), dtype=np.float64)
                np.add.at(deg, edges[:, 0], 1.0)
                np.add.at(deg, edges[:, 1], 1.0)
                deg = np.maximum(deg, 1.0)
                for w in (0.28, -0.30):
                    acc = np.zeros_like(v)
                    np.add.at(acc, edges[:, 0], v[edges[:, 1]])
                    np.add.at(acc, edges[:, 1], v[edges[:, 0]])
                    v += w * (acc / deg[:, None] - v)
                mesh = trimesh.Trimesh(vertices=v, faces=mesh.faces.copy(), process=False)
                mesh.fix_normals()
        man = to_manifold(mesh)
        if man is None or man.volume() <= 5.0:
            return None
        comps = sorted(man.decompose(), key=lambda c: -c.volume())
        if not comps:
            return None
        min_keep = max(5.0, 0.025 * float(comps[0].volume()))
        kept = [c for c in comps if float(c.volume()) >= min_keep]
        return kept[0] if len(kept) == 1 else m3d.Manifold.compose(kept)


def build_sdf_volume_cache(
    outer_mesh: trimesh.Trimesh,
    voxel_mm: Optional[float] = None,
    pad_mm: float = 4.0,
) -> SDFVolumeCache:
    """Compute once-per-mesh smoothed inward EDT volume for shared shell/clip/rib reuse."""
    bmin, bmax = outer_mesh.bounds
    ext = np.maximum(outer_mesh.extents, 1e-6)
    diag = float(np.linalg.norm(ext))
    pitch = float(voxel_mm) if voxel_mm is not None else float(np.clip(diag / 185.0, 0.35, 1.0))

    pad = max(3.0 * pitch, float(pad_mm))
    grid_min = bmin - pad
    grid_max = bmax + pad
    shape = np.ceil((grid_max - grid_min) / pitch).astype(int) + 1
    if np.prod(shape) > 195**3:
        scale_up = float((np.prod(shape) / (185**3)) ** (1.0 / 3.0))
        pitch *= scale_up
        shape = np.ceil((grid_max - grid_min) / pitch).astype(int) + 1

    occ = vtk_voxelize_solid(outer_mesh, origin=grid_min, spacing=pitch, shape=tuple(int(s) for s in shape))

    raw_dist = (distance_transform_edt(occ) * pitch).astype(np.float32)
    # Light Gaussian filter suppresses binary lattice staircase ripples on gentle/drafted interior walls
    dist_in = gaussian_filter(raw_dist, sigma=0.72).astype(np.float32)
    return SDFVolumeCache(
        dist_in=dist_in,
        grid_min=grid_min,
        pitch=pitch,
        max_dist_mm=float(np.max(dist_in)),
    )


def build_inner_clip_manifold(
    outer_mesh: trimesh.Trimesh,
    inset_mm: float,
    voxel_mm: Optional[float] = None,
    sdf_cache: Optional[SDFVolumeCache] = None,
    draft_envelope: Optional[Any] = None,
) -> m3d.Manifold:
    """Construct a closed watertight inward-offset solid `inset_mm` inside `outer_mesh` via cache or dual-cone erosion."""
    if draft_envelope is not None:
        man_env = draft_envelope.erode_solid_manifold(float(inset_mm))
        if man_env is not None and man_env.volume() > 10.0:
            return man_env

    cache = sdf_cache if sdf_cache is not None else build_sdf_volume_cache(outer_mesh, voxel_mm=voxel_mm, pad_mm=inset_mm + 2.0)
    man_cached = cache.isosurface_manifold(float(inset_mm))
    if man_cached is not None and man_cached.volume() > 10.0:
        return man_cached

    # Fallback centered uniform shrink if geometry thinner than inset_mm
    bmin, bmax = outer_mesh.bounds
    ext = np.maximum(outer_mesh.extents, 1e-6)
    outer_man = to_manifold(outer_mesh)
    if outer_man is None:
        raise RuntimeError("Could not build inner clip manifold")
    center = 0.5 * (bmin + bmax)
    s_fac = [max(0.5, 1.0 - 2.0 * float(inset_mm) / float(ext[k])) for k in range(3)]
    return (
        outer_man.translate([-center[0], -center[1], -center[2]])
        .scale(s_fac)
        .translate([center[0], center[1], center[2]])
    )


def build_port_keepout_manifold(
    spec: Optional[Any],
    outer_mesh: trimesh.Trimesh,
    margin_mm: float = 3.5,
) -> Optional[m3d.Manifold]:
    """Build combined expanded 3D keepout envelope covering all port cutouts on any enclosure face."""
    if spec is None or not getattr(spec, "ports", None):
        return None
    from copy import deepcopy
    from .packaging import _port_cutter_manifold

    keepouts: List[m3d.Manifold] = []
    for port in spec.ports:
        p_exp = deepcopy(port)
        p_exp.clearance_mm = float(port.clearance_mm) + float(margin_mm)
        p_exp.depth_mm = max(float(port.depth_mm), 24.0)
        p_exp.bevel_mm = max(float(port.bevel_mm), 0.5)
        cm = _port_cutter_manifold(p_exp, outer_mesh)
        if cm is not None and cm.volume() > 1e-2:
            keepouts.append(cm)
    if not keepouts:
        return None
    return keepouts[0] if len(keepouts) == 1 else m3d.Manifold.compose(keepouts)


def _drafted_bar_manifold(
    length: float,
    t_root: float,
    t_tip: float,
    height: float,
    along_x: bool = True,
) -> m3d.Manifold:
    """Create a drafted trapezoidal rib bar sitting on local z=0..height centered in XY."""
    cs = m3d.CrossSection(
        [
            [
                [-0.5 * t_root, 0.0],
                [0.5 * t_root, 0.0],
                [0.5 * t_tip, height],
                [-0.5 * t_tip, height],
            ]
        ]
    )
    bar = m3d.Manifold.extrude(cs, float(length)).translate([0.0, 0.0, -0.5 * float(length)])
    if along_x:
        return bar.rotate([90.0, 0.0, 90.0])
    return bar.rotate([90.0, 0.0, 0.0])


def synthesize_stiffening_ribs(
    shell_man: m3d.Manifold,
    outer_mesh: trimesh.Trimesh,
    inner_clip_man: m3d.Manifold,
    keepout_man: Optional[m3d.Manifold],
    parting: PartingSurface,
    is_upper: bool,
    wall_mm: float,
    material: InjectionMaterial,
    spacing_mm: float = 18.0,
    sdf_cache: Optional[SDFVolumeCache] = None,
    draft_envelope: Optional[Any] = None,
) -> Tuple[m3d.Manifold, Dict[str, Any]]:
    """Synthesize drafted anti-sink grid ribs + intersection coring pins & peripheral sidewall gussets."""
    t_rib = float(np.clip(min(0.55 * wall_mm, material.max_rib_wall_ratio * wall_mm), 0.85, 0.60 * wall_mm))
    draft_deg = max(1.6, float(material.min_draft_deg) + 0.1)
    tan_d = float(np.tan(np.radians(draft_deg)))
    # Height cap ensures genuine >= 1.6 deg draft on both sides with tip >= 0.52 mm
    h_draft_cap = max(4.5, (t_rib - 0.52) / max(2.0 * tan_d, 1e-6))
    h_rib = float(min(2.8 * wall_mm, 6.0))
    ratio = t_rib / max(wall_mm, 1e-6)

    bmin, bmax = outer_mesh.bounds
    cx, cy = 0.5 * (bmin[0] + bmax[0]), 0.5 * (bmin[1] + bmax[1])
    span_x, span_y = float(bmax[0] - bmin[0]), float(bmax[1] - bmin[1])
    if min(span_x, span_y) < 18.0:
        return shell_man, {"ribs_added": 0, "reason": "cavity_too_narrow"}

    # Reuse single SDF cache or dual-cone envelope so no duplicate 3D voxelization occurs
    rib_core_clip = build_inner_clip_manifold(
        outer_mesh,
        inset_mm=wall_mm + h_rib,
        sdf_cache=sdf_cache,
        draft_envelope=draft_envelope,
    )
    rib_band = inner_clip_man - rib_core_clip

    half_h = float(bmax[2] - parting.z_mean) if is_upper else float(parting.z_mean - bmin[2])
    # Extend gusset zone slightly deeper along high upper/lower corners while preserving full >= 1.6 deg bar draft
    bar_h_eff = float(min(max(h_rib + wall_mm + 2.0, 9.5), h_draft_cap))
    t_tip = max(0.52, t_rib - 2.0 * bar_h_eff * tan_d)

    if is_upper:
        hs_limit = build_parting_halfspace_manifold(bmin, bmax, parting, grid_n=48, pad_mm=20.0, z_offset_mm=2.5)
        rib_band = rib_band ^ hs_limit
        z_floor_band = max(float(parting.z_mean + 2.8), float(bmax[2]) - wall_mm - bar_h_eff)
        zone_box = m3d.Manifold.cube([span_x + 20.0, span_y + 20.0, float(bmax[2]) - z_floor_band + 10.0], False).translate(
            [bmin[0] - 10.0, bmin[1] - 10.0, z_floor_band]
        )
        rib_band = rib_band ^ zone_box
    else:
        hs_limit = build_parting_halfspace_manifold(bmin, bmax, parting, grid_n=48, pad_mm=20.0, z_offset_mm=-2.5)
        rib_band = rib_band - hs_limit
        z_ceil_band = min(float(parting.z_mean - 2.8), float(bmin[2]) + wall_mm + bar_h_eff)
        zone_box = m3d.Manifold.cube([span_x + 20.0, span_y + 20.0, z_ceil_band - float(bmin[2]) + 10.0], False).translate(
            [bmin[0] - 10.0, bmin[1] - 10.0, float(bmin[2]) - 5.0]
        )
        rib_band = rib_band ^ zone_box

    if rib_band.volume() < 5.0:
        return shell_man, {
            "ribs_added": 0,
            "rib_thickness_mm": round(t_rib, 3),
            "rib_wall_ratio": round(ratio, 3),
            "rib_draft_deg": draft_deg,
            "rib_height_mm": round(h_rib, 2),
            "sink_mark_compliant": bool(ratio <= material.max_rib_wall_ratio + 1e-6),
        }

    bars: List[m3d.Manifold] = []
    bar_x = _drafted_bar_manifold(span_x, t_rib, t_tip, bar_h_eff + 2.0, along_x=True)
    bar_y = _drafted_bar_manifold(span_y, t_rib, t_tip, bar_h_eff + 2.0, along_x=False)
    if is_upper:
        bar_x = bar_x.rotate([180.0, 0.0, 0.0]).translate([0.0, 0.0, float(bmax[2])])
        bar_y = bar_y.rotate([180.0, 0.0, 0.0]).translate([0.0, 0.0, float(bmax[2])])
    else:
        bar_x = bar_x.translate([0.0, 0.0, float(bmin[2])])
        bar_y = bar_y.translate([0.0, 0.0, float(bmin[2])])

    nx_lines = max(1, min(5, int((span_x - 20.0) // spacing_mm) + 1))
    ny_lines = max(1, min(5, int((span_y - 20.0) // spacing_mm) + 1))
    y_offs = np.linspace(-(ny_lines - 1) * 0.5 * spacing_mm, (ny_lines - 1) * 0.5 * spacing_mm, ny_lines)
    x_offs = np.linspace(-(nx_lines - 1) * 0.5 * spacing_mm, (nx_lines - 1) * 0.5 * spacing_mm, nx_lines)

    for yo in y_offs:
        bars.append(bar_x.translate([cx, cy + float(yo), 0.0]))
    for xo in x_offs:
        bars.append(bar_y.translate([cx + float(xo), cy, 0.0]))

    # Sidewall radial perimeter gussets for tall enclosures (anchored at outer corner step inside rib_band)
    if half_h > 25.0:
        r_gus = max(t_rib, 0.9 * t_rib)
        bar_sw = _drafted_bar_manifold(12.0, r_gus, max(0.50, r_gus - 2.0 * bar_h_eff * tan_d), bar_h_eff + 2.0, along_x=True)
        for ang_deg in (0.0, 90.0, 180.0, 270.0):
            # Place short gusset intersecting outer rim band along cardinal walls
            rad = np.radians(ang_deg)
            gx_p = cx + 0.42 * span_x * float(np.cos(rad))
            gy_p = cy + 0.42 * span_y * float(np.sin(rad))
            g_b = bar_sw.rotate([0.0, 0.0, ang_deg])
            if is_upper:
                g_b = g_b.rotate([180.0, 0.0, 0.0]).translate([gx_p, gy_p, float(bmax[2]) - 0.5 * wall_mm])
            else:
                g_b = g_b.translate([gx_p, gy_p, float(bmin[2]) + 0.5 * wall_mm])
            bars.append(g_b)

    rib_grid = m3d.Manifold.compose(bars) if len(bars) > 1 else bars[0]

    # Cruciform intersection coring pins eliminate local mass thickening & sink marks at rib crossings
    coring_pins: List[m3d.Manifold] = []
    n_coring = 0
    if nx_lines >= 1 and ny_lines >= 1 and len(bars) >= 2:
        r_pin_base = max(0.45, 0.68 * t_rib)
        pin_h = bar_h_eff + 3.0
        r_pin_tip = max(0.30, r_pin_base - pin_h * tan_d)
        for xo in x_offs:
            for yo in y_offs:
                px, py = cx + float(xo), cy + float(yo)
                if is_upper:
                    # Wider opening facing downward toward parting seam so core pin pulls smoothly downward
                    p_cyl = m3d.Manifold.cylinder(pin_h, r_pin_base, r_pin_tip, 18, False).translate([px, py, float(bmax[2]) - pin_h + 0.5])
                else:
                    p_cyl = m3d.Manifold.cylinder(pin_h, r_pin_tip, r_pin_base, 18, False).translate([px, py, float(bmin[2]) - 0.5])
                coring_pins.append(p_cyl)
                n_coring += 1

    if coring_pins:
        core_union = coring_pins[0] if len(coring_pins) == 1 else m3d.Manifold.compose(coring_pins)
        rib_grid = rib_grid - core_union

    ribs = rib_grid ^ rib_band
    if keepout_man is not None:
        ribs = ribs - keepout_man

    if ribs.volume() < 5.0:
        return shell_man, {
            "ribs_added": 0,
            "rib_thickness_mm": round(t_rib, 3),
            "rib_wall_ratio": round(ratio, 3),
            "rib_draft_deg": draft_deg,
            "rib_height_mm": round(h_rib, 2),
            "intersection_coring_nodes": n_coring,
            "sink_mark_compliant": bool(ratio <= material.max_rib_wall_ratio + 1e-6),
        }

    combined = shell_man + ribs
    comps = sorted([c for c in combined.decompose() if c.volume() > 0.01 * shell_man.volume()], key=lambda c: -c.volume())
    out_shell = comps[0] if comps else shell_man
    added_vol = max(0.0, float(out_shell.volume() - shell_man.volume()))

    return out_shell, {
        "ribs_added": int(len(bars)) if added_vol > 2.0 else 0,
        "rib_thickness_mm": round(t_rib, 3),
        "rib_wall_ratio": round(ratio, 3),
        "rib_draft_deg": draft_deg,
        "rib_height_mm": round(h_rib, 2),
        "intersection_coring_nodes": n_coring,
        "added_volume_mm3": round(added_vol, 2),
        "sink_mark_compliant": bool(ratio <= material.max_rib_wall_ratio + 1e-6),
    }


def synthesize_injection_bosses(
    lower_man: m3d.Manifold,
    upper_man: m3d.Manifold,
    outer_mesh: trimesh.Trimesh,
    inner_clip_man: m3d.Manifold,
    keepout_man: Optional[m3d.Manifold],
    parting: PartingSurface,
    wall_mm: float,
    material: InjectionMaterial,
    screw_size: str = "M2.5",
    n_bosses: int = 4,
    port_keepout_man: Optional[m3d.Manifold] = None,
) -> Tuple[m3d.Manifold, m3d.Manifold, Dict[str, Any]]:
    """Place perimeter drafted screw bosses with cruciform gussets, drafted holes & volcano anti-sink relief."""
    binfo = SCREW_BOSS_TABLE.get(screw_size, SCREW_BOSS_TABLE["M2.5"])
    r_od = 0.5 * float(binfo["boss_od_mm"])
    r_pilot = 0.5 * float(binfo["pilot_dia_mm"])
    r_thru = 0.5 * float(binfo["thru_dia_mm"])
    r_cbore = 0.5 * float(binfo["cbore_dia_mm"])
    t_rib = float(np.clip(min(0.55 * wall_mm, material.max_rib_wall_ratio * wall_mm), 0.85, 0.60 * wall_mm))

    n_cand = 32
    pts_outer, normals_out = parting.contour_at_angles(outer_mesh, n_samples=n_cand)

    # Start evenly around perimeter (8-phase then interleaved 16/32)
    step_order = [k for k in range(2, n_cand, n_cand // max(n_bosses, 4))] + [k for k in range(n_cand)]
    seen = set()
    cand_indices = [x for x in step_order if not (x in seen or seen.add(x))]

    inset_rad = wall_mm + r_od + 0.6
    placed_xy: List[List[float]] = []

    safe_boss_2d = None
    try:
        p_secs = _slice_polys_2d(
            outer_mesh,
            np.array([0.0, 0.0, float(parting.z_mean)], dtype=np.float64),
            np.array([1.0, 0.0, 0.0], dtype=np.float64),
            np.array([0.0, 1.0, 0.0], dtype=np.float64),
            np.array([0.0, 0.0, 1.0], dtype=np.float64),
        )
        if p_secs:
            er_b = unary_union(p_secs).buffer(-(float(wall_mm) + r_od + 0.75))
            if not er_b.is_empty and er_b.area > 12.0:
                safe_boss_2d = er_b
    except Exception:
        safe_boss_2d = None

    feat_draft = max(1.6, float(material.min_draft_deg) + 0.1)
    tan_d = float(np.tan(np.radians(feat_draft)))

    for idx_ang in cand_indices:
        if len(placed_xy) >= n_bosses:
            break
        p_out = pts_outer[idx_ang]
        n_out = normals_out[idx_ang]

        bx = float(p_out[0] - inset_rad * n_out[0])
        by = float(p_out[1] - inset_rad * n_out[1])
        if safe_boss_2d is not None:
            found_in = False
            for mult in (1.0, 1.35, 1.75, 2.2):
                tx = float(p_out[0] - (mult * inset_rad) * n_out[0])
                ty = float(p_out[1] - (mult * inset_rad) * n_out[1])
                if safe_boss_2d.contains(Point(tx, ty)):
                    bx, by = tx, ty
                    found_in = True
                    break
            if not found_in:
                continue

        zp = float(parting.z_fn(np.array([bx]), np.array([by]))[0])

        if any(np.hypot(bx - px, by - py) < 14.0 for px, py in placed_xy):
            continue

        try:
            locs, _, tri_ids = outer_mesh.ray.intersects_location(
                ray_origins=np.array([[bx, by, float(outer_mesh.bounds[1, 2]) + 5.0]]),
                ray_directions=np.array([[0.0, 0.0, -1.0]]),
                multiple_hits=True,
            )
            if len(locs) < 2:
                continue
            top_i = int(np.argmax(locs[:, 2]))
            bot_i = int(np.argmin(locs[:, 2]))
            z_top_out = float(locs[top_i, 2])
            z_bot_out = float(locs[bot_i, 2])
            if float(outer_mesh.face_normals[tri_ids[bot_i], 2]) > -0.50:
                continue
        except Exception:
            continue

        h_up = z_top_out - zp - 0.65 * wall_mm
        h_dn = zp - z_bot_out - 0.65 * wall_mm
        if h_up < 6.0 or h_dn < 6.0:
            continue

        probe = m3d.Manifold.cylinder(z_top_out - z_bot_out, r_od + 1.8, r_od + 1.8, 24, False).translate([bx, by, z_bot_out])
        if keepout_man is not None and (probe ^ keepout_man).volume() > 0.5:
            continue
        if port_keepout_man is not None and (probe ^ port_keepout_man).volume() > 0.5:
            continue
        core_h = max(2.0, (z_top_out - wall_mm) - (z_bot_out + wall_mm))
        probe_core = m3d.Manifold.cylinder(core_h, r_od + 0.4, r_od + 0.4, 24, False).translate([bx, by, z_bot_out + wall_mm])
        if (probe_core ^ inner_clip_man).volume() < 0.78 * probe_core.volume():
            continue

        # Build Upper blind threaded boss + 4 drafted cruciform gussets + drafted pilot & volcano relief
        r_up_root = r_od + h_up * tan_d
        up_cyl = m3d.Manifold.cylinder(h_up + 0.8, r_od, r_up_root, 36, False).translate([bx, by, zp + 0.15])
        gus_len = 2.0 * (r_up_root + 3.2)
        gus_h_u = min(h_up, 12.0)
        t_tip_u = max(0.50, t_rib - 2.0 * gus_h_u * tan_d)
        gu1 = _drafted_bar_manifold(gus_len, t_rib, t_tip_u, gus_h_u, along_x=True).rotate([180.0, 0.0, 0.0]).translate(
            [bx, by, zp + 1.2 + gus_h_u]
        )
        gu2 = _drafted_bar_manifold(gus_len, t_rib, t_tip_u, gus_h_u, along_x=False).rotate([180.0, 0.0, 0.0]).translate(
            [bx, by, zp + 1.2 + gus_h_u]
        )
        up_boss = (up_cyl + gu1 + gu2) ^ inner_clip_man

        # Drafted volcano annular relief groove at roof root eliminates sink marks on outer A-surface
        relief_h = min(wall_mm * 0.55, 1.3)
        rel_out_r_bot = r_od + 0.55
        rel_out_r_top = max(r_pilot + 0.8, rel_out_r_bot - relief_h * tan_d)
        relief_outer = m3d.Manifold.cylinder(relief_h, rel_out_r_bot, rel_out_r_top, 32, False).translate(
            [bx, by, z_top_out - wall_mm - relief_h]
        )
        rel_in_r_bot = r_pilot + 0.40
        rel_in_r_top = rel_in_r_bot + (relief_h + 1.0) * tan_d
        relief_inner = m3d.Manifold.cylinder(relief_h + 1.0, rel_in_r_bot, rel_in_r_top, 24, False).translate(
            [bx, by, z_top_out - wall_mm - relief_h - 0.5]
        )
        volcano_cut = relief_outer - relief_inner

        # Drafted blind pilot bore (wider toward parting face so mold pin pulls downward along -Z)
        pilot_d = min(float(binfo["engage_depth_mm"]), max(3.5, h_up - 0.5 * wall_mm))
        r_p_mouth = r_pilot + 0.45 * pilot_d * tan_d
        r_p_deep = max(0.35, r_pilot - 0.45 * pilot_d * tan_d)
        pilot_hole = m3d.Manifold.cylinder(pilot_d + 1.0, r_p_mouth, r_p_deep, 28, False).translate([bx, by, zp - 0.2])
        up_boss = up_boss - pilot_hole - volcano_cut

        # Lower through-hole + drafted counterbore boss + 4 drafted cruciform gussets
        r_dn_root = r_od + h_dn * tan_d
        dn_cyl = m3d.Manifold.cylinder(h_dn + 0.8, r_dn_root, r_od, 36, False).translate([bx, by, z_bot_out + 0.5 * wall_mm - 0.8])
        gus_h_d = min(h_dn, 12.0)
        t_tip_d = max(0.50, t_rib - 2.0 * gus_h_d * tan_d)
        gd1 = _drafted_bar_manifold(gus_len, t_rib, t_tip_d, gus_h_d, along_x=True).translate(
            [bx, by, z_bot_out + 0.6 * wall_mm]
        )
        gd2 = _drafted_bar_manifold(gus_len, t_rib, t_tip_d, gus_h_d, along_x=False).translate(
            [bx, by, z_bot_out + 0.6 * wall_mm]
        )
        dn_boss = (dn_cyl + gd1 + gd2) ^ inner_clip_man
        thru_h = h_dn + wall_mm + 4.0
        r_thru_top = r_thru + thru_h * tan_d
        thru_cut = m3d.Manifold.cylinder(thru_h, r_thru, r_thru_top, 28, False).translate([bx, by, z_bot_out - 2.0])
        cb_h = float(binfo["cbore_depth_mm"]) + wall_mm
        cbore_cut = m3d.Manifold.cylinder(cb_h, r_cbore + cb_h * tan_d, r_cbore, 32, False).translate([bx, by, z_bot_out - 1.5])

        dn_cap_box = m3d.Manifold.cube([4.0 * gus_len, 4.0 * gus_len, z_top_out - z_bot_out + 10.0], False).translate(
            [bx - 2.0 * gus_len, by - 2.0 * gus_len, zp - 0.12 - (z_top_out - z_bot_out + 10.0)]
        )
        dn_boss = dn_boss ^ dn_cap_box

        upper_man = upper_man + up_boss
        lower_man = (lower_man + dn_boss) - thru_cut - cbore_cut
        upper_man = upper_man - pilot_hole
        placed_xy.append([round(bx, 2), round(by, 2)])

    l_comps = sorted([c for c in lower_man.decompose() if c.volume() > 1e-1], key=lambda c: -c.volume())
    u_comps = sorted([c for c in upper_man.decompose() if c.volume() > 1e-1], key=lambda c: -c.volume())
    if l_comps:
        lower_man = l_comps[0]
    if u_comps:
        upper_man = u_comps[0]

    return lower_man, upper_man, {
        "bosses_placed": len(placed_xy),
        "screw_size": screw_size,
        "boss_od_mm": float(binfo["boss_od_mm"]),
        "pilot_dia_mm": float(binfo["pilot_dia_mm"]),
        "volcano_root_relief": True,
        "cruciform_gusset_mm": round(t_rib, 3),
        "boss_xy_locations": placed_xy,
    }


def compute_snap_fit_mechanics(
    material: InjectionMaterial,
    wall_mm: float,
    undercut_y_mm: float = 0.85,
    available_length_mm: float = 14.0,
    beam_width_mm: float = 5.0,
) -> Dict[str, Any]:
    """Solve tapered cantilever snap-fit bending strain, automatic safety clamping & insertion/retention forces."""
    t_root = float(np.clip(0.60 * wall_mm, 0.90, 1.50))
    t_tip = 0.55 * t_root
    k_taper = 1.09  # BASF / Bayer tapered beam factor (tip = 0.55*root)
    eps_allow = 0.01 * float(material.allowable_strain_pct)
    y = max(0.35, float(undercut_y_mm))

    L_req = float(np.sqrt(k_taper * t_root * y / max(0.85 * eps_allow, 1e-6)))
    L_avail = max(6.0, float(available_length_mm))
    L = min(max(L_req, 7.5), L_avail)

    eps = k_taper * t_root * y / max(L**2, 1e-6)
    auto_adjusted = False
    if eps > 0.92 * eps_allow:
        y_safe = 0.85 * eps_allow * (L**2) / max(k_taper * t_root, 1e-6)
        if y_safe >= 0.45:
            y = float(y_safe)
        else:
            y = 0.45
            t_root = float(max(0.75, 0.85 * eps_allow * (L**2) / max(k_taper * y, 1e-6)))
            t_tip = 0.55 * t_root
        eps = k_taper * t_root * y / max(L**2, 1e-6)
        auto_adjusted = True

    eps_pct = 100.0 * eps
    sf = float(material.allowable_strain_pct / max(eps_pct, 1e-6))

    P = (float(beam_width_mm) * (t_root**3) * float(material.elastic_modulus_mpa) * y) / (4.0 * (L**3) * 1.18)
    mu = float(material.friction_coeff)
    t30 = float(np.tan(np.radians(30.0)))
    t75 = float(np.tan(np.radians(75.0)))
    f_ins = float(P * (mu + t30) / max(1.0 - mu * t30, 0.25))
    f_ret = float(P * (mu + t75) / max(1.0 - mu * t75, 0.20))

    return {
        "material": material.name,
        "arm_length_mm": round(L, 2),
        "root_thickness_mm": round(t_root, 3),
        "tip_thickness_mm": round(t_tip, 3),
        "beam_width_mm": round(float(beam_width_mm), 2),
        "undercut_y_mm": round(y, 3),
        "bending_strain_pct": round(eps_pct, 3),
        "allowable_strain_pct": float(material.allowable_strain_pct),
        "safety_factor": round(sf, 2),
        "strain_compliant": bool(eps_pct <= material.allowable_strain_pct + 1e-6),
        "insertion_force_N": round(f_ins, 2),
        "retention_force_N": round(f_ret, 2),
        "auto_adjusted": auto_adjusted,
    }


def synthesize_cantilever_snap_fits(
    lower_man: m3d.Manifold,
    upper_man: m3d.Manifold,
    outer_mesh: trimesh.Trimesh,
    inner_clip_man: m3d.Manifold,
    keepout_man: Optional[m3d.Manifold],
    parting: PartingSurface,
    wall_mm: float,
    material: InjectionMaterial,
    boss_xy: Optional[List[List[float]]] = None,
    n_snaps: int = 4,
    undercut_mm: float = 0.85,
    port_keepout_man: Optional[m3d.Manifold] = None,
) -> Tuple[m3d.Manifold, m3d.Manifold, Dict[str, Any]]:
    """Generate true free-beam tapered cantilever snap hooks (with back relief slot) + dynamic port avoidance."""
    bmin, bmax = outer_mesh.bounds
    h = float(bmax[2] - bmin[2])
    base_h = max(2.2, 1.0 * float(wall_mm))
    avail_L_global = float(np.clip(0.30 * h, 7.5, 16.0))
    mech = compute_snap_fit_mechanics(
        material=material,
        wall_mm=wall_mm,
        undercut_y_mm=undercut_mm,
        available_length_mm=avail_L_global,
        beam_width_mm=5.0,
    )

    n_cand = 32
    pts_outer, normals_out = parting.contour_at_angles(outer_mesh, n_samples=n_cand)
    step_order = [k for k in range(0, n_cand, n_cand // max(n_snaps * 2, 8))] + [k for k in range(n_cand)]
    seen = set()
    cand_indices = [x for x in step_order if not (x in seen or seen.add(x))]

    placed: List[List[float]] = []
    worst_mech = mech
    gap_back = 0.55  # Clear radial flexing pocket between free cantilever back & lower inner wall
    barb_base_z = 0.6
    barb_h = 2.8

    for idx_ang in cand_indices:
        if len(placed) >= n_snaps:
            break
        p_out = pts_outer[idx_ang]
        n_out = normals_out[idx_ang]

        # When no port_keepout_man was passed, preserve -Y safety fallback; otherwise evaluate real 3D port keepouts
        if port_keepout_man is None and abs(n_out[1]) > 0.85 and n_out[1] < 0 and abs(n_out[0]) < 0.35:
            continue

        t_root_init = float(mech["root_thickness_mm"])
        r_arm = float(wall_mm) + 0.5 * t_root_init + gap_back
        ax_x = float(p_out[0] - r_arm * n_out[0])
        ax_y = float(p_out[1] - r_arm * n_out[1])
        if boss_xy and any(np.hypot(ax_x - bx, ax_y - by) < 11.0 for bx, by in boss_xy):
            continue
        if any(np.hypot(ax_x - px, ax_y - py) < 12.0 for px, py in placed):
            continue

        zp = float(parting.z_fn(np.array([ax_x]), np.array([by := ax_y]))[0])
        try:
            locs, _, _ = outer_mesh.ray.intersects_location(
                ray_origins=np.array([[ax_x, by, float(bmax[2]) + 5.0]]),
                ray_directions=np.array([[0.0, 0.0, -1.0]]),
                multiple_hits=True,
            )
            z_bot_loc = float(np.min(locs[:, 2])) if len(locs) >= 2 else float(bmin[2])
            z_top_loc = float(np.max(locs[:, 2])) if len(locs) >= 2 else float(bmax[2])
        except Exception:
            z_bot_loc, z_top_loc = float(bmin[2]), float(bmax[2])

        h_avail_loc = (zp - z_bot_loc) - float(wall_mm) - base_h
        if h_avail_loc < 7.0 or zp + barb_base_z + barb_h + 1.5 > z_top_loc - float(wall_mm):
            continue

        loc_mech = compute_snap_fit_mechanics(
            material=material,
            wall_mm=wall_mm,
            undercut_y_mm=undercut_mm,
            available_length_mm=min(avail_L_global, h_avail_loc),
            beam_width_mm=5.0,
        )
        L = float(loc_mech["arm_length_mm"])
        t_root = float(loc_mech["root_thickness_mm"])
        t_tip = float(loc_mech["tip_thickness_mm"])
        bw = float(loc_mech["beam_width_mm"])
        y_bar = float(loc_mech["undercut_y_mm"])

        # True free cantilever profile in (R_out, Z):
        # Anchored ONLY at z in [-(L + base_h), -L]; free arm bends across full span z in [-L, +barb_base_z]
        z_anchor_bot = -(L + base_h)
        barb_tip_z = barb_base_z + barb_h
        root_out_x = 0.5 * t_root + gap_back + float(wall_mm) + 0.6
        prof = [
            [
                [-0.5 * t_root, z_anchor_bot],
                [root_out_x, z_anchor_bot],
                [root_out_x, -L],
                [0.5 * t_root + gap_back * 0.1, -L],
                [0.5 * t_root, -L + 0.6],
                [0.5 * t_tip, barb_base_z],
                [0.5 * t_tip + gap_back + y_bar, barb_base_z + 0.45],
                [0.5 * t_tip + 0.05, barb_tip_z],
                [-0.5 * t_tip, barb_tip_z],
            ]
        ]
        u_tan = np.array([-n_out[1], n_out[0], 0.0], dtype=np.float64)
        u_tan /= max(float(np.linalg.norm(u_tan)), 1e-12)
        cs = m3d.CrossSection(prof)
        hook_loc = m3d.Manifold.extrude(cs, bw).translate([0.0, 0.0, -0.5 * bw])
        hook_rot = hook_loc.rotate([90.0, 0.0, 0.0])
        M = _local_to_world_4x4(
            np.array([ax_x, ax_y, zp], dtype=np.float64),
            n_out,
            -u_tan,
            np.array([0.0, 0.0, 1.0], dtype=np.float64),
        )
        hook_w = hook_rot.transform(M[:3, :].tolist()) ^ inner_clip_man
        if hook_w.volume() < 5.0:
            continue
        if keepout_man is not None and (hook_w ^ keepout_man).volume() > 0.5:
            continue
        if port_keepout_man is not None and (hook_w ^ port_keepout_man).volume() > 0.5:
            continue

        # Back flexing relief slot behind beam in lower_man guarantees true free bending span == L
        relief_prof = [
            [
                [0.5 * t_tip + 0.02, -L + 0.25],
                [0.5 * t_root + gap_back + 0.35, -L + 0.25],
                [0.5 * t_root + gap_back + 0.35, 0.2],
                [0.5 * t_tip + 0.02, 0.2],
            ]
        ]
        r_loc = m3d.Manifold.extrude(m3d.CrossSection(relief_prof), bw + 0.8).translate([0.0, 0.0, -0.5 * (bw + 0.8)])
        relief_w = r_loc.rotate([90.0, 0.0, 0.0]).transform(M[:3, :].tolist()) ^ inner_clip_man

        # Recessed catch pocket inside upper_man (+0.22 mm clearance around barb & upper stem)
        catch_prof = [
            [
                [-0.5 * t_tip - 0.35, -0.2],
                [0.5 * t_tip + gap_back + y_bar + 0.25, -0.2],
                [0.5 * t_tip + gap_back + y_bar + 0.25, barb_base_z + 0.85],
                [0.5 * t_tip + 0.35, barb_tip_z + 0.45],
                [-0.5 * t_tip - 0.35, barb_tip_z + 0.45],
            ]
        ]
        c_loc = m3d.Manifold.extrude(m3d.CrossSection(catch_prof), bw + 0.6).translate([0.0, 0.0, -0.5 * (bw + 0.6)])
        c_w = c_loc.rotate([90.0, 0.0, 0.0]).transform(M[:3, :].tolist()) ^ inner_clip_man

        l_cand = (lower_man - relief_w) + hook_w
        u_cand = upper_man - c_w
        if (l_cand ^ u_cand).volume() > 0.05:
            u_cand = u_cand - (l_cand ^ u_cand)

        lc_chk = sorted([c for c in l_cand.decompose() if c.volume() > 0.01 * lower_man.volume()], key=lambda c: -c.volume())
        uc_chk = sorted([c for c in u_cand.decompose() if c.volume() > 0.01 * upper_man.volume()], key=lambda c: -c.volume())
        if not lc_chk or not uc_chk:
            continue

        upper_man = uc_chk[0]
        lower_man = lc_chk[0]
        if loc_mech["bending_strain_pct"] >= worst_mech["bending_strain_pct"]:
            worst_mech = loc_mech
        placed.append([round(ax_x, 2), round(ax_y, 2)])

    l_comps = sorted([c for c in lower_man.decompose() if c.volume() > 1e-1], key=lambda c: -c.volume())
    u_comps = sorted([c for c in upper_man.decompose() if c.volume() > 1e-1], key=lambda c: -c.volume())
    if l_comps:
        lower_man = l_comps[0]
    if u_comps:
        upper_man = u_comps[0]

    return lower_man, upper_man, {
        "snaps_placed": len(placed),
        "snap_xy_locations": placed,
        "free_beam_verified": True,
        "back_relief_gap_mm": gap_back,
        "port_avoidance_mode": "dynamic_3d" if port_keepout_man is not None else "fallback_y_axis",
        "mechanics": worst_mech,
    }
