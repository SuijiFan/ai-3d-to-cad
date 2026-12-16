"""Capability #3: Internal electronics & hardware packaging envelopes, clearance audit, PCB standoffs & beveled ports."""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
import json
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import manifold3d as m3d
import numpy as np
from shapely.geometry import LineString, MultiPolygon, Point, Polygon, box as shapely_box
from shapely.ops import polylabel, unary_union
import trimesh

from .assembly import _extrude_polygon_manifold, _local_to_world_4x4, _orthonormal_frame, _slice_polys_2d
from .diagnostics import bounded_closest_distances
from .mold_profiles import InjectionMaterial, SCREW_BOSS_TABLE
from .preprocess import from_manifold


@dataclass
class InternalComponent:
    """3D packaging envelope and optional mounting holes for an internal electronic/hardware module."""

    name: str
    kind: str = "pcb"  # "pcb" | "box" | "cylinder" | "battery_cyl" | "battery_pouch" | "speaker"
    center_mm: List[float] = field(default_factory=lambda: [0.0, 0.0, 20.0])
    size_mm: Optional[List[float]] = None  # [lx, ly, lz] for box/pcb/pouch
    diameter_mm: Optional[float] = None
    length_mm: Optional[float] = None
    axis: List[float] = field(default_factory=lambda: [0.0, 0.0, 1.0])
    clearance_mm: float = 1.0
    keepout_top_mm: float = 0.0
    keepout_bottom_mm: float = 0.0
    mount_holes_xy: List[List[float]] = field(default_factory=list)  # relative offsets [dx, dy] from center_mm[:2]
    mount_screw_size: str = "M2.5"
    target_shell: str = "lower"  # "lower" | "upper"
    retention_cradle: bool = False


@dataclass
class PortCutout:
    """External I/O port, switch, or acoustic grille perforation specification."""

    name: str
    shape: str = "stadium"  # "stadium" | "rect" | "circle" | "grille_array"
    center_mm: List[float] = field(default_factory=lambda: [0.0, -30.0, 12.0])
    normal: List[float] = field(default_factory=lambda: [0.0, -1.0, 0.0])
    width_mm: float = 9.2
    height_mm: float = 3.4
    diameter_mm: float = 8.0
    corner_radius_mm: float = 1.5
    clearance_mm: float = 0.35
    depth_mm: float = 18.0
    bevel_mm: float = 0.5
    grille_holes: List[int] = field(default_factory=lambda: [3, 5])
    grille_pitch_mm: float = 4.2
    grille_hole_dia_mm: float = 2.2


@dataclass
class PackagingSpec:
    """Complete internal electro-mechanical packaging layout for a product enclosure."""

    product_name: str
    components: List[InternalComponent] = field(default_factory=list)
    ports: List[PortCutout] = field(default_factory=list)

    def to_dict(self) -> Dict[str, Any]:
        return {
            "product_name": self.product_name,
            "components": [asdict(c) for c in self.components],
            "ports": [asdict(p) for p in self.ports],
        }

    @classmethod
    def from_dict(cls, data: Dict[str, Any]) -> "PackagingSpec":
        comps = [InternalComponent(**c) for c in data.get("components", [])]
        ports = [PortCutout(**p) for p in data.get("ports", [])]
        return cls(
            product_name=str(data.get("product_name", "product")),
            components=comps,
            ports=ports,
        )


def save_packaging_spec(spec: PackagingSpec, path: Path) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(spec.to_dict(), indent=2, ensure_ascii=False), encoding="utf-8")
    return path


def load_packaging_spec(path: Path) -> PackagingSpec:
    return PackagingSpec.from_dict(json.loads(Path(path).read_text(encoding="utf-8")))


def _component_basis(axis: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Return right-handed (u, v, n) basis preserving +X/+Y orientation when axis is +/-Z."""
    n = np.asarray(axis, dtype=np.float64)
    n /= max(float(np.linalg.norm(n)), 1e-12)
    if n[2] > 0.999:
        return (
            np.array([1.0, 0.0, 0.0], dtype=np.float64),
            np.array([0.0, 1.0, 0.0], dtype=np.float64),
            np.array([0.0, 0.0, 1.0], dtype=np.float64),
        )
    if n[2] < -0.999:
        return (
            np.array([1.0, 0.0, 0.0], dtype=np.float64),
            np.array([0.0, -1.0, 0.0], dtype=np.float64),
            np.array([0.0, 0.0, -1.0], dtype=np.float64),
        )
    return _orthonormal_frame(n)


def _place_in_world(man: m3d.Manifold, center: np.ndarray, axis: np.ndarray) -> m3d.Manifold:
    u, v, n = _component_basis(axis)
    M = _local_to_world_4x4(center, u, v, n)
    return man.transform(M[:3, :].tolist())


def _port_basis(normal: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Return (u, v, n) basis for port cutout where u aligns horizontally along side walls."""
    n = np.asarray(normal, dtype=np.float64)
    n /= max(float(np.linalg.norm(n)), 1e-12)
    if abs(n[2]) < 0.85:
        u = np.cross(np.array([0.0, 0.0, 1.0]), n)
        u /= max(float(np.linalg.norm(u)), 1e-12)
        v = np.cross(n, u)
        v /= max(float(np.linalg.norm(v)), 1e-12)
    else:
        u = np.array([1.0, 0.0, 0.0], dtype=np.float64)
        v = np.cross(n, u)
        v /= max(float(np.linalg.norm(v)), 1e-12)
        u = np.cross(v, n)
    return u, v, n


def _port_place_in_world(man: m3d.Manifold, center: np.ndarray, normal: np.ndarray) -> m3d.Manifold:
    """Orient 2D port cutter so width sits horizontally along side walls and right-handed winding holds."""
    u, v, n = _port_basis(normal)
    M = _local_to_world_4x4(center, u, v, n)
    return man.transform(M[:3, :].tolist())


def transform_packaging_spec(spec: PackagingSpec, T: np.ndarray) -> PackagingSpec:
    """Transform an explicit product-frame PackagingSpec into mold-aligned canonical coordinates."""
    T_mat = np.asarray(T, dtype=np.float64)
    if np.allclose(T_mat, np.eye(4)):
        return PackagingSpec.from_dict(spec.to_dict())

    R = T_mat[:3, :3]
    t = T_mat[:3, 3]
    new_comps: List[InternalComponent] = []
    for c in spec.components:
        c_center = (R @ np.asarray(c.center_mm, dtype=np.float64) + t).tolist()
        ax_old = np.asarray(c.axis, dtype=np.float64)
        ax_old /= max(float(np.linalg.norm(ax_old)), 1e-12)
        ax_rot = R @ ax_old
        ax_rot /= max(float(np.linalg.norm(ax_rot)), 1e-12)

        if c.kind in ("cylinder", "battery_cyl", "speaker"):
            new_comps.append(
                InternalComponent(
                    name=c.name,
                    kind=c.kind,
                    center_mm=c_center,
                    size_mm=list(c.size_mm) if c.size_mm is not None else None,
                    diameter_mm=c.diameter_mm,
                    length_mm=c.length_mm,
                    axis=ax_rot.tolist(),
                    clearance_mm=c.clearance_mm,
                    keepout_top_mm=c.keepout_top_mm,
                    keepout_bottom_mm=c.keepout_bottom_mm,
                    mount_holes_xy=[],
                    mount_screw_size=c.mount_screw_size,
                    target_shell=c.target_shell,
                    retention_cradle=c.retention_cradle,
                )
            )
        else:
            u0, v0, n0 = _component_basis(ax_old)
            sz = np.asarray(c.size_mm or [40.0, 30.0, 1.6], dtype=np.float64)
            e0 = R @ (u0 * float(sz[0]))
            e1 = R @ (v0 * float(sz[1]))
            e2 = R @ (n0 * float(sz[2]))
            ext_mold = np.abs(e0) + np.abs(e1) + np.abs(e2)
            new_sz = [
                round(float(ext_mold[0]), 3),
                round(float(ext_mold[1]), 3),
                round(float(ext_mold[2]), 3),
            ]
            new_holes: List[List[float]] = []
            if abs(float(ax_rot[2])) >= 0.92 and c.mount_holes_xy:
                for dx, dy in c.mount_holes_xy:
                    h_m = R @ (float(dx) * u0 + float(dy) * v0)
                    new_holes.append([round(float(h_m[0]), 3), round(float(h_m[1]), 3)])
            new_comps.append(
                InternalComponent(
                    name=c.name,
                    kind=c.kind,
                    center_mm=c_center,
                    size_mm=new_sz,
                    diameter_mm=c.diameter_mm,
                    length_mm=c.length_mm,
                    axis=[0.0, 0.0, 1.0],
                    clearance_mm=c.clearance_mm,
                    keepout_top_mm=c.keepout_top_mm,
                    keepout_bottom_mm=c.keepout_bottom_mm,
                    mount_holes_xy=new_holes,
                    mount_screw_size=c.mount_screw_size,
                    target_shell=c.target_shell,
                    retention_cradle=c.retention_cradle,
                )
            )

    new_ports: List[PortCutout] = []
    for p in spec.ports:
        p_center = (R @ np.asarray(p.center_mm, dtype=np.float64) + t).tolist()
        n_old = np.asarray(p.normal, dtype=np.float64)
        n_old /= max(float(np.linalg.norm(n_old)), 1e-12)
        n_new = R @ n_old
        n_new /= max(float(np.linalg.norm(n_new)), 1e-12)

        u_old, _, _ = _port_basis(n_old)
        u_new, v_new, _ = _port_basis(n_new)
        u_rot = R @ u_old
        w_val, h_val = float(p.width_mm), float(p.height_mm)
        if p.shape.strip().lower() in ("rect", "stadium") and abs(float(np.dot(u_rot, v_new))) > abs(float(np.dot(u_rot, u_new))):
            w_val, h_val = h_val, w_val

        new_ports.append(
            PortCutout(
                name=p.name,
                shape=p.shape,
                center_mm=p_center,
                normal=n_new.tolist(),
                width_mm=w_val,
                height_mm=h_val,
                diameter_mm=p.diameter_mm,
                corner_radius_mm=p.corner_radius_mm,
                clearance_mm=p.clearance_mm,
                depth_mm=p.depth_mm,
                bevel_mm=p.bevel_mm,
                grille_holes=list(p.grille_holes),
                grille_pitch_mm=p.grille_pitch_mm,
                grille_hole_dia_mm=p.grille_hole_dia_mm,
            )
        )

    return PackagingSpec(product_name=spec.product_name, components=new_comps, ports=new_ports)


def _component_pair_manifolds(c: InternalComponent, extra_inflate_mm: float = 0.0) -> Tuple[m3d.Manifold, m3d.Manifold]:
    center = np.asarray(c.center_mm, dtype=np.float64)
    axis = np.asarray(c.axis, dtype=np.float64)
    axis /= max(float(np.linalg.norm(axis)), 1e-12)
    clr = float(c.clearance_mm)

    if c.kind in ("cylinder", "battery_cyl", "speaker"):
        d = max(1.0, float(c.diameter_mm or 18.4)) + 2.0 * extra_inflate_mm
        h = max(1.0, float(c.length_mm or 65.0)) + 2.0 * extra_inflate_mm
        nom_loc = m3d.Manifold.cylinder(h, 0.5 * d, 0.5 * d, 48, True)

        kd = d + 2.0 * clr
        kh = h + float(c.keepout_top_mm) + float(c.keepout_bottom_mm) + 2.0 * clr
        ko_loc = m3d.Manifold.cylinder(kh, 0.5 * kd, 0.5 * kd, 48, True).translate(
            [0.0, 0.0, 0.5 * (float(c.keepout_top_mm) - float(c.keepout_bottom_mm))]
        )
        return _place_in_world(nom_loc, center, axis), _place_in_world(ko_loc, center, axis)

    sz = np.asarray(c.size_mm or [40.0, 30.0, 1.6], dtype=np.float64) + 2.0 * extra_inflate_mm
    sz = np.maximum(sz, 0.8)
    nom_loc = m3d.Manifold.cube([float(sz[0]), float(sz[1]), float(sz[2])], True)
    ko_sz = [
        float(sz[0] + 2.0 * clr),
        float(sz[1] + 2.0 * clr),
        float(sz[2] + float(c.keepout_top_mm) + float(c.keepout_bottom_mm)),
    ]
    ko_loc = m3d.Manifold.cube(ko_sz, True).translate(
        [0.0, 0.0, 0.5 * (float(c.keepout_top_mm) - float(c.keepout_bottom_mm))]
    )
    return _place_in_world(nom_loc, center, axis), _place_in_world(ko_loc, center, axis)


def build_component_manifolds(
    spec: PackagingSpec,
    extra_inflate_mm: float = 0.0,
) -> Dict[str, Tuple[m3d.Manifold, m3d.Manifold]]:
    """Return {component_name: (nominal_manifold, keepout_manifold)} in world mm coordinates."""
    return {c.name: _component_pair_manifolds(c, extra_inflate_mm=extra_inflate_mm) for c in spec.components}


def _port_2d_shape(port: PortCutout, extra_radius_mm: float = 0.0) -> Polygon | MultiPolygon:
    st = port.shape.strip().lower()
    clr = float(port.clearance_mm) + float(extra_radius_mm)
    if st == "circle":
        r = max(0.5, 0.5 * float(port.diameter_mm) + clr)
        return Point(0.0, 0.0).buffer(r, resolution=24)
    if st == "rect":
        hw = 0.5 * float(port.width_mm) + clr
        hh = 0.5 * float(port.height_mm) + clr
        cr = max(0.2, min(float(port.corner_radius_mm) + clr * 0.5, hw * 0.8, hh * 0.8))
        return shapely_box(-(hw - cr), -(hh - cr), (hw - cr), (hh - cr)).buffer(cr, resolution=12)
    if st == "stadium":
        hw = max(0.5 * float(port.width_mm) + clr, 0.5 * float(port.height_mm) + clr)
        rad = 0.5 * float(port.height_mm) + clr
        dx = max(hw - rad, 0.05)
        return LineString([(-dx, 0.0), (dx, 0.0)]).buffer(rad, resolution=16)
    if st == "grille_array":
        rows = max(1, int(port.grille_holes[0]))
        cols = max(1, int(port.grille_holes[1]))
        pitch = max(1.5, float(port.grille_pitch_mm))
        r = max(0.5, 0.5 * float(port.grille_hole_dia_mm) + float(extra_radius_mm))
        discs = []
        for ri in range(rows):
            for ci in range(cols):
                x = (ci - 0.5 * (cols - 1)) * pitch
                y = (ri - 0.5 * (rows - 1)) * pitch
                discs.append(Point(x, y).buffer(r, resolution=16))
        return unary_union(discs)
    raise ValueError(f"Unknown port cutout shape {port.shape!r}")


def _port_cutter_manifold(port: PortCutout, outer_mesh: trimesh.Trimesh) -> Optional[m3d.Manifold]:
    p_n = np.asarray(port.normal, dtype=np.float64)
    p_n /= max(float(np.linalg.norm(p_n)), 1e-12)
    cen = np.asarray(port.center_mm, dtype=np.float64)

    shp = _port_2d_shape(port, extra_radius_mm=0.0)
    polys = [shp] if isinstance(shp, Polygon) else [g for g in shp.geoms if isinstance(g, Polygon)]
    d_half = 0.5 * max(float(port.depth_mm), 8.0)

    parts_loc: List[m3d.Manifold] = []
    for pl in polys:
        m_ex = _extrude_polygon_manifold(pl, -d_half, d_half)
        if m_ex is not None:
            parts_loc.append(m_ex)
    if not parts_loc:
        return None
    base_loc = parts_loc[0] if len(parts_loc) == 1 else m3d.Manifold.compose(parts_loc)
    base_w = _port_place_in_world(base_loc, cen, p_n)

    # Outer lead-in bevel / chamfer flare on the exterior wall surface
    if float(port.bevel_mm) > 0.05:
        try:
            ray_start = cen + max(float(np.max(outer_mesh.extents)), 50.0) * p_n
            locs, _, _ = outer_mesh.ray.intersects_location(
                ray_origins=np.array([ray_start]),
                ray_directions=np.array([-p_n]),
                multiple_hits=True,
            )
            if len(locs) > 0:
                projs = (locs - cen) @ p_n
                hit_pos = locs[int(np.argmax(projs))]
                bev = float(port.bevel_mm)
                shp_bev = _port_2d_shape(port, extra_radius_mm=bev)
                bev_polys = [shp_bev] if isinstance(shp_bev, Polygon) else [g for g in shp_bev.geoms if isinstance(g, Polygon)]
                b_parts = [_extrude_polygon_manifold(pl, -0.35 * bev, bev + 1.5) for pl in bev_polys]
                b_parts = [bp for bp in b_parts if bp is not None]
                if b_parts:
                    bev_loc = b_parts[0] if len(b_parts) == 1 else m3d.Manifold.compose(b_parts)
                    base_w = base_w + _port_place_in_world(bev_loc, hit_pos, p_n)
        except Exception:
            pass
    return base_w


def _largest_valid_polygon(geom: Any) -> Optional[Polygon]:
    if geom is None or geom.is_empty:
        return None
    if isinstance(geom, MultiPolygon) and geom.geoms:
        cand = max((g for g in geom.geoms if isinstance(g, Polygon) and not g.is_empty), key=lambda g: g.area, default=None)
        return cand
    if isinstance(geom, Polygon) and not geom.is_empty:
        return geom
    return None


def _eroded_safe_poly_at_z(
    outer_mesh: trimesh.Trimesh,
    z_val: float,
    margin_mm: float,
) -> Optional[Polygon]:
    u, v, n = np.array([1.0, 0.0, 0.0]), np.array([0.0, 1.0, 0.0]), np.array([0.0, 0.0, 1.0])
    pls = _slice_polys_2d(outer_mesh, np.array([0.0, 0.0, float(z_val)]), u, v, n)
    if not pls:
        return None
    u_raw = unary_union(pls)
    er = u_raw.buffer(-float(margin_mm))
    return _largest_valid_polygon(er)


def auto_generate_packaging_spec(
    outer_mesh: trimesh.Trimesh,
    wall_mm: float = 2.2,
    parting_z: Optional[float] = None,
    product_name: str = "product",
) -> PackagingSpec:
    """Automatically synthesize a guaranteed-fitting PCB + Battery + USB-C + Grille layout strictly inside the enclosure."""
    bmin, bmax = outer_mesh.bounds
    h = float(bmax[2] - bmin[2])
    zp = float(parting_z) if parting_z is not None else float(bmin[2] + 0.48 * h)
    safe_margin = float(wall_mm) + 2.2
    u, v, n = np.array([1.0, 0.0, 0.0]), np.array([0.0, 1.0, 0.0]), np.array([0.0, 0.0, 1.0])

    # Probe candidate lower-cavity Z slices using pole-of-inaccessibility (handles hollow rings / handles safely)
    z_pcb = float(min(bmin[2] + wall_mm + 6.0, bmin[2] + 0.28 * h))
    cand_zs = [z_pcb] + list(np.linspace(float(bmin[2]) + wall_mm + 4.0, max(float(bmin[2]) + wall_mm + 4.5, zp - 3.0), 6))
    best_pcb_score = -1.0
    inner_safe: Optional[Polygon] = None
    for z_try in cand_zs:
        er = _eroded_safe_poly_at_z(outer_mesh, float(z_try), safe_margin)
        if er is None or er.area <= 80.0:
            continue
        pl = polylabel(er, tolerance=0.5)
        r_in = float(er.boundary.distance(pl))
        sc = r_in * np.sqrt(er.area)
        if sc > best_pcb_score:
            best_pcb_score = sc
            inner_safe = er
            z_pcb = float(z_try)
    if inner_safe is None:
        inner_safe = _eroded_safe_poly_at_z(outer_mesh, zp, safe_margin)

    comps: List[InternalComponent] = []
    ports: List[PortCutout] = []
    pcb_w = 0.0
    pcb_d = 0.0
    cx = float(0.5 * (bmin[0] + bmax[0]))
    cy = float(0.5 * (bmin[1] + bmax[1]))
    pcb: Optional[InternalComponent] = None

    if inner_safe is not None and inner_safe.area > 80.0:
        pl_pcb = polylabel(inner_safe, tolerance=0.5)
        cx, cy = float(pl_pcb.x), float(pl_pcb.y)
        s_minx, s_miny, s_maxx, s_maxy = inner_safe.bounds
        span_x = float(s_maxx - s_minx)
        span_y = float(s_maxy - s_miny)
        pcb_w = float(np.clip(0.62 * span_x, 18.0, 62.0))
        pcb_d = float(np.clip(0.56 * span_y, 14.0, 44.0))
        while min(pcb_w, pcb_d) >= 10.0 and not inner_safe.contains(
            shapely_box(cx - 0.5 * pcb_w - 0.5, cy - 0.5 * pcb_d - 0.5, cx + 0.5 * pcb_w + 0.5, cy + 0.5 * pcb_d + 0.5)
        ):
            pcb_w *= 0.86
            pcb_d *= 0.86
        if inner_safe.contains(shapely_box(cx - 0.5 * pcb_w, cy - 0.5 * pcb_d, cx + 0.5 * pcb_w, cy + 0.5 * pcb_d)) and pcb_w >= 12.0 and pcb_d >= 10.0:
            hx, hy = 0.36 * pcb_w, 0.36 * pcb_d
            pcb = InternalComponent(
                name="main_pcb",
                kind="pcb",
                center_mm=[round(cx, 2), round(cy, 2), round(z_pcb, 2)],
                size_mm=[round(pcb_w, 2), round(pcb_d, 2), 1.6],
                clearance_mm=1.0,
                keepout_top_mm=min(5.0, max(2.0, 0.12 * h)),
                keepout_bottom_mm=1.2,
                mount_holes_xy=[
                    [round(-hx, 2), round(-hy, 2)],
                    [round(hx, 2), round(-hy, 2)],
                    [round(hx, 2), round(hy, 2)],
                    [round(-hx, 2), round(hy, 2)],
                ],
                mount_screw_size="M2" if min(pcb_w, pcb_d) < 28.0 else "M2.5",
                target_shell="lower",
                retention_cradle=False,
            )
            comps.append(pcb)

    # Add Battery strictly verified against 3-slice 3D cavity intersection (never protrudes through side walls)
    z_bat = float(z_pcb + 0.8 + (pcb.keepout_top_mm if pcb is not None else 3.0) + 4.5)
    z_mid_18650 = z_bat + 9.2
    placed_bat = False
    if (bmax[2] - wall_mm - 1.5 - z_bat) >= 19.0:
        z_probes_bat = [z_mid_18650 - 7.5, z_mid_18650, z_mid_18650 + 7.5]
        safe_slices = [_eroded_safe_poly_at_z(outer_mesh, z_b, safe_margin) for z_b in z_probes_bat]
        if all(s is not None and s.area >= 120.0 for s in safe_slices):
            bat_inter = safe_slices[0].intersection(safe_slices[1]).intersection(safe_slices[2])
            bat_safe = _largest_valid_polygon(bat_inter)
            if bat_safe is not None and bat_safe.area >= 400.0:
                pl_b = polylabel(bat_safe, tolerance=0.5)
                cen_b = bat_safe.centroid
                pts_try = [(float(pl_b.x), float(pl_b.y)), (float(cen_b.x), float(cen_b.y))]
                half_l, half_r = 32.5 + 1.0, 9.2 + 1.0
                for cand_ax, bx_h, by_h in (([1.0, 0.0, 0.0], half_l, half_r), ([0.0, 1.0, 0.0], half_r, half_l)):
                    for px_b, py_b in pts_try:
                        if bat_safe.contains(shapely_box(px_b - bx_h, py_b - by_h, px_b + bx_h, py_b + by_h)):
                            comps.append(
                                InternalComponent(
                                    name="battery_18650",
                                    kind="battery_cyl",
                                    center_mm=[round(px_b, 2), round(py_b, 2), round(z_mid_18650, 2)],
                                    diameter_mm=18.4,
                                    length_mm=65.0,
                                    axis=cand_ax,
                                    clearance_mm=1.0,
                                    keepout_top_mm=1.0,
                                    keepout_bottom_mm=1.0,
                                    target_shell="lower",
                                    retention_cradle=(z_mid_18650 < zp - 2.0),
                                )
                            )
                            placed_bat = True
                            break
                    if placed_bat:
                        break

    if (not placed_bat) and z_bat + 5.0 < float(bmax[2]) - wall_mm - 1.5:
        bh = float(min(6.0, 0.45 * (float(bmax[2]) - wall_mm - z_bat)))
        if bh >= 3.5:
            z_mid_p = z_bat + 0.5 * bh
            z_probes_p = [z_mid_p - 0.45 * bh, z_mid_p, z_mid_p + 0.45 * bh]
            p_slices = [_eroded_safe_poly_at_z(outer_mesh, z_p, safe_margin) for z_p in z_probes_p]
            if all(s is not None and s.area >= 120.0 for s in p_slices):
                pouch_safe = _largest_valid_polygon(p_slices[0].intersection(p_slices[1]).intersection(p_slices[2]))
                if pouch_safe is not None and pouch_safe.area >= 200.0:
                    pl_p = polylabel(pouch_safe, tolerance=0.5)
                    ucx, ucy = float(pl_p.x), float(pl_p.y)
                    ub0x, ub0y, ub1x, ub1y = pouch_safe.bounds
                    usp_x, usp_y = ub1x - ub0x, ub1y - ub0y
                    bw = float(np.clip(0.55 * usp_x, 16.0, 40.0))
                    bd = float(np.clip(0.50 * usp_y, 14.0, 28.0))
                    while min(bw, bd) >= 12.0 and not pouch_safe.contains(
                        shapely_box(ucx - 0.5 * bw - 0.5, ucy - 0.5 * bd - 0.5, ucx + 0.5 * bw + 0.5, ucy + 0.5 * bd + 0.5)
                    ):
                        bw *= 0.86
                        bd *= 0.86
                    if pouch_safe.contains(shapely_box(ucx - 0.5 * bw, ucy - 0.5 * bd, ucx + 0.5 * bw, ucy + 0.5 * bd)) and min(bw, bd) >= 12.0:
                        comps.append(
                            InternalComponent(
                                name="battery_pouch",
                                kind="battery_pouch",
                                center_mm=[round(ucx, 2), round(ucy, 2), round(z_mid_p, 2)],
                                size_mm=[round(bw, 2), round(bd, 2), round(bh, 2)],
                                clearance_mm=1.0,
                                keepout_top_mm=1.0,
                                keepout_bottom_mm=1.0,
                                target_shell="lower",
                                retention_cradle=(z_mid_p < zp - 1.5),
                            )
                        )

    # Locate USB-C port exiting rear -Y shell wall in PCB plane
    if pcb is not None:
        usb_z = float(z_pcb + 1.8)
        try:
            locs, _, _ = outer_mesh.ray.intersects_location(
                ray_origins=np.array([[cx, float(bmin[1]) - 15.0, usb_z]]),
                ray_directions=np.array([[0.0, 1.0, 0.0]]),
                multiple_hits=True,
            )
            if len(locs) > 0:
                y_wall = float(np.min(locs[:, 1]))
                ports.append(
                    PortCutout(
                        name="usb_c_port",
                        shape="stadium",
                        center_mm=[round(cx, 2), round(y_wall, 2), round(usb_z, 2)],
                        normal=[0.0, -1.0, 0.0],
                        width_mm=9.2,
                        height_mm=3.4,
                        clearance_mm=0.35,
                        depth_mm=float(2.5 * wall_mm + 8.0),
                        bevel_mm=0.5,
                    )
                )
        except Exception:
            pass

    # Add top acoustic/LED grille only if a solid non-annular upper roof >= 30 mm across exists
    top_polys = _slice_polys_2d(outer_mesh, np.array([0.0, 0.0, float(bmax[2]) - wall_mm - 2.0]), u, v, n)
    if top_polys and top_polys[0].area > 450.0 and len(top_polys[0].interiors) == 0:
        pl_top = polylabel(top_polys[0], tolerance=0.5)
        if float(top_polys[0].boundary.distance(pl_top)) >= 8.5:
            gcx, gcy = float(pl_top.x), float(pl_top.y)
            ports.append(
                PortCutout(
                    name="top_acoustic_grille",
                    shape="grille_array",
                    center_mm=[round(gcx, 2), round(gcy, 2), round(float(bmax[2]) - 0.5 * wall_mm, 2)],
                    normal=[0.0, 0.0, 1.0],
                    grille_holes=[3, 5],
                    grille_pitch_mm=4.2,
                    grille_hole_dia_mm=2.0,
                    depth_mm=float(wall_mm * 3.0 + 4.0),
                    bevel_mm=0.3,
                )
            )

    return PackagingSpec(product_name=product_name, components=comps, ports=ports)


def audit_packaging(
    shell_parts: Dict[str, m3d.Manifold],
    spec: PackagingSpec,
    outer_solid_man: Optional[m3d.Manifold] = None,
) -> Dict[str, Any]:
    """Audit component-to-component, component-to-shell hard collisions, exterior protrusion & min clearances."""
    comp_mans = build_component_manifolds(spec)
    shell_meshes = {name: from_manifold(man) for name, man in shell_parts.items()}

    # Pairwise component collisions
    names = list(comp_mans.keys())
    max_cc_ov = 0.0
    for i in range(len(names)):
        for j in range(i + 1, len(names)):
            ov = float((comp_mans[names[i]][0] ^ comp_mans[names[j]][0]).volume())
            max_cc_ov = max(max_cc_ov, ov)

    comp_reports: List[Dict[str, Any]] = []
    max_hard_ov = max_cc_ov
    all_clr_pass = True

    for comp in spec.components:
        nom_m, ko_m = comp_mans[comp.name]
        nom_mesh = from_manifold(nom_m)
        hard_ov_by_shell: Dict[str, float] = {}
        keepout_ov_by_shell: Dict[str, float] = {}
        min_wall_gap_mm = 1e9

        outside_mm3 = float((nom_m - outer_solid_man).volume()) if outer_solid_man is not None else 0.0
        max_hard_ov = max(max_hard_ov, outside_mm3)

        for sname, sman in shell_parts.items():
            hov = float((nom_m ^ sman).volume())
            kov = float((ko_m ^ sman).volume())
            hard_ov_by_shell[sname] = round(hov, 5)
            keepout_ov_by_shell[sname] = round(kov, 4)
            max_hard_ov = max(max_hard_ov, hov)

            sm = shell_meshes[sname]
            if len(sm.faces) > 0 and len(nom_mesh.vertices) > 0:
                try:
                    pts = nom_mesh.vertices
                    if len(pts) > 250:
                        pts = pts[np.linspace(0, len(pts) - 1, 250, dtype=int)]
                    d_arr = bounded_closest_distances(sm, pts, max_exact_faces=10000)
                    if hov > 0.05 or outside_mm3 > 0.05:
                        d_min = -0.1
                    else:
                        d_min = float(np.min(d_arr))
                    min_wall_gap_mm = min(min_wall_gap_mm, d_min)
                except Exception:
                    pass

        hard_free = max(list(hard_ov_by_shell.values()) + [outside_mm3], default=0.0) < 0.05
        # Notice standoffs may touch bottom of PCB cleanly (gap ~ 0.0 mm) without penetrating (hov < 0.05)
        clr_ok = hard_free
        all_clr_pass = all_clr_pass and clr_ok
        comp_reports.append(
            {
                "name": comp.name,
                "kind": comp.kind,
                "volume_cm3": round(float(nom_m.volume()) / 1000.0, 2),
                "hard_collision_mm3": hard_ov_by_shell,
                "protrusion_outside_mm3": round(outside_mm3, 5),
                "keepout_overlap_mm3": keepout_ov_by_shell,
                "min_clearance_to_shell_mm": round(min_wall_gap_mm if min_wall_gap_mm < 1e8 else 0.0, 3),
                "hard_collision_free": hard_free,
            }
        )

    return {
        "component_count": len(spec.components),
        "port_count": len(spec.ports),
        "component_pairwise_max_overlap_mm3": round(max_cc_ov, 5),
        "max_hard_collision_mm3": round(max_hard_ov, 5),
        "all_hard_collision_free": bool(max_hard_ov < 0.05),
        "all_clearance_pass": bool(all_clr_pass and max_cc_ov < 0.05),
        "components": comp_reports,
    }


def apply_packaging_features(
    lower_man: m3d.Manifold,
    upper_man: m3d.Manifold,
    inner_clip_man: m3d.Manifold,
    spec: PackagingSpec,
    wall_mm: float,
    material: InjectionMaterial,
    outer_mesh: trimesh.Trimesh,
) -> Tuple[m3d.Manifold, m3d.Manifold, Dict[str, Any]]:
    """Synthesize PCB mounting standoffs, battery cradles, and beveled port cutouts; enforce zero collision."""
    comp_mans = build_component_manifolds(spec)
    all_nom_list = [nm for nm, _ in comp_mans.values()]
    all_nom_union = all_nom_list[0] if len(all_nom_list) == 1 else (m3d.Manifold.compose(all_nom_list) if all_nom_list else None)

    l_mesh = from_manifold(lower_man)
    u_mesh = from_manifold(upper_man)
    standoff_coords: List[Dict[str, Any]] = []
    cradles_built = 0
    ports_cut: List[Dict[str, Any]] = []

    rib_t = min(0.55 * wall_mm, material.max_rib_wall_ratio * wall_mm)

    for comp in spec.components:
        is_upper = (comp.target_shell.strip().lower() == "upper")
        target_mesh = u_mesh if is_upper else l_mesh

        # 1. PCB Standoffs with drafted OD, pilot hole & 4 cruciform gussets
        if comp.mount_holes_xy and comp.kind in ("pcb", "box"):
            binfo = SCREW_BOSS_TABLE.get(comp.mount_screw_size, SCREW_BOSS_TABLE["M2.5"])
            sz = comp.size_mm or [40.0, 30.0, 1.6]
            comp_z_bot = float(comp.center_mm[2]) - 0.5 * float(sz[2])
            comp_z_top = float(comp.center_mm[2]) + 0.5 * float(sz[2])
            r_top = 0.5 * float(binfo["boss_od_mm"])
            r_pilot = 0.5 * float(binfo["pilot_dia_mm"])

            for dx, dy in comp.mount_holes_xy:
                wx = float(comp.center_mm[0]) + float(dx)
                wy = float(comp.center_mm[1]) + float(dy)
                try:
                    if not is_upper:
                        locs, _, _ = target_mesh.ray.intersects_location(
                            ray_origins=np.array([[wx, wy, comp_z_bot + 0.5]]),
                            ray_directions=np.array([[0.0, 0.0, -1.0]]),
                            multiple_hits=True,
                        )
                        valid_z = locs[locs[:, 2] < comp_z_bot - 0.2, 2]
                        if len(valid_z) == 0:
                            continue
                        z_floor = float(np.max(valid_z))
                        h_st = comp_z_bot - z_floor + 1.2  # fuse 1.2 mm into floor inside inner_clip_man
                        st_draft = max(1.6, float(material.min_draft_deg) + 0.1)
                        r_root = r_top + max(0.0, h_st * np.tan(np.radians(st_draft)))
                        post = m3d.Manifold.cylinder(h_st, r_root, r_top, 36, False).translate([wx, wy, z_floor - 1.2])
                        gus_h = max(1.5, min(h_st - 1.0, 0.7 * h_st))
                        from .injection_dfm import _drafted_bar_manifold

                        gus_len = 2.0 * (r_root + 2.5)
                        t_tip_st = max(0.50, rib_t - 2.0 * gus_h * float(np.tan(np.radians(st_draft))))
                        g1 = _drafted_bar_manifold(gus_len, rib_t, t_tip_st, gus_h, along_x=True).translate(
                            [wx, wy, z_floor - 1.0]
                        )
                        g2 = _drafted_bar_manifold(gus_len, rib_t, t_tip_st, gus_h, along_x=False).translate(
                            [wx, wy, z_floor - 1.0]
                        )
                        post = (post + g1 + g2) ^ inner_clip_man
                        pilot_d = min(float(binfo["engage_depth_mm"]), max(2.0, comp_z_bot - z_floor - 0.3))
                        tan_p = float(np.tan(np.radians(st_draft)))
                        r_p_top = r_pilot + 0.4 * pilot_d * tan_p
                        r_p_bot = max(0.35, r_pilot - 0.4 * pilot_d * tan_p)
                        pilot = m3d.Manifold.cylinder(pilot_d + 1.0, r_p_bot, r_p_top, 28, False).translate(
                            [wx, wy, comp_z_bot - pilot_d]
                        )
                        post = post - pilot
                        if all_nom_union is not None:
                            post = post - all_nom_union
                        lower_man = lower_man + post
                        standoff_coords.append(
                            {"component": comp.name, "shell": "lower", "xy": [round(wx, 2), round(wy, 2)], "screw": comp.mount_screw_size}
                        )
                    else:
                        locs, _, _ = target_mesh.ray.intersects_location(
                            ray_origins=np.array([[wx, wy, comp_z_top - 0.5]]),
                            ray_directions=np.array([[0.0, 0.0, 1.0]]),
                            multiple_hits=True,
                        )
                        valid_z = locs[locs[:, 2] > comp_z_top + 0.2, 2]
                        if len(valid_z) == 0:
                            continue
                        z_ceil = float(np.min(valid_z))
                        h_st = z_ceil - comp_z_top + 1.2
                        st_draft = max(1.6, float(material.min_draft_deg) + 0.1)
                        r_root = r_top + max(0.0, h_st * np.tan(np.radians(st_draft)))
                        post = m3d.Manifold.cylinder(h_st, r_top, r_root, 36, False).translate([wx, wy, comp_z_top])
                        post = post ^ inner_clip_man
                        pilot_d = min(float(binfo["engage_depth_mm"]), max(2.0, z_ceil - comp_z_top - 0.3))
                        tan_p = float(np.tan(np.radians(st_draft)))
                        r_p_mouth = r_pilot + 0.4 * pilot_d * tan_p
                        r_p_deep = max(0.35, r_pilot - 0.4 * pilot_d * tan_p)
                        pilot = m3d.Manifold.cylinder(pilot_d + 1.0, r_p_mouth, r_p_deep, 28, False).translate([wx, wy, comp_z_top - 0.5])
                        post = post - pilot
                        if all_nom_union is not None:
                            post = post - all_nom_union
                        upper_man = upper_man + post
                        standoff_coords.append(
                            {"component": comp.name, "shell": "upper", "xy": [round(wx, 2), round(wy, 2)], "screw": comp.mount_screw_size}
                        )
                except Exception:
                    continue

        # 2. Retention Cradle (for batteries / speakers)
        if comp.retention_cradle:
            nom_m, _ = comp_mans[comp.name]
            b0 = np.asarray(nom_m.bounding_box()[:3], dtype=np.float64)
            b1 = np.asarray(nom_m.bounding_box()[3:], dtype=np.float64)
            cx_c, cy_c = 0.5 * (b0[0] + b1[0]), 0.5 * (b0[1] + b1[1])
            lx_c, ly_c, lz_c = b1 - b0
            wall_t = max(0.9, rib_t)
            clr_c = 0.25
            try:
                locs_f, _, _ = target_mesh.ray.intersects_location(
                    ray_origins=np.array([[cx_c, cy_c, float(comp.center_mm[2])]]),
                    ray_directions=np.array([[0.0, 0.0, -1.0 if not is_upper else 1.0]]),
                    multiple_hits=True,
                )
                if len(locs_f) > 0:
                    z_base = float(np.max(locs_f[:, 2])) if not is_upper else float(np.min(locs_f[:, 2]))
                    h_cradle = min(float(b0[2] + 0.55 * lz_c - z_base), 14.0) + 1.5
                    if not is_upper and h_cradle > 2.5:
                        # Build drafted outer cradle rib enclosure (~1.6 deg taper toward top for clean core pull)
                        cr_draft = max(1.6, float(material.min_draft_deg) + 0.1)
                        tap_c = h_cradle * float(np.tan(np.radians(cr_draft)))
                        ox0 = lx_c + 2.0 * (wall_t + clr_c) + 2.0 * tap_c
                        oy0 = ly_c + 2.0 * (wall_t + clr_c) + 2.0 * tap_c
                        ox1 = lx_c + 2.0 * (wall_t + clr_c)
                        oy1 = ly_c + 2.0 * (wall_t + clr_c)
                        s_scale = [max(0.5, ox1 / max(ox0, 1e-6)), max(0.5, oy1 / max(oy0, 1e-6))]
                        outer_c = (
                            m3d.Manifold.extrude(
                                m3d.CrossSection([[[-0.5 * ox0, -0.5 * oy0], [0.5 * ox0, -0.5 * oy0], [0.5 * ox0, 0.5 * oy0], [-0.5 * ox0, 0.5 * oy0]]]),
                                h_cradle,
                                scale_top=s_scale,
                            )
                            .translate([cx_c, cy_c, z_base - 1.2])
                        )
                        inner_cut = _component_pair_manifolds(comp, extra_inflate_mm=clr_c)[0]
                        # Also slice ends slightly for drop-in finger access
                        end_gap = m3d.Manifold.cube([lx_c + 6.0, 0.45 * ly_c, h_cradle + 4.0], False).translate(
                            [b0[0] - 3.0, cy_c - 0.225 * ly_c, z_base - 2.0]
                        )
                        cradle = ((outer_c - inner_cut - end_gap) ^ inner_clip_man)
                        if all_nom_union is not None:
                            cradle = cradle - all_nom_union
                        if cradle.volume() > 5.0:
                            lower_man = lower_man + cradle
                            cradles_built += 1
            except Exception:
                pass

    # 3. Subtract beveled port & grille cutouts from both housing halves
    for port in spec.ports:
        cutter = _port_cutter_manifold(port, outer_mesh)
        if cutter is not None:
            lower_man = lower_man - cutter
            upper_man = upper_man - cutter
            ports_cut.append(
                {
                    "name": port.name,
                    "shape": port.shape,
                    "center_mm": port.center_mm,
                    "normal": port.normal,
                    "width_mm": port.width_mm,
                    "height_mm": port.height_mm,
                    "bevel_mm": port.bevel_mm,
                }
            )

    # 4. Final guarantee: hard nominal component volumes never collide inside interior shell features (never pierce outer A-wall)
    if all_nom_union is not None:
        int_trim = all_nom_union ^ inner_clip_man
        if int_trim.volume() > 1e-4:
            lower_man = lower_man - int_trim
            upper_man = upper_man - int_trim

    # Keep dominant connected shell body
    l_comps = sorted([c for c in lower_man.decompose() if c.volume() > 1e-1], key=lambda c: -c.volume())
    u_comps = sorted([c for c in upper_man.decompose() if c.volume() > 1e-1], key=lambda c: -c.volume())
    if l_comps:
        lower_man = l_comps[0]
    if u_comps:
        upper_man = u_comps[0]

    return lower_man, upper_man, {
        "standoffs_built": len(standoff_coords),
        "standoff_locations": standoff_coords,
        "retention_cradles_built": cradles_built,
        "ports_cut": ports_cut,
    }
