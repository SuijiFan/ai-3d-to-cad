"""Automatic geometric part proposals and product-specific manufacturing recipes.

Explicit recipes expect +Z up and centered XY. Print-only seams can subdivide
oversized parts independently of the manufacturing part boundaries.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

import manifold3d as m3d
import numpy as np
from shapely.geometry import MultiPolygon, Polygon
import trimesh

from .preprocess import from_manifold, to_manifold


PRODUCT_TYPES: Tuple[str, ...] = (
    "power_tool",
    "cantilever_lamp",
    "bottle_diffuser",
    "safety_helmet",
    "docking_station",
    "figurine",
    "toy_tumbler",
    "over_ear_headphones",
    "desktop_enclosure",
    "espresso_machine",
    "hair_dryer",
    "handheld_console",
    "perforated_lamp",
    "electric_kettle",
    "tws_cradle",
    "generic",
)


@dataclass
class ProductionPart:
    """Single semantically meaningful part in a production BOM split."""

    part_id: str
    name: str
    role: str
    material: str
    process: str
    mesh: trimesh.Trimesh
    pull_axis: Tuple[float, float, float] = (0.0, 0.0, 1.0)
    track_d_eligible: bool = True
    enclosure_group: Optional[str] = None
    print_only_seams: List[Dict[str, Any]] = field(default_factory=list)


@dataclass
class ProductionSplitResult:
    """Result returned by `segment_production_parts`."""

    product_type: str
    parts: List[ProductionPart]
    fallback: bool = False
    notes: List[str] = field(default_factory=list)
    volume_delta_mm3: Optional[float] = None
    auto_plan: Optional[Dict[str, Any]] = None


@dataclass
class _SliceSample:
    coord: float
    frac: float
    total_area: float
    total_perim: float
    polys: List[Polygon]
    n_loops: int
    total_holes: int
    max_area: float
    max_circ: float
    bbox_uv: Tuple[float, float, float, float]


# ---------------------------------------------------------------------------
# Low-level geometric slicing & exact Manifold partitioning helpers
# ---------------------------------------------------------------------------


def _local_to_world_4x4(
    origin: np.ndarray,
    u: np.ndarray,
    v: np.ndarray,
    n: np.ndarray,
) -> np.ndarray:
    m = np.eye(4, dtype=np.float64)
    m[:3, 0] = u
    m[:3, 1] = v
    m[:3, 2] = n
    m[:3, 3] = origin
    return m


def _slice_polys_2d(
    mesh: trimesh.Trimesh,
    origin: np.ndarray,
    u: np.ndarray,
    v: np.ndarray,
    n: np.ndarray,
) -> List[Polygon]:
    """Slice `mesh` cleanly on plane `(origin, n)` -> Shapely polygons in `(u, v)`."""
    try:
        sec = mesh.section(plane_origin=origin, plane_normal=n)
        if sec is None:
            return []
        T_loc_to_w = _local_to_world_4x4(origin, u, v, n)
        T_w_to_loc = np.linalg.inv(T_loc_to_w)
        sp, _ = sec.to_2D(T_w_to_loc)
        polys = [g for g in sp.polygons_full if isinstance(g, Polygon) and g.is_valid and g.area > 0.2]
        if not polys:
            fixed: List[Polygon] = []
            for g in sp.polygons_full:
                gg = g.buffer(0)
                if isinstance(gg, Polygon) and gg.area > 0.2:
                    fixed.append(gg)
                elif isinstance(gg, MultiPolygon):
                    fixed.extend([sub for sub in gg.geoms if sub.area > 0.2])
            polys = fixed
        polys.sort(key=lambda g: -g.area)
        return polys
    except Exception:
        return []


def _axis_basis(axis: str) -> Tuple[int, np.ndarray, np.ndarray, np.ndarray]:
    ax = axis.upper()
    if ax == "Z":
        return 2, np.array([1.0, 0.0, 0.0]), np.array([0.0, 1.0, 0.0]), np.array([0.0, 0.0, 1.0])
    if ax == "X":
        return 0, np.array([0.0, 1.0, 0.0]), np.array([0.0, 0.0, 1.0]), np.array([1.0, 0.0, 0.0])
    if ax == "Y":
        return 1, np.array([1.0, 0.0, 0.0]), np.array([0.0, 0.0, 1.0]), np.array([0.0, 1.0, 0.0])
    raise ValueError(f"Unsupported axis {axis!r}")


def _poly_circ(p: Polygon) -> float:
    per = float(p.length)
    return float(4.0 * np.pi * p.area / (per * per)) if per > 1e-6 else 0.0


def _profile_axis(
    mesh: trimesh.Trimesh,
    axis: str,
    steps: int = 60,
    lo_frac: float = 0.015,
    hi_frac: float = 0.985,
) -> List[_SliceSample]:
    """Uniform cross-sectional scan along X, Y, or Z."""
    idx, u, v, n = _axis_basis(axis)
    lo = float(mesh.bounds[0, idx])
    hi = float(mesh.bounds[1, idx])
    span = max(hi - lo, 1e-6)
    samples: List[_SliceSample] = []
    for k in range(steps):
        frac = lo_frac + (hi_frac - lo_frac) * (k / max(steps - 1, 1))
        coord = lo + frac * span
        polys = _slice_polys_2d(mesh, n * coord, u, v, n)
        if not polys:
            continue
        tot_a = float(sum(p.area for p in polys))
        tot_p = float(sum(p.length for p in polys))
        tot_h = int(sum(len(p.interiors) for p in polys))
        top = polys[0]
        xs = [p.bounds[0] for p in polys] + [p.bounds[2] for p in polys]
        ys = [p.bounds[1] for p in polys] + [p.bounds[3] for p in polys]
        samples.append(
            _SliceSample(
                coord=float(coord),
                frac=float(frac),
                total_area=tot_a,
                total_perim=tot_p,
                polys=polys,
                n_loops=len(polys),
                total_holes=tot_h,
                max_area=float(top.area),
                max_circ=_poly_circ(top),
                bbox_uv=(float(min(xs)), float(min(ys)), float(max(xs)), float(max(ys))),
            )
        )
    return samples


def _box_manifold(b0: Sequence[float], b1: Sequence[float]) -> m3d.Manifold:
    """Create axis-aligned box Manifold spanning `[b0, b1]`."""
    lo = np.asarray(b0, dtype=np.float64)
    hi = np.asarray(b1, dtype=np.float64)
    sz = np.maximum(hi - lo, 1e-3)
    return m3d.Manifold.cube(sz.tolist(), center=False).translate(lo.tolist())


def _cyl_z(cx: float, cy: float, radius: float, z0: float, z1: float, segments: int = 64) -> m3d.Manifold:
    """Vertical Z cylinder Manifold from `z0` to `z1`."""
    h = max(float(z1 - z0), 1e-3)
    return m3d.Manifold.cylinder(
        height=h,
        radius_low=float(radius),
        radius_high=float(radius),
        circular_segments=segments,
        center=False,
    ).translate([float(cx), float(cy), float(z0)])


def _halfspace_axis(axis: str, thresh: float, keep_above: bool, bounds: np.ndarray, pad: float = 50.0) -> m3d.Manifold:
    """Axis-aligned halfspace box covering `bounds` padded by `pad`."""
    lo = bounds[0].astype(np.float64).copy() - pad
    hi = bounds[1].astype(np.float64).copy() + pad
    idx = {"X": 0, "Y": 1, "Z": 2}[axis.upper()]
    if keep_above:
        lo[idx] = float(thresh)
        if hi[idx] <= lo[idx]:
            hi[idx] = lo[idx] + pad
    else:
        hi[idx] = float(thresh)
        if hi[idx] <= lo[idx]:
            lo[idx] = hi[idx] - pad
    return _box_manifold(lo, hi)


def _oriented_halfspace(point_on_plane: np.ndarray, normal_keep: np.ndarray, span: float = 2000.0) -> m3d.Manifold:
    """Big box covering `(p - point_on_plane) . normal_keep >= 0`."""
    n = np.asarray(normal_keep, dtype=np.float64)
    n /= max(float(np.linalg.norm(n)), 1e-12)
    ref = np.array([0.0, 0.0, 1.0]) if abs(n[2]) < 0.9 else np.array([1.0, 0.0, 0.0])
    u = np.cross(ref, n)
    u /= max(float(np.linalg.norm(u)), 1e-12)
    v = np.cross(n, u)
    # Box in local frame: u in [-span/2, span/2], v in [-span/2, span/2], w in [0, span/2]
    box = m3d.Manifold.cube([span, span, span * 0.5], center=False).translate([-span * 0.5, -span * 0.5, 0.0])
    mat = np.zeros((3, 4), dtype=np.float64)
    mat[:, 0] = u
    mat[:, 1] = v
    mat[:, 2] = n
    mat[:, 3] = np.asarray(point_on_plane, dtype=np.float64)
    return box.transform(mat.tolist())


def _man_bbox(m: m3d.Manifold) -> np.ndarray:
    bb = m.bounding_box()
    return np.array([bb[:3], bb[3:]], dtype=np.float64)


def _man_center(m: m3d.Manifold) -> np.ndarray:
    bb = _man_bbox(m)
    return 0.5 * (bb[0] + bb[1])


def _solid_components(man: m3d.Manifold) -> List[m3d.Manifold]:
    """Group inward-facing cavity shells with the smallest solid containing them."""
    if man.status() != m3d.Error.NoError:
        raise ValueError(f"Invalid Boolean result: {man.status()}")
    # Ignore numerical debris below 0.01 mm³, independently of the product size.
    shells = man.decompose()
    solids = sorted((c for c in shells if c.volume() > 0.01), key=lambda c: c.volume())
    for shell in shells:
        if shell.volume() >= -0.01:
            continue
        void_mesh = from_manifold(shell)
        void_mesh.invert()
        void = to_manifold(void_mesh)
        if void is None:
            raise ValueError("Invalid cavity shell")
        for i, solid in enumerate(solids):
            if np.isclose((solid ^ void).volume(), void.volume(), rtol=1e-6):
                solids[i] = solid - void
                break
        else:
            raise ValueError("Cavity has no enclosing solid")
    return sorted(solids, key=lambda c: -c.volume())


def _partition_by_cutter(
    part_man: m3d.Manifold,
    cutter_man: m3d.Manifold,
    *,
    expect_multi_neg: bool = False,
) -> Tuple[List[m3d.Manifold], List[m3d.Manifold]]:
    """Keep the principal cut and reattach incidental fragments at their actual interfaces."""
    pos_raw, neg_raw = part_man.split(cutter_man)
    pos = _solid_components(pos_raw)
    if not pos or neg_raw.is_empty():
        return pos, _solid_components(neg_raw)

    # Islands clipped from the opposite part (e.g. a lamp's socket) belong
    # back on that part. An offset copy here would add material to the model.
    for extra in pos[1:]:
        neg_raw = neg_raw + extra
    neg = _solid_components(neg_raw)
    keep = 2 if expect_multi_neg else 1
    primary = pos[0]
    for extra in neg[keep:]:
        primary = primary + extra
    return [primary], neg[:keep]


def _finalize_bom_parts(
    specs: List[Dict[str, Any]],
    product_type: str,
    notes: Optional[List[str]] = None,
) -> ProductionSplitResult:
    """Require one watertight solid per named BOM item, allowing internal cavities."""
    parts: List[ProductionPart] = []
    for idx, spec in enumerate(specs):
        # Recheck after float32 conversion. A thin cut can collapse into a
        # detached tetrahedron only when the exported coordinates are rounded.
        rounded = to_manifold(from_manifold(spec["man"]))
        if rounded is None:
            raise ValueError(f"{spec['name']} lost manifold topology at export precision")
        components = _solid_components(rounded)
        if len(components) != 1:
            raise ValueError(f"{spec['name']} has {len(components)} disconnected solids")
        tm = from_manifold(components[0])
        if not tm.is_volume:
            raise ValueError(f"{spec['name']} is not a watertight solid")
        parts.append(
            ProductionPart(
                part_id=spec.get("part_id", f"part_{idx + 1}"),
                name=spec["name"],
                role=spec["role"],
                material=spec["material"],
                process=spec["process"],
                mesh=tm,
                pull_axis=tuple(float(v) for v in spec.get("pull_axis", (0.0, 0.0, 1.0))),
                track_d_eligible=bool(spec.get("track_d_eligible", True)),
                enclosure_group=spec.get("enclosure_group"),
                print_only_seams=list(spec.get("print_only_seams", [])),
            )
        )
    if not parts:
        return ProductionSplitResult(
            product_type=product_type,
            parts=[],
            fallback=True,
            notes=list(notes or []) + [f"{product_type}: locator produced 0 valid solids; falling back to generic"],
        )
    return ProductionSplitResult(
        product_type=product_type,
        parts=parts,
        fallback=False,
        notes=list(notes or []),
    )


def _best_area_drop_coord(
    samples: List[_SliceSample],
    frac_lo: float,
    frac_hi: float,
    min_ratio: float = 1.25,
    upward: bool = True,
) -> Optional[float]:
    """Find sharpest step drop in cross-sectional area within `[frac_lo, frac_hi]`."""
    sub = [s for s in samples if frac_lo <= s.frac <= frac_hi]
    if len(sub) < 2:
        return None
    best_score = 0.0
    best_coord: Optional[float] = None
    for k in range(len(sub) - 1):
        a0, a1 = sub[k].total_area, sub[k + 1].total_area
        if a0 <= 1.0 or a1 <= 1.0:
            continue
        ratio = (a0 / a1) if upward else (a1 / a0)
        if ratio >= min_ratio and ratio > best_score:
            best_score = ratio
            best_coord = 0.5 * (sub[k].coord + sub[k + 1].coord)
    return best_coord


def _min_area_waist_coord(
    samples: List[_SliceSample],
    frac_lo: float,
    frac_hi: float,
    max_vs_neighbor_ratio: float = 0.88,
) -> Optional[float]:
    """Find local minimum-area groove/neck waist inside `[frac_lo, frac_hi]`."""
    sub = [s for s in samples if frac_lo <= s.frac <= frac_hi]
    if len(sub) < 3:
        return None
    best_s = min(sub, key=lambda s: s.total_area)
    left_max = max((s.total_area for s in samples if s.coord < best_s.coord), default=best_s.total_area)
    right_max = max((s.total_area for s in samples if s.coord > best_s.coord), default=best_s.total_area)
    ref = max(min(left_max, right_max), 1e-6)
    if best_s.total_area <= max_vs_neighbor_ratio * ref:
        return float(best_s.coord)
    return None


def _default_print_seams(mesh: trimesh.Trimesh, max_part_dim: float = 160.0) -> List[Dict[str, Any]]:
    ext = np.asarray(mesh.extents, dtype=np.float64)
    if float(np.max(ext)) <= max_part_dim:
        return []
    ax_idx = int(np.argmax(ext))
    ax_name = ("X", "Y", "Z")[ax_idx]
    mid = float(0.5 * (mesh.bounds[0, ax_idx] + mesh.bounds[1, ax_idx]))
    return [{"axis": ax_name, "offset": round(mid, 2), "reason": "bed_fit_print_only"}]


# ---------------------------------------------------------------------------
# Product-Semantic Recipes
# ---------------------------------------------------------------------------


def _split_power_tool(mesh: trimesh.Trimesh, man: m3d.Manifold) -> ProductionSplitResult:
    """01 cordless drill: battery_pack + chuck_assembly + left/right clamshell housings."""
    bounds = mesh.bounds
    z_samples = _profile_axis(mesh, "Z", steps=60)
    z_batt = _best_area_drop_coord(z_samples, 0.08, 0.34, min_ratio=1.30, upward=True)
    if z_batt is None:
        z_batt = float(bounds[0, 2] + 0.16 * (bounds[1, 2] - bounds[0, 2]))

    cutter_batt = _halfspace_axis("Z", z_batt, keep_above=False, bounds=bounds)
    batt_list, upper_list = _partition_by_cutter(man, cutter_batt)
    if not batt_list or not upper_list:
        return ProductionSplitResult("power_tool", [], fallback=True, notes=["power_tool: battery cut failed"])
    battery_man, main_man = batt_list[0], upper_list[0]

    # Locate cylindrical chuck protruding from front or back in upper motor barrel
    z_barrel_min = float(z_batt + 0.38 * (bounds[1, 2] - z_batt))
    barrel_mesh = from_manifold(main_man ^ _halfspace_axis("Z", z_barrel_min, keep_above=True, bounds=bounds))
    y_samples = _profile_axis(barrel_mesh, "Y", steps=50)
    chuck_man: Optional[m3d.Manifold] = None
    if len(y_samples) >= 12:
        front_sl = [s for s in y_samples if 0.05 <= s.frac <= 0.28]
        rear_sl = [s for s in y_samples if 0.72 <= s.frac <= 0.95]
        f_ci = float(np.mean([s.max_circ for s in front_sl])) if front_sl else 0.0
        r_ci = float(np.mean([s.max_circ for s in rear_sl])) if rear_sl else 0.0
        f_area = float(np.mean([s.total_area for s in front_sl])) if front_sl else 1e9
        r_area = float(np.mean([s.total_area for s in rear_sl])) if rear_sl else 1e9
        front_is_neg_y = (f_ci - 0.15 * (f_area / max(r_area, 1.0))) >= (r_ci - 0.15 * (r_area / max(f_area, 1.0)))
        y_chuck: Optional[float] = None
        if front_is_neg_y:
            y_chuck = _best_area_drop_coord(y_samples, 0.14, 0.42, min_ratio=1.22, upward=False)
            if y_chuck is not None:
                y_chuck -= 1.0
        else:
            y_chuck = _best_area_drop_coord(y_samples, 0.58, 0.86, min_ratio=1.22, upward=True)
            if y_chuck is not None:
                y_chuck += 1.0
        if y_chuck is not None:
            mb = _man_bbox(main_man)
            lo = mb[0] - 10.0
            hi = mb[1] + 10.0
            lo[2] = z_barrel_min
            if front_is_neg_y:
                hi[1] = float(y_chuck)
            else:
                lo[1] = float(y_chuck)
            if hi[1] > lo[1] + 8.0:
                ck, rem = _partition_by_cutter(main_man, _box_manifold(lo, hi))
                if ck and rem and ck[0].volume() > 0.03 * main_man.volume():
                    chuck_man, main_man = ck[0], rem[0]

    # Split remaining housing on X = x_mid symmetry plane
    mb = _man_bbox(main_man)
    x_mid = float(0.5 * (mb[0, 0] + mb[1, 0]))
    if abs(x_mid) < 2.5:
        x_mid = 0.0
    left_list, right_list = _partition_by_cutter(
        main_man,
        _halfspace_axis("X", x_mid, keep_above=False, bounds=mb),
    )
    if not left_list or not right_list:
        return ProductionSplitResult("power_tool", [], fallback=True, notes=["power_tool: X clamshell split failed"])

    specs: List[Dict[str, Any]] = [
        {
            "part_id": "housing_left",
            "name": "housing_left",
            "role": "structural_housing",
            "material": "PC_ABS",
            "process": "injection_molding",
            "man": left_list[0],
            "pull_axis": (1.0, 0.0, 0.0),
            "enclosure_group": "main_clamshell",
        },
        {
            "part_id": "housing_right",
            "name": "housing_right",
            "role": "structural_housing",
            "material": "PC_ABS",
            "process": "injection_molding",
            "man": right_list[0],
            "pull_axis": (1.0, 0.0, 0.0),
            "enclosure_group": "main_clamshell",
        },
        {
            "part_id": "battery_pack",
            "name": "battery_pack",
            "role": "removable_battery",
            "material": "PC_ABS",
            "process": "injection_molding",
            "man": battery_man,
            "pull_axis": (0.0, 0.0, 1.0),
            "enclosure_group": "battery_pack",
        },
    ]
    if chuck_man is not None:
        specs.append(
            {
                "part_id": "chuck_assembly",
                "name": "chuck_assembly",
                "role": "mechanical_subassembly",
                "material": "Steel_PA66_GF",
                "process": "machined_insert_and_molding",
                "man": chuck_man,
                "pull_axis": (0.0, 1.0, 0.0),
                "track_d_eligible": False,
                "enclosure_group": None,
            }
        )
    return _finalize_bom_parts(specs, "power_tool", notes=[f"Battery seam Z={z_batt:.1f}mm; clamshell X={x_mid:.1f}mm"])


def _split_cantilever_lamp(mesh: trimesh.Trimesh, man: m3d.Manifold) -> ProductionSplitResult:
    """02 gooseneck desk lamp: base_plate + gooseneck_arm (intact arch) + lamp_head."""
    bounds = mesh.bounds
    z_samples = _profile_axis(mesh, "Z", steps=60)
    z_base = _best_area_drop_coord(z_samples, 0.04, 0.24, min_ratio=1.60, upward=True)
    if z_base is None:
        z_base = float(bounds[0, 2] + 0.10 * (bounds[1, 2] - bounds[0, 2]))

    b_list, up_list = _partition_by_cutter(man, _halfspace_axis("Z", z_base, keep_above=False, bounds=bounds))
    if not b_list or not up_list:
        return ProductionSplitResult("cantilever_lamp", [], fallback=True, notes=["cantilever_lamp: base split failed"])
    base_man, arch_man = b_list[0], up_list[0]

    # Locate front shade vs rear riser in upper half [0.55..0.92]*H
    arch_mesh = from_manifold(arch_man)
    arch_z = _profile_axis(arch_mesh, "Z", steps=50)
    head_man: Optional[m3d.Manifold] = None
    two_loop_slices = [s for s in arch_z if 0.50 <= s.frac <= 0.90 and s.n_loops >= 2]
    if two_loop_slices:
        # Compare lower vs higher Y spans at top multi-loop level to find front overhanging shade
        top_ref = two_loop_slices[len(two_loop_slices) // 2]
        p_sorted_y = sorted(top_ref.polys, key=lambda p: p.centroid.y)
        # Rear riser connects down to base (median Y of bottom-of-arch); front shade is opposite
        low_slices = [s for s in arch_z if 0.05 <= s.frac <= 0.25]
        riser_y = float(np.median([s.polys[0].centroid.y for s in low_slices])) if low_slices else 0.0
        front_is_neg_y = abs(p_sorted_y[0].centroid.y - riser_y) > abs(p_sorted_y[-1].centroid.y - riser_y)
        y_sep = 0.5 * (p_sorted_y[0].centroid.y + p_sorted_y[-1].centroid.y)

        # Find area expansion of ONLY the front shade loop going downward
        front_curve: List[Tuple[float, float]] = []
        for s in two_loop_slices:
            cands = [p for p in s.polys if (p.centroid.y < y_sep if front_is_neg_y else p.centroid.y > y_sep)]
            if cands:
                front_curve.append((s.coord, sum(p.area for p in cands)))
        if len(front_curve) >= 4:
            # Scan downward from highest front_curve sample to find narrowest neck before bell expansion
            front_curve.sort(key=lambda t: t[0])
            peak_idx = int(np.argmax([a for _, a in front_curve]))
            above_peak = front_curve[peak_idx:]
            if len(above_peak) >= 2 and above_peak[0][1] > 1.45 * min(a for _, a in above_peak):
                neck_z, _ = min(above_peak, key=lambda t: t[1])
                cut_z = float(neck_z - 2.0)
                mb = _man_bbox(arch_man)
                lo = mb[0] - 10.0
                hi = mb[1] + 10.0
                hi[2] = cut_z
                if front_is_neg_y:
                    hi[1] = float(y_sep)
                else:
                    lo[1] = float(y_sep)
                hk, rem = _partition_by_cutter(arch_man, _box_manifold(lo, hi))
                if hk and rem and hk[0].volume() > 0.03 * man.volume():
                    head_man, arch_man = hk[0], rem[0]

    arm_print_seams = _default_print_seams(from_manifold(arch_man), max_part_dim=170.0)
    specs: List[Dict[str, Any]] = [
        {
            "part_id": "base_plate",
            "name": "base_plate",
            "role": "structural_base",
            "material": "Weighted_ABS_Steel",
            "process": "injection_molding_with_ballast",
            "man": base_man,
            "pull_axis": (0.0, 0.0, 1.0),
            "enclosure_group": "base_plate",
        },
        {
            "part_id": "gooseneck_arm",
            "name": "gooseneck_arm",
            "role": "structural_arm",
            "material": "SpringSteel_Silicone",
            "process": "bent_tubing",
            "man": arch_man,
            "pull_axis": (0.0, 0.0, 1.0),
            "track_d_eligible": False,
            "enclosure_group": None,
            "print_only_seams": arm_print_seams,
        },
    ]
    if head_man is not None:
        specs.append(
            {
                "part_id": "lamp_head",
                "name": "lamp_head",
                "role": "optical_diffuser",
                "material": "Aluminum_PC",
                "process": "die_casting",
                "man": head_man,
                "pull_axis": (0.0, 0.0, 1.0),
                "track_d_eligible": False,
                "enclosure_group": None,
            }
        )
    return _finalize_bom_parts(specs, "cantilever_lamp", notes=[f"Weighted base Z={z_base:.1f}mm; intact gooseneck arch"])


def _split_bottle_diffuser(mesh: trimesh.Trimesh, man: m3d.Manifold) -> ProductionSplitResult:
    """03 diffuser bottle: diffuser_body + mist_cap (+ optional base_skirt)."""
    bounds = mesh.bounds
    z_samples = _profile_axis(mesh, "Z", steps=60)
    # Locate cap/neck waist or sharpest shoulder taper in upper half
    z_cap = _min_area_waist_coord(z_samples, 0.45, 0.88, max_vs_neighbor_ratio=0.90)
    if z_cap is None:
        z_cap = _best_area_drop_coord(z_samples, 0.45, 0.88, min_ratio=1.22, upward=True)
    if z_cap is None:
        z_cap = float(bounds[0, 2] + 0.72 * (bounds[1, 2] - bounds[0, 2]))

    cap_list, body_list = _partition_by_cutter(man, _halfspace_axis("Z", z_cap, keep_above=True, bounds=bounds))
    if not cap_list or not body_list:
        return ProductionSplitResult("bottle_diffuser", [], fallback=True, notes=["bottle_diffuser: cap cut failed"])
    cap_man, body_man = cap_list[0], body_list[0]

    specs: List[Dict[str, Any]] = [
        {
            "part_id": "diffuser_body",
            "name": "diffuser_body",
            "role": "structural_housing",
            "material": "Ceramic_or_PP",
            "process": "ceramic_slip_cast_or_injection",
            "man": body_man,
            "pull_axis": (0.0, 0.0, 1.0),
            "enclosure_group": "diffuser_body",
        },
        {
            "part_id": "mist_cap",
            "name": "mist_cap",
            "role": "top_closure",
            "material": "PP",
            "process": "injection_molding",
            "man": cap_man,
            "pull_axis": (0.0, 0.0, 1.0),
            "enclosure_group": "mist_cap",
        },
    ]
    return _finalize_bom_parts(specs, "bottle_diffuser", notes=[f"Cap/body seam Z={z_cap:.1f}mm"])


def _split_safety_helmet(mesh: trimesh.Trimesh, man: m3d.Manifold) -> ProductionSplitResult:
    """04 monolithic safety helmet: 1 single intact dome shell in production."""
    c = 0.5 * (mesh.bounds[0] + mesh.bounds[1])
    seams = [
        {"axis": "X", "offset": round(float(c[0]), 2), "reason": "print_bed_quad_split_only"},
        {"axis": "Y", "offset": round(float(c[1]), 2), "reason": "print_bed_quad_split_only"},
    ]
    return _finalize_bom_parts(
        [
            {
                "part_id": "helmet_shell",
                "name": "helmet_shell",
                "role": "structural_housing",
                "material": "ABS_PC",
                "process": "injection_molding",
                "man": man,
                "pull_axis": (0.0, 0.0, 1.0),
                "track_d_eligible": False,
                "enclosure_group": None,
                "print_only_seams": seams,
            }
        ],
        "safety_helmet",
        notes=["Single-piece monolithic injection-molded shell (solid_part_mold_analysis in Track D)"],
    )


def _split_docking_station(mesh: trimesh.Trimesh, man: m3d.Manifold) -> ProductionSplitResult:
    """05 multi-part desktop docking station: preserve twin pillars + front cradle bridge or base+stand."""
    comps = _solid_components(man)
    if len(comps) >= 2:
        specs: List[Dict[str, Any]] = []
        # Identify left/right vertical towers vs horizontal front/center cradle bridge
        for idx, c in enumerate(comps):
            bb = _man_bbox(c)
            cx = float(0.5 * (bb[0, 0] + bb[1, 0]))
            wx = float(bb[1, 0] - bb[0, 0])
            hz = float(bb[1, 2] - bb[0, 2])
            if abs(cx) > 0.12 * mesh.extents[0] and hz > 1.2 * wx:
                side = "L" if cx < 0 else "R"
                if any(s["name"] == f"stand_tower_{side}" for s in specs):
                    side = f"{side}_{idx + 1}"
                specs.append(
                    {
                        "part_id": f"stand_tower_{side}",
                        "name": f"stand_tower_{side}",
                        "role": "structural_arm",
                        "material": "Aluminum_or_ABS",
                        "process": "cnc_or_molding",
                        "man": c,
                        "pull_axis": (0.0, 1.0, 0.0),
                        "track_d_eligible": False,
                        "enclosure_group": None,
                    }
                )
            else:
                specs.append(
                    {
                        "part_id": f"cradle_bridge_{idx}" if any(s["name"] == "cradle_bridge" for s in specs) else "cradle_bridge",
                        "name": f"cradle_bridge_{idx}" if any(s["name"] == "cradle_bridge" for s in specs) else "cradle_bridge",
                        "role": "structural_housing",
                        "material": "PC_ABS",
                        "process": "injection_molding",
                        "man": c,
                        "pull_axis": (0.0, 0.0, 1.0),
                        "enclosure_group": "cradle_bridge",
                    }
                )
        return _finalize_bom_parts(
            specs,
            "docking_station",
            notes=[f"Preserved {len(specs)} distinct multi-component structural dock assemblies cleanly"],
        )

    # Single-component dock fallback: horizontal Z inflection above base deck
    bounds = mesh.bounds
    z_samples = _profile_axis(mesh, "Z", steps=60)
    z_base = _best_area_drop_coord(z_samples, 0.08, 0.36, min_ratio=1.35, upward=True)
    if z_base is None:
        z_base = float(bounds[0, 2] + 0.22 * (bounds[1, 2] - bounds[0, 2]))
    b_list, up_list = _partition_by_cutter(man, _halfspace_axis("Z", z_base, keep_above=False, bounds=bounds))
    if not b_list or not up_list:
        return ProductionSplitResult("docking_station", [], fallback=True, notes=["docking_station: single-mesh base split failed"])
    return _finalize_bom_parts(
        [
            {
                "part_id": "dock_base",
                "name": "dock_base",
                "role": "structural_base",
                "material": "PC_ABS",
                "process": "injection_molding",
                "man": b_list[0],
                "pull_axis": (0.0, 0.0, 1.0),
                "enclosure_group": "dock_base",
            },
            {
                "part_id": "stand_tower",
                "name": "stand_tower",
                "role": "structural_housing",
                "material": "PC_ABS",
                "process": "injection_molding",
                "man": up_list[0],
                "pull_axis": (0.0, 1.0, 0.0),
                "enclosure_group": "stand_tower",
            },
        ],
        "docking_station",
        notes=[f"Docking base/tower split at Z={z_base:.1f}mm"],
    )


def _split_figurine(mesh: trimesh.Trimesh, man: m3d.Manifold) -> ProductionSplitResult:
    """06/07 sculptures: preserve disconnected solids and their internal cavities."""
    majors = _solid_components(man)
    specs: List[Dict[str, Any]] = []
    for idx, c in enumerate(majors):
        pname = "figure_body" if len(majors) == 1 else f"figure_island_{idx + 1}"
        specs.append(
            {
                "part_id": pname,
                "name": pname,
                "role": "decorative_shell",
                "material": "Resin_or_Ceramic",
                "process": "rotomolding_or_slip_cast",
                "man": c,
                "pull_axis": (0.0, 0.0, 1.0),
                "track_d_eligible": False,
                "enclosure_group": None,
                "print_only_seams": _default_print_seams(from_manifold(c)),
            }
        )
    return _finalize_bom_parts(
        specs,
        "figurine",
        notes=[f"Intact figurine/sculpture without planar cuts ({len(specs)} island part(s))"],
    )


def _split_toy_tumbler(mesh: trimesh.Trimesh, man: m3d.Manifold) -> ProductionSplitResult:
    """08 roly-poly toy tumbler: weighted_base (lower) + upper_shell (preserving head & ears!) below 0.65*H."""
    bounds = mesh.bounds
    z_min, z_max = float(bounds[0, 2]), float(bounds[1, 2])
    H = max(z_max - z_min, 1e-6)
    z_samples = _profile_axis(mesh, "Z", steps=60)

    z_seam = _min_area_waist_coord(z_samples, 0.30, 0.65, max_vs_neighbor_ratio=0.95)
    if z_seam is None or z_seam >= z_min + 0.65 * H:
        eq_cands = [s for s in z_samples if 0.25 <= s.frac <= 0.60]
        if eq_cands:
            z_seam = float(max(eq_cands, key=lambda s: s.total_area).coord)
        else:
            z_seam = float(z_min + 0.45 * H)

    if z_seam >= z_min + 0.65 * H:
        return ProductionSplitResult("toy_tumbler", [], fallback=True, notes=[f"toy_tumbler: seam Z={z_seam:.1f}mm exceeds 0.65*H"])

    base_list, up_list = _partition_by_cutter(man, _halfspace_axis("Z", z_seam, keep_above=False, bounds=bounds))
    if not base_list or not up_list:
        return ProductionSplitResult("toy_tumbler", [], fallback=True, notes=["toy_tumbler: equator/waist cut failed"])

    return _finalize_bom_parts(
        [
            {
                "part_id": "weighted_base",
                "name": "weighted_base",
                "role": "structural_base",
                "material": "ABS_Ballast",
                "process": "injection_molding",
                "man": base_list[0],
                "pull_axis": (0.0, 0.0, 1.0),
                "enclosure_group": "tumbler_shell",
            },
            {
                "part_id": "upper_shell",
                "name": "upper_shell",
                "role": "structural_housing",
                "material": "ABS_PC",
                "process": "injection_molding",
                "man": up_list[0],
                "pull_axis": (0.0, 0.0, 1.0),
                "enclosure_group": "tumbler_shell",
            },
        ],
        "toy_tumbler",
        notes=[f"Roly-poly equator/waist split Z={z_seam:.1f}mm (< 0.65*H={0.65*H:.1f}mm); ballast weight insert in weighted_base; head/ears preserved intact on upper_shell"],
    )


def _split_over_ear_headphones(mesh: trimesh.Trimesh, man: m3d.Manifold) -> ProductionSplitResult:
    """09 over-ear headphones: intact headband + earcup_shell_L/R + ear_cushion_L/R."""
    bounds = mesh.bounds
    H = float(bounds[1, 2] - bounds[0, 2])
    z_samples = _profile_axis(mesh, "Z", steps=60)

    # Locate yoke transition where cross-section transitions from 4 loops (2 cups + 2 yokes) to 2 loops (headband arms only)
    n4_slices = [s for s in z_samples if 0.25 <= s.frac <= 0.65 and s.n_loops >= 4]
    z_yoke_cut: float
    x_sep: float
    if n4_slices:
        s_last4 = n4_slices[-1]
        after_n2 = [s for s in z_samples if s.coord > s_last4.coord and s.n_loops == 2]
        z_next = after_n2[0].coord if after_n2 else (s_last4.coord + 4.0)
        z_yoke_cut = float(0.5 * (s_last4.coord + z_next))
        # Find valley between inner cup polygon and outer yoke polygon along +X side
        pos_polys = sorted([p for p in s_last4.polys if p.centroid.x > 0], key=lambda p: p.bounds[0])
        if len(pos_polys) >= 2:
            x_sep = float(0.5 * (pos_polys[0].bounds[2] + pos_polys[1].bounds[0]))
        else:
            x_sep = float(0.36 * mesh.extents[0])
    else:
        # Clean synthetic/canonical fallback without distinct yoke overhang loop
        two_lower = [s for s in z_samples if 0.25 <= s.frac <= 0.62 and s.n_loops == 2]
        if not two_lower:
            return ProductionSplitResult("over_ear_headphones", [], fallback=True, notes=["headphones: cannot locate two earcups"])
        min_cup_s = min(two_lower, key=lambda s: s.total_area)
        z_yoke_cut = float(min_cup_s.coord)
        x_sep = float(0.36 * mesh.extents[0])

    # Cutter for intact headband: above z_yoke_cut EXCEPT inner cup tips inside |x| < x_sep below z_yoke_cut + 10mm
    hb_main = _halfspace_axis("Z", z_yoke_cut, keep_above=True, bounds=bounds)
    if n4_slices:
        inner_notch = _box_manifold(
            [-x_sep, bounds[0, 1] - 20.0, z_yoke_cut - 2.0],
            [x_sep, bounds[1, 1] + 20.0, z_yoke_cut + 10.0],
        )
        hb_cutter = hb_main - inner_notch
    else:
        hb_cutter = hb_main

    hb_list, cup_raw_list = _partition_by_cutter(
        man,
        hb_cutter,
        expect_multi_neg=True,
    )
    if not hb_list or len(cup_raw_list) < 2:
        return ProductionSplitResult(
            "over_ear_headphones",
            [],
            fallback=True,
            notes=[f"headphones: headband/cups split failed at Z={z_yoke_cut:.1f}mm (hb={len(hb_list)}, cups={len(cup_raw_list)})"],
        )
    headband_man = hb_list[0]

    left_cup_man, right_cup_man = sorted(cup_raw_list, key=lambda c: _man_center(c)[0])
    if not _man_center(left_cup_man)[0] < 0 <= _man_center(right_cup_man)[0]:
        return ProductionSplitResult("over_ear_headphones", [], fallback=True, notes=["headphones: missing L or R cup"])

    def _split_cup_shell_and_cushion(cup_man: m3d.Manifold, sign_x: float) -> Tuple[m3d.Manifold, m3d.Manifold]:
        """Split a tilted cup subassembly into outer rigid shell vs inner ear cushion along its normal."""
        cm = from_manifold(cup_man)
        # The greatest moment of inertia of a disc is about its short axis.
        # Following X-slice centres instead tracks the tilted rim, cutting off its bottom.
        n_inward = cm.principal_inertia_vectors[-1].copy()
        if abs(n_inward[0]) < 0.6:
            n_inward = np.array([-sign_x, 0.0, 0.0])
        elif n_inward[0] * sign_x > 0:
            n_inward *= -1
        proj = cm.vertices @ n_inward
        s_lo, s_hi = float(proj.min()), float(proj.max())
        ref_u = np.cross([0.0, 1.0, 0.0], n_inward)
        ref_u /= np.linalg.norm(ref_u)
        ref_v = np.cross(n_inward, ref_u)
        best_s = s_lo + 0.60 * (s_hi - s_lo)
        # Prefer the first full ring past the baffle. Small vent holes do not qualify.
        for f in np.linspace(0.50, 0.78, 15):
            sc = s_lo + f * (s_hi - s_lo)
            ps = _slice_polys_2d(cm, n_inward * sc, ref_u, ref_v, n_inward)
            if ps and any(Polygon(r).area > 0.10 * ps[0].area for r in ps[0].interiors):
                best_s = float(sc)
                break

        def _try_cup_cut(s_val: float) -> Tuple[Optional[m3d.Manifold], Optional[m3d.Manifold]]:
            c_list, s_list = _partition_by_cutter(cup_man, _oriented_halfspace(n_inward * s_val, n_inward))
            if c_list and s_list:
                return s_list[0], c_list[0]
            return None, None

        sh_cand, cu_cand = _try_cup_cut(best_s)
        if sh_cand is None or cu_cand is None or cu_cand.volume() >= sh_cand.volume():
            s_retry = s_lo + 0.68 * (s_hi - s_lo)
            sh2, cu2 = _try_cup_cut(s_retry)
            if sh2 is not None and cu2 is not None:
                sh_cand, cu_cand = sh2, cu2
        if sh_cand is not None and cu_cand is not None:
            return sh_cand, cu_cand
        raise ValueError("Could not separate ear cushion from cup")

    shell_l, cush_l = _split_cup_shell_and_cushion(left_cup_man, sign_x=-1.0)
    shell_r, cush_r = _split_cup_shell_and_cushion(right_cup_man, sign_x=1.0)

    specs: List[Dict[str, Any]] = [
        {
            "part_id": "headband",
            "name": "headband",
            "role": "structural_arm",
            "material": "SpringSteel_ABS",
            "process": "injection_molding_overmold",
            "man": headband_man,
            "pull_axis": (0.0, 1.0, 0.0),
            "enclosure_group": "headband",
            "print_only_seams": [{"axis": "X", "offset": 0.0, "reason": "print_bed_crown_split_only"}],
        },
        {
            "part_id": "earcup_shell_L",
            "name": "earcup_shell_L",
            "role": "structural_housing",
            "material": "ABS_PC",
            "process": "injection_molding",
            "man": shell_l,
            "pull_axis": (-1.0, 0.0, 0.0),
            "enclosure_group": "earcup_L",
        },
        {
            "part_id": "earcup_shell_R",
            "name": "earcup_shell_R",
            "role": "structural_housing",
            "material": "ABS_PC",
            "process": "injection_molding",
            "man": shell_r,
            "pull_axis": (1.0, 0.0, 0.0),
            "enclosure_group": "earcup_R",
        },
        {
            "part_id": "ear_cushion_L",
            "name": "ear_cushion_L",
            "role": "foam_cushion",
            "material": "PU_leather_foam",
            "process": "purchased_cushion",
            "man": cush_l,
            "pull_axis": (-1.0, 0.0, 0.0),
            "track_d_eligible": False,
            "enclosure_group": None,
        },
        {
            "part_id": "ear_cushion_R",
            "name": "ear_cushion_R",
            "role": "foam_cushion",
            "material": "PU_leather_foam",
            "process": "purchased_cushion",
            "man": cush_r,
            "pull_axis": (1.0, 0.0, 0.0),
            "track_d_eligible": False,
            "enclosure_group": None,
        },
    ]
    return _finalize_bom_parts(
        specs,
        "over_ear_headphones",
        notes=[f"Intact headband preserved above Z={z_yoke_cut:.1f}mm (no crown X=0 cut in production)"],
    )


def _split_desktop_enclosure(mesh: trimesh.Trimesh, man: m3d.Manifold) -> ProductionSplitResult:
    """10 desktop DAC/controller: detach circular knobs/buttons + horizontal enclosure_upper/enclosure_lower."""
    bounds = mesh.bounds
    z_samples = _profile_axis(mesh, "Z", steps=60)
    if not z_samples:
        return ProductionSplitResult("desktop_enclosure", [], fallback=True, notes=["desktop_enclosure: no slices"])
    max_slice_area = max(s.total_area for s in z_samples)

    # Cluster small-to-medium circular control islands in upper half (>= 0.50*H)
    clusters: List[Dict[str, Any]] = []
    for s in z_samples:
        if s.frac < 0.50 or s.n_loops < 2:
            continue
        for p in s.polys:
            circ = _poly_circ(p)
            if 8.0 <= p.area <= 0.22 * max_slice_area and circ >= 0.68:
                cx, cy = float(p.centroid.x), float(p.centroid.y)
                r = float(np.sqrt(p.area / np.pi))
                matched = False
                for cl in clusters:
                    if np.hypot(cx - cl["cx"], cy - cl["cy"]) < 14.0:
                        n_c = cl["count"]
                        cl["cx"] = (cl["cx"] * n_c + cx) / (n_c + 1)
                        cl["cy"] = (cl["cy"] * n_c + cy) / (n_c + 1)
                        cl["r"] = max(cl["r"], r)
                        cl["z_min"] = min(cl["z_min"], float(s.coord))
                        cl["count"] = n_c + 1
                        matched = True
                        break
                if not matched:
                    clusters.append({"cx": cx, "cy": cy, "r": r, "z_min": float(s.coord), "count": 1})

    body_man = man
    knob_mans: List[Tuple[str, m3d.Manifold]] = []
    clusters.sort(key=lambda cl: cl["cx"])
    for idx, cl in enumerate(clusters):
        z_det = float(cl["z_min"] - 0.6)
        cyl = _cyl_z(cl["cx"], cl["cy"], cl["r"] + 1.8, z_det, float(bounds[1, 2] + 5.0))
        km, rem = _partition_by_cutter(body_man, cyl)
        if km and rem and km[0].volume() > 50.0 and km[0].volume() < 0.15 * man.volume():
            body_man = rem[0]
            knob_mans.append((f"knob_{idx + 1}", km[0]))

    # Split remaining sloped chassis horizontally into upper bezel & lower bottom plate
    bm = _man_bbox(body_man)
    z_split = float(bm[0, 2] + 0.30 * (bm[1, 2] - bm[0, 2]))
    up_list, lo_list = _partition_by_cutter(body_man, _halfspace_axis("Z", z_split, keep_above=True, bounds=bm))
    if not up_list or not lo_list:
        return ProductionSplitResult("desktop_enclosure", [], fallback=True, notes=["desktop_enclosure: upper/lower split failed"])

    specs: List[Dict[str, Any]] = [
        {
            "part_id": "enclosure_lower",
            "name": "enclosure_lower",
            "role": "structural_base",
            "material": "PC_ABS",
            "process": "injection_molding",
            "man": lo_list[0],
            "pull_axis": (0.0, 0.0, 1.0),
            "enclosure_group": "main_enclosure",
        },
        {
            "part_id": "enclosure_upper",
            "name": "enclosure_upper",
            "role": "structural_housing",
            "material": "PC_ABS",
            "process": "injection_molding",
            "man": up_list[0],
            "pull_axis": (0.0, 0.0, 1.0),
            "enclosure_group": "main_enclosure",
        },
    ]
    for kname, kman in knob_mans:
        specs.append(
            {
                "part_id": kname,
                "name": kname,
                "role": "control_knob",
                "material": "Aluminum_or_ABS",
                "process": "cnc_or_molding",
                "man": kman,
                "pull_axis": (0.0, 0.0, 1.0),
                "track_d_eligible": False,
                "enclosure_group": None,
            }
        )
    return _finalize_bom_parts(
        specs,
        "desktop_enclosure",
        notes=[f"Detached {len(knob_mans)} control knobs/buttons + upper/lower chassis at Z={z_split:.1f}mm"],
    )


def _split_espresso_machine(mesh: trimesh.Trimesh, man: m3d.Manifold) -> ProductionSplitResult:
    """11 espresso maker: drip_tray (front lower alcove) + water_tank_rear (+ espresso_chassis)."""
    bounds = mesh.bounds
    z_samples = _profile_axis(mesh, "Z", steps=60)
    # Detect which Y end protrudes forward as drip tray at bottom relative to mid-height body wall
    low_s = [s for s in z_samples if 0.05 <= s.frac <= 0.18]
    mid_s = [s for s in z_samples if 0.30 <= s.frac <= 0.55]
    if not low_s or not mid_s:
        return ProductionSplitResult("espresso_machine", [], fallback=True, notes=["espresso_machine: insufficient Z slices"])

    low_ymin = float(np.median([s.bbox_uv[1] for s in low_s]))
    mid_ymin = float(np.median([s.bbox_uv[1] for s in mid_s]))
    low_ymax = float(np.median([s.bbox_uv[3] for s in low_s]))
    mid_ymax = float(np.median([s.bbox_uv[3] for s in mid_s]))

    front_is_neg_y = (mid_ymin - low_ymin) >= (low_ymax - mid_ymax)
    rem_man = man
    tray_man: Optional[m3d.Manifold] = None
    # Locate sharp tray-to-alcove retreat along Z in [0.10..0.38]
    sub_z = [s for s in z_samples if 0.08 <= s.frac <= 0.38]
    for k in range(len(sub_z) - 1):
        if front_is_neg_y:
            jump = sub_z[k + 1].bbox_uv[1] - sub_z[k].bbox_uv[1]
            if jump > 15.0:
                z_tray = float(0.5 * (sub_z[k].coord + sub_z[k + 1].coord) + 1.5)
                y_wall = float(sub_z[k + 1].bbox_uv[1] - 1.5)
                tray_box = _box_manifold(
                    [bounds[0, 0] - 15.0, bounds[0, 1] - 15.0, bounds[0, 2] - 10.0],
                    [bounds[1, 0] + 15.0, y_wall, z_tray],
                )
                tl, rl = _partition_by_cutter(rem_man, tray_box)
                if tl and rl and tl[0].volume() > 0.03 * man.volume():
                    tray_man, rem_man = tl[0], rl[0]
                break
        else:
            jump = sub_z[k].bbox_uv[3] - sub_z[k + 1].bbox_uv[3]
            if jump > 15.0:
                z_tray = float(0.5 * (sub_z[k].coord + sub_z[k + 1].coord) + 1.5)
                y_wall = float(sub_z[k + 1].bbox_uv[3] + 1.5)
                tray_box = _box_manifold(
                    [bounds[0, 0] - 15.0, y_wall, bounds[0, 2] - 10.0],
                    [bounds[1, 0] + 15.0, bounds[1, 1] + 15.0, z_tray],
                )
                tl, rl = _partition_by_cutter(rem_man, tray_box)
                if tl and rl and tl[0].volume() > 0.03 * man.volume():
                    tray_man, rem_man = tl[0], rl[0]
                break

    # Optional top lid at top deck ONLY if slice there is a single loop
    z_lid = float(bounds[1, 2] - min(18.0, max(8.0, 0.06 * mesh.extents[2])))
    lid_man: Optional[m3d.Manifold] = None
    rem_z_s = _profile_axis(from_manifold(rem_man), "Z", steps=50)
    near_lid_s = min(rem_z_s, key=lambda s: abs(s.coord - z_lid)) if rem_z_s else None
    if near_lid_s is not None and near_lid_s.n_loops == 1:
        rm = _man_bbox(rem_man)
        lk, ch = _partition_by_cutter(rem_man, _halfspace_axis("Z", z_lid, keep_above=True, bounds=rm))
        if lk and ch and lk[0].volume() > 0.015 * man.volume():
            lid_man, rem_man = lk[0], ch[0]

    if tray_man is None and lid_man is None:
        return ProductionSplitResult("espresso_machine", [], fallback=True, notes=["espresso_machine: no semantic alcove/lid seams found"])

    specs: List[Dict[str, Any]] = [
        {
            "part_id": "espresso_chassis",
            "name": "espresso_chassis",
            "role": "structural_housing",
            "material": "PC_ABS_Aluminum",
            "process": "injection_molding",
            "man": rem_man,
            "pull_axis": (0.0, 0.0, 1.0),
            "enclosure_group": "espresso_chassis",
        }
    ]
    if tray_man is not None:
        specs.append(
            {
                "part_id": "drip_tray",
                "name": "drip_tray",
                "role": "removable_tray",
                "material": "ABS_SUS304_Grate",
                "process": "injection_molding",
                "man": tray_man,
                "pull_axis": (0.0, 0.0, 1.0),
                "enclosure_group": "drip_tray",
            }
        )
    if lid_man is not None:
        specs.append(
            {
                "part_id": "top_lid",
                "name": "top_lid",
                "role": "top_closure",
                "material": "ABS_PC",
                "process": "injection_molding",
                "man": lid_man,
                "pull_axis": (0.0, 0.0, 1.0),
                "enclosure_group": "top_lid",
            }
        )
    return _finalize_bom_parts(
        specs,
        "espresso_machine",
        notes=["Separated front drip tray" + (" + top_lid" if lid_man is not None else "") + "; water tank not geometrically identifiable (fused in Tripo mesh)"],
    )


def _split_hair_dryer(mesh: trimesh.Trimesh, man: m3d.Manifold) -> ProductionSplitResult:
    """12 hollow ring hair dryer: handle + ring_head_front + ring_head_rear."""
    bounds = mesh.bounds
    z_samples = _profile_axis(mesh, "Z", steps=60)
    low_w = [s.bbox_uv[2] - s.bbox_uv[0] for s in z_samples if 0.15 <= s.frac <= 0.45]
    med_w = float(np.median(low_w)) if low_w else float(mesh.extents[0] * 0.5)
    z_handle: Optional[float] = None
    for s in z_samples:
        if 0.44 <= s.frac <= 0.78:
            w = float(s.bbox_uv[2] - s.bbox_uv[0])
            if w > 1.25 * med_w:
                z_handle = float(s.coord - 2.0)
                break
    if z_handle is None:
        z_handle = float(bounds[0, 2] + 0.62 * (bounds[1, 2] - bounds[0, 2]))

    h_list, head_list = _partition_by_cutter(man, _halfspace_axis("Z", z_handle, keep_above=False, bounds=bounds))
    if not h_list or not head_list:
        return ProductionSplitResult("hair_dryer", [], fallback=True, notes=["hair_dryer: handle split failed"])
    handle_man, head_man = h_list[0], head_list[0]

    hm = _man_bbox(head_man)
    y_mid = float(0.5 * (hm[0, 1] + hm[1, 1]))
    f_list, r_list = _partition_by_cutter(head_man, _halfspace_axis("Y", y_mid, keep_above=False, bounds=hm))
    if not f_list or not r_list:
        return ProductionSplitResult("hair_dryer", [], fallback=True, notes=["hair_dryer: ring head Y split failed"])

    return _finalize_bom_parts(
        [
            {
                "part_id": "handle",
                "name": "handle",
                "role": "structural_handle",
                "material": "PC_ABS",
                "process": "injection_molding",
                "man": handle_man,
                "pull_axis": (0.0, 0.0, 1.0),
                "enclosure_group": "handle",
            },
            {
                "part_id": "ring_head_front",
                "name": "ring_head_front",
                "role": "structural_housing",
                "material": "PC_ABS",
                "process": "injection_molding",
                "man": f_list[0],
                "pull_axis": (0.0, 1.0, 0.0),
                "enclosure_group": "ring_head",
            },
            {
                "part_id": "ring_head_rear",
                "name": "ring_head_rear",
                "role": "structural_housing",
                "material": "PC_ABS",
                "process": "injection_molding",
                "man": r_list[0],
                "pull_axis": (0.0, 1.0, 0.0),
                "enclosure_group": "ring_head",
            },
        ],
        "hair_dryer",
        notes=[f"Handle Z={z_handle:.1f}mm; ring head Y={y_mid:.1f}mm"],
    )


def _split_handheld_console(mesh: trimesh.Trimesh, man: m3d.Manifold) -> ProductionSplitResult:
    """13 handheld gaming console: front/rear clamshell along Y parting seam with pull_axis=(0,1,0)."""
    bounds = mesh.bounds
    y_samples = _profile_axis(mesh, "Y", steps=50)
    center_y = float(0.5 * (bounds[0, 1] + bounds[1, 1]))
    mid_cands = [s for s in y_samples if 0.44 <= s.frac <= 0.56 and s.total_holes == 0]
    y_mid = float(min(mid_cands, key=lambda s: s.total_perim).coord) if mid_cands else center_y
    if abs(y_mid - center_y) > 0.08 * mesh.extents[1]:
        y_mid = center_y

    f_list, r_list = _partition_by_cutter(man, _halfspace_axis("Y", y_mid, keep_above=False, bounds=bounds))
    if not f_list or not r_list:
        return ProductionSplitResult("handheld_console", [], fallback=True, notes=["handheld_console: Y clamshell split failed"])

    return _finalize_bom_parts(
        [
            {
                "part_id": "console_front_shell",
                "name": "console_front_shell",
                "role": "structural_housing",
                "material": "ABS_PC",
                "process": "injection_molding",
                "man": f_list[0],
                "pull_axis": (0.0, 1.0, 0.0),
                "enclosure_group": "console_chassis",
            },
            {
                "part_id": "console_rear_shell",
                "name": "console_rear_shell",
                "role": "structural_housing",
                "material": "ABS_PC",
                "process": "injection_molding",
                "man": r_list[0],
                "pull_axis": (0.0, 1.0, 0.0),
                "enclosure_group": "console_chassis",
            },
        ],
        "handheld_console",
        notes=[f"Front/rear clamshell along Y={y_mid:.1f}mm (pull_axis=(0,1,0))"],
    )


def _split_perforated_lamp(mesh: trimesh.Trimesh, man: m3d.Manifold) -> ProductionSplitResult:
    """14 Voronoi lattice lamp: lamp_base (+ central inner bulb stem intact) + multi-hole lattice_shade intact."""
    bounds = mesh.bounds
    cx = float(0.5 * (bounds[0, 0] + bounds[1, 0]))
    cy = float(0.5 * (bounds[0, 1] + bounds[1, 1]))
    r_max = float(0.5 * max(mesh.extents[0], mesh.extents[1]))
    z_samples = _profile_axis(mesh, "Z", steps=60)

    # Identify first Z height where OUTER shell (ignoring central inner bulb socket/stem!) breaks into perforations
    z_perf: Optional[float] = None
    stem_radii: List[float] = []
    for s in z_samples:
        if s.frac < 0.14 or s.frac > 0.72:
            continue
        outer_polys: List[Polygon] = []
        for p in s.polys:
            dist = float(np.hypot(p.centroid.x - cx, p.centroid.y - cy))
            p_rad = float(0.5 * max(p.bounds[2] - p.bounds[0], p.bounds[3] - p.bounds[1]))
            # Central socket stem sits tightly near center with small radius compared to outer shade
            if dist < 0.25 * r_max and p_rad < 0.28 * r_max and p.area < 0.12 * (np.pi * r_max * r_max):
                stem_radii.append(p_rad)
            else:
                outer_polys.append(p)
        outer_holes = sum(len(p.interiors) for p in outer_polys)
        if len(outer_polys) >= 3 or outer_holes >= 3:
            z_perf = float(s.coord)
            break

    if z_perf is None:
        # Fallback above lower dish constriction
        z_perf = _min_area_waist_coord(z_samples, 0.18, 0.45, max_vs_neighbor_ratio=0.92)
        z_lat = float(z_perf + 2.0) if z_perf is not None else float(bounds[0, 2] + 0.34 * mesh.extents[2])
    else:
        z_lat = float(max(bounds[0, 2] + 0.15 * mesh.extents[2], z_perf - 3.5))

    # Preserve central inner socket stem inside lamp_base by carving inner stem cylinder out of shade cutter
    r_stem_clear = min(0.32 * r_max, max(stem_radii) + 2.8) if stem_radii else 0.0
    shade_cutter = _halfspace_axis("Z", z_lat, keep_above=True, bounds=bounds)
    if r_stem_clear > 4.0:
        shade_cutter = shade_cutter - _cyl_z(cx, cy, r_stem_clear, z_lat - 5.0, float(bounds[1, 2] + 10.0))

    shade_list, base_list = _partition_by_cutter(man, shade_cutter)
    if not shade_list or not base_list:
        return ProductionSplitResult("perforated_lamp", [], fallback=True, notes=["perforated_lamp: base/shade cut failed"])

    return _finalize_bom_parts(
        [
            {
                "part_id": "lamp_base",
                "name": "lamp_base",
                "role": "structural_base",
                "material": "ABS_or_Ceramic",
                "process": "injection_molding",
                "man": base_list[0],
                "pull_axis": (0.0, 0.0, 1.0),
                "enclosure_group": "lamp_base",
            },
            {
                "part_id": "lattice_shade",
                "name": "lattice_shade",
                "role": "decorative_shell",
                "material": "Ceramic_or_SLS_Nylon",
                "process": "ceramic_slip_cast_or_sls",
                "man": shade_list[0],
                "pull_axis": (0.0, 0.0, 1.0),
                "track_d_eligible": False,
                "enclosure_group": None,
            },
        ],
        "perforated_lamp",
        notes=[f"Base/shade collar at Z={z_lat:.1f}mm preserving all lattice perforations & inner socket stem (r_clear={r_stem_clear:.1f}mm)"],
    )


def _split_electric_kettle(mesh: trimesh.Trimesh, man: m3d.Manifold) -> ProductionSplitResult:
    """15 gooseneck electric kettle: power_base + kettle_body (spout INTACT) + kettle_lid + kettle_handle."""
    bounds = mesh.bounds
    z_samples = _profile_axis(mesh, "Z", steps=60)
    z_base = _best_area_drop_coord(z_samples, 0.06, 0.25, min_ratio=1.25, upward=True)
    if z_base is None:
        z_base = float(bounds[0, 2] + 0.13 * mesh.extents[2])

    pb_list, upper_list = _partition_by_cutter(man, _halfspace_axis("Z", z_base, keep_above=False, bounds=bounds))
    if not pb_list or not upper_list:
        return ProductionSplitResult("electric_kettle", [], fallback=True, notes=["electric_kettle: power_base split failed"])
    base_man, rem_man = pb_list[0], upper_list[0]

    # Inspect upper mesh X-extent to determine spout side vs D-handle side
    rem_mesh = from_manifold(rem_man)
    rem_z = _profile_axis(rem_mesh, "Z", steps=55)
    # Find largest continuous body polygon centroid/radius across Z in [0.25..0.75]
    mid_z = [s for s in rem_z if 0.30 <= s.frac <= 0.72 and s.polys]
    body_cx = float(np.median([s.polys[0].centroid.x for s in mid_z])) if mid_z else 0.0
    body_cy = float(np.median([s.polys[0].centroid.y for s in mid_z])) if mid_z else 0.0
    # Body outer edges on -X and +X measured from main largest loop (excluding detached spout/handle)
    body_x_min = float(np.median([s.polys[0].bounds[0] for s in mid_z])) if mid_z else float(bounds[0, 0] * 0.5)
    body_x_max = float(np.median([s.polys[0].bounds[2] for s in mid_z])) if mid_z else float(bounds[1, 0] * 0.5)

    # Identify handle side (+X vs -X): a D-handle spans shorter horizontal reach & re-merges at upper shoulder,
    # whereas a gooseneck spout extends further out radially as a slender open nozzle.
    neg_extras = [p.area for s in mid_z for p in s.polys[1:] if p.centroid.x < body_x_min]
    pos_extras = [p.area for s in mid_z for p in s.polys[1:] if p.centroid.x > body_x_max]
    neg_reach = body_x_min - float(bounds[0, 0])
    pos_reach = float(bounds[1, 0]) - body_x_max
    if pos_extras and neg_extras:
        # Both handle and spout appear as detached mid-height loops: shorter reach (or larger loop area) is the handle
        pos_score = (-pos_reach) + 0.05 * float(np.median(pos_extras))
        neg_score = (-neg_reach) + 0.05 * float(np.median(neg_extras))
        handle_sign = 1.0 if pos_score >= neg_score else -1.0
    elif len(pos_extras) > len(neg_extras) or (len(pos_extras) == len(neg_extras) and neg_reach > pos_reach):
        handle_sign = 1.0
    else:
        handle_sign = -1.0
    x_handle_wall = (body_x_max + 2.0) if handle_sign > 0 else (body_x_min - 2.0)

    # 1) Detach top lid using bounded cylinder over main kettle body (so spout tip stays untouched!)
    top_z = [s for s in rem_z if 0.72 <= s.frac <= 0.94]
    a_body_mid = float(np.median([s.polys[0].area for s in mid_z])) if mid_z else 7000.0
    z_lid: Optional[float] = None
    best_drop = 0.0

    def _body_loops(s: _SliceSample) -> List[Polygon]:
        return [p for p in s.polys if np.hypot(p.centroid.x - body_cx, p.centroid.y - body_cy) < 28.0]

    def _body_a(s: _SliceSample) -> float:
        near = [p.area for p in _body_loops(s)]
        return float(max(near)) if near else float(s.polys[0].area)

    # First check if a recessed moat / inner knob loop opens in top [0.78..0.94]: cut just BEFORE the moat so lid comes off solid!
    for k in range(1, len(top_z)):
        bl_cur = _body_loops(top_z[k])
        bl_prev = _body_loops(top_z[k - 1])
        cur_moat = any(len(p.interiors) >= 1 for p in bl_cur) or len(bl_cur) >= 2
        prev_solid = (len(bl_prev) == 1 and all(len(p.interiors) == 0 for p in bl_prev))
        if top_z[k].frac >= 0.78 and cur_moat and prev_solid:
            z_lid = float(top_z[k - 1].coord)
            break

    if z_lid is None:
        # Next prefer first sharp drop where upper lid platter itself still spans >= 25% of mid-body area (avoids picking lid knob alone!)
        for k in range(len(top_z) - 1):
            a0, a1 = _body_a(top_z[k]), _body_a(top_z[k + 1])
            if a1 >= 0.25 * a_body_mid and (a0 / max(a1, 1.0)) >= 1.32:
                z_lid = float(0.5 * (top_z[k].coord + top_z[k + 1].coord))
                break
    if z_lid is None:
        for k in range(len(top_z) - 1):
            a0, a1 = _body_a(top_z[k]), _body_a(top_z[k + 1])
            if a1 > 1.0 and (a0 / a1) > best_drop and (a0 / a1) >= 1.25:
                best_drop = a0 / a1
                z_lid = float(0.5 * (top_z[k].coord + top_z[k + 1].coord))
    if z_lid is None:
        z_lid = float(rem_mesh.bounds[0, 2] + 0.86 * rem_mesh.extents[2])

    body_top_loops = [p for s in rem_z if abs(s.coord - z_lid) < 12.0 for p in _body_loops(s)]
    r_lid_bound = (
        max(0.5 * max(p.bounds[2] - p.bounds[0], p.bounds[3] - p.bounds[1]) for p in body_top_loops) + 4.0
        if body_top_loops
        else 52.0
    )
    lid_cutter = _halfspace_axis("Z", z_lid, keep_above=True, bounds=bounds) ^ _cyl_z(
        body_cx, body_cy, r_lid_bound, z_lid - 5.0, float(bounds[1, 2] + 10.0)
    )
    lid_list, rem2_list = _partition_by_cutter(rem_man, lid_cutter)
    lid_man: Optional[m3d.Manifold] = None
    if lid_list and rem2_list and lid_list[0].volume() > 0.008 * man.volume():
        lid_man, rem_man = lid_list[0], rem2_list[0]

    # 2) Detach D-handle ONLY within exact handle Z-range & attachment x_attach
    rb = _man_bbox(rem_man)
    if handle_sign > 0:
        handle_slices = [s for s in rem_z if any(p.centroid.x > body_x_max for p in s.polys[1:])]
        if handle_slices:
            x_attach = float(max(s.polys[0].bounds[2] for s in handle_slices) + 1.0)
            i_lo = next((i for i, s in enumerate(rem_z) if s is handle_slices[0]), 0)
            i_hi = next((i for i, s in enumerate(rem_z) if s is handle_slices[-1]), len(rem_z) - 1)
            while i_lo > 0 and rem_z[i_lo - 1].polys[0].bounds[2] > x_attach + 1.0:
                i_lo -= 1
            while i_hi + 1 < len(rem_z) and rem_z[i_hi + 1].polys[0].bounds[2] > x_attach + 1.0:
                i_hi += 1
            z_h_lo = float(rem_z[i_lo].coord - 3.0)
            z_h_hi = float(rem_z[i_hi].coord + 3.0)
        else:
            z_h_lo = float(rb[0, 2] + 0.15 * (rb[1, 2] - rb[0, 2]))
            z_h_hi = float(rb[0, 2] + 0.85 * (rb[1, 2] - rb[0, 2]))
            x_attach = x_handle_wall
        hbox = _box_manifold(
            [x_attach, rb[0, 1] - 10.0, z_h_lo],
            [rb[1, 0] + 10.0, rb[1, 1] + 10.0, z_h_hi],
        )
    else:
        handle_slices = [s for s in rem_z if any(p.centroid.x < body_x_min for p in s.polys[1:])]
        if handle_slices:
            x_attach = float(min(s.polys[0].bounds[0] for s in handle_slices) - 1.0)
            i_lo = next((i for i, s in enumerate(rem_z) if s is handle_slices[0]), 0)
            i_hi = next((i for i, s in enumerate(rem_z) if s is handle_slices[-1]), len(rem_z) - 1)
            while i_lo > 0 and rem_z[i_lo - 1].polys[0].bounds[0] < x_attach - 1.0:
                i_lo -= 1
            while i_hi + 1 < len(rem_z) and rem_z[i_hi + 1].polys[0].bounds[0] < x_attach - 1.0:
                i_hi += 1
            z_h_lo = float(rem_z[i_lo].coord - 3.0)
            z_h_hi = float(rem_z[i_hi].coord + 3.0)
        else:
            z_h_lo = float(rb[0, 2] + 0.15 * (rb[1, 2] - rb[0, 2]))
            z_h_hi = float(rb[0, 2] + 0.85 * (rb[1, 2] - rb[0, 2]))
            x_attach = x_handle_wall
        hbox = _box_manifold(
            [rb[0, 0] - 10.0, rb[0, 1] - 10.0, z_h_lo],
            [x_attach, rb[1, 1] + 10.0, z_h_hi],
        )
    hk_list, rem3_list = _partition_by_cutter(rem_man, hbox)
    handle_man: Optional[m3d.Manifold] = None
    if hk_list and rem3_list and hk_list[0].volume() > 0.008 * man.volume():
        handle_man, rem_man = hk_list[0], rem3_list[0]

    specs: List[Dict[str, Any]] = [
        {
            "part_id": "power_base",
            "name": "power_base",
            "role": "structural_base",
            "material": "PP_ABS",
            "process": "injection_molding",
            "man": base_man,
            "pull_axis": (0.0, 0.0, 1.0),
            "enclosure_group": "power_base",
        },
        {
            "part_id": "kettle_body",
            "name": "kettle_body",
            "role": "vessel_body",
            "material": "SUS304",
            "process": "deep_drawing",
            "man": rem_man,
            "pull_axis": (0.0, 0.0, 1.0),
            "track_d_eligible": False,
            "enclosure_group": None,
        },
    ]
    if lid_man is not None:
        specs.append(
            {
                "part_id": "kettle_lid",
                "name": "kettle_lid",
                "role": "top_closure",
                "material": "SUS304_PP",
                "process": "injection_molding",
                "man": lid_man,
                "pull_axis": (0.0, 0.0, 1.0),
                "enclosure_group": "kettle_lid",
            }
        )
    if handle_man is not None:
        specs.append(
            {
                "part_id": "kettle_handle",
                "name": "kettle_handle",
                "role": "structural_handle",
                "material": "PA66_or_PP",
                "process": "injection_molding",
                "man": handle_man,
                "pull_axis": (float(handle_sign), 0.0, 0.0),
                "track_d_eligible": False,
                "enclosure_group": None,
            }
        )
    return _finalize_bom_parts(
        specs,
        "electric_kettle",
        notes=[f"Power base Z={z_base:.1f}mm; lid Z={z_lid:.1f}mm; handle X={x_handle_wall:.1f}mm; gooseneck spout preserved on kettle_body"],
    )


def _split_tws_cradle(mesh: trimesh.Trimesh, man: m3d.Manifold) -> ProductionSplitResult:
    """16 open TWS charging case: horizontal cradle tray parting seam `case_lower` + `cradle_top_insert` (never X=0 chop!)."""
    bounds = mesh.bounds
    z_samples = _profile_axis(mesh, "Z", steps=60)
    solid_before = [s for s in z_samples if 0.25 <= s.frac <= 0.85 and s.total_holes == 0 and s.n_loops == 1]
    cavity_after = [s for s in z_samples if 0.35 <= s.frac <= 0.90 and (s.total_holes >= 1 or s.n_loops >= 2)]

    z_tray: Optional[float] = None
    if cavity_after:
        first_cav = cavity_after[0].coord
        prior_solid = [s for s in solid_before if s.coord < first_cav]
        z_tray = float(0.5 * (prior_solid[-1].coord + first_cav)) if prior_solid else float(first_cav - 0.5)
    if z_tray is None:
        z_tray = float(bounds[0, 2] + 0.65 * mesh.extents[2])

    lo_list, up_list = _partition_by_cutter(man, _halfspace_axis("Z", z_tray, keep_above=False, bounds=bounds))
    if not lo_list or not up_list:
        return ProductionSplitResult("tws_cradle", [], fallback=True, notes=["tws_cradle: horizontal tray seam failed"])

    return _finalize_bom_parts(
        [
            {
                "part_id": "case_lower",
                "name": "case_lower",
                "role": "structural_base",
                "material": "PC_ABS",
                "process": "injection_molding",
                "man": lo_list[0],
                "pull_axis": (0.0, 0.0, 1.0),
                "enclosure_group": "tws_case",
            },
            {
                "part_id": "cradle_top_insert",
                "name": "cradle_top_insert",
                "role": "cavity_insert",
                "material": "ABS_PC",
                "process": "injection_molding",
                "man": up_list[0],
                "pull_axis": (0.0, 0.0, 1.0),
                "track_d_eligible": True,
                "enclosure_group": "tws_case",
            },
        ],
        "tws_cradle",
        notes=[f"Horizontal tray parting seam Z={z_tray:.1f}mm (no vertical X=0 chop across earbud sockets)"],
    )


_RECIPES: Dict[str, Callable[[trimesh.Trimesh, m3d.Manifold], ProductionSplitResult]] = {
    "power_tool": _split_power_tool,
    "cantilever_lamp": _split_cantilever_lamp,
    "bottle_diffuser": _split_bottle_diffuser,
    "safety_helmet": _split_safety_helmet,
    "docking_station": _split_docking_station,
    "figurine": _split_figurine,
    "toy_tumbler": _split_toy_tumbler,
    "over_ear_headphones": _split_over_ear_headphones,
    "desktop_enclosure": _split_desktop_enclosure,
    "espresso_machine": _split_espresso_machine,
    "hair_dryer": _split_hair_dryer,
    "handheld_console": _split_handheld_console,
    "perforated_lamp": _split_perforated_lamp,
    "electric_kettle": _split_electric_kettle,
    "tws_cradle": _split_tws_cradle,
}


def segment_production_parts(
    mesh: trimesh.Trimesh,
    product_type: Optional[str] = "auto",
    *,
    max_parts: int = 8,
    native_parts: Optional[List[Tuple[str, trimesh.Trimesh]]] = None,
    target_parts: Optional[int] = None,
) -> ProductionSplitResult:
    """Segment `mesh` into product-semantic manufacturing BOM parts according to `product_type`.

    Auto considers native parts, existing solids, then structural cross sections.
    When `product_type` is `None`, `"generic"`, unknown, or a semantic locator
    cannot locate confident structural seams, returns `ProductionSplitResult` with
    `fallback=True` so Track C can defer cleanly to the generic planner.
    """
    ptype = (product_type or "generic").strip().lower()
    if ptype == "auto" and max_parts < 1:
        raise ValueError("max_parts must be positive")
    if target_parts is not None and (ptype != "auto" or not 1 <= target_parts <= max_parts):
        raise ValueError("target_parts requires product_type='auto' and 1 <= target_parts <= max_parts")
    if ptype != "auto" and ptype not in _RECIPES:
        return ProductionSplitResult(
            product_type=ptype,
            parts=[],
            fallback=True,
            notes=[f"Product type {ptype!r} routed to generic geometric planner"],
        )

    man = to_manifold(mesh)
    if man is None or man.status() != m3d.Error.NoError or man.volume() <= 1e-2:
        return ProductionSplitResult(
            product_type=ptype,
            parts=[],
            fallback=True,
            notes=[f"{ptype}: input mesh is not manifold; falling back to generic planner"],
        )

    try:
        if ptype == "auto":
            from .auto_split import automatic_parts

            result, man = automatic_parts(man, max_parts, native_parts, target_parts)
        else:
            result = _RECIPES[ptype](mesh, man)
        if not result.fallback:
            # Compare before joints, shelling or print clearance deliberately change volume.
            split_volume = sum(float(p.mesh.volume) for p in result.parts)
            result.volume_delta_mm3 = split_volume - man.volume()
            if not np.isclose(split_volume, man.volume(), rtol=1e-6, atol=0.01):
                raise ValueError(f"Split volume changed from {man.volume():.6f} to {split_volume:.6f} mm³")
        return result
    except Exception as exc:
        return ProductionSplitResult(
            product_type=ptype,
            parts=[],
            fallback=True,
            notes=[f"{ptype} locator exception ({exc}); falling back to generic planner"],
        )
