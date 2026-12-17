"""Plan-specified flat cuts for printing. Assembly parts stay in their original frame."""

from io import BytesIO
import math

import numpy as np
import trimesh

from .design_plan import DesignPlan
from .preprocess import from_manifold, to_manifold


def _guard(name, x, bounds, plan):
    for zone in [*plan.protected, *plan.keepouts]:
        if (zone.min_mm[0] <= x <= zone.max_mm[0]
                and np.all(bounds[1, 1:] >= zone.min_mm[1:])
                and np.all(bounds[0, 1:] <= zone.max_mm[1:])):
            raise ValueError(f"{name} cut at X={x} crosses reserved region {zone.name}")
    for op in plan.operations:
        if op.op == "pivot":
            pad = max(op.head_radius_mm, op.radius_mm + op.clearance_mm + op.min_wall_mm)
            lo, hi = sorted((op.start_mm[0], op.end_mm[0]))
            if name == op.name or (name in (op.base, op.mate) and lo-pad <= x <= hi+pad):
                raise ValueError(f"{name} cut at X={x} crosses pivot {op.name}")
        if op.op == "button" and name in (op.part, op.name):
            if abs(x - op.center_mm[0]) <= op.lip_radius_mm + op.clearance_mm:
                raise ValueError(f"{name} cut at X={x} crosses button {op.name}")
        if op.op == "locators" and name in (op.base, op.mate):
            # Match the compensated 64-sided socket and its clearance.
            radius = (op.radius_mm + op.clearance_mm + op.wall_mm) / math.cos(math.pi / 64)
            if any(abs(x - cx) <= radius + op.clearance_mm for cx, _ in op.centers_mm):
                raise ValueError(f"{name} cut at X={x} crosses a locator")


def _readback(name, solid):
    mesh = from_manifold(solid)
    restored = trimesh.load_mesh(BytesIO(mesh.export(file_type="stl")), file_type="stl")
    check = to_manifold(restored)
    if (not restored.is_volume or restored.euler_number != mesh.euler_number or check is None
            or sum(c.volume() > 0 for c in check.decompose()) != 1
            or not math.isclose(restored.volume, solid.volume(), rel_tol=1e-6, abs_tol=1e-5)):
        raise ValueError(f"{name}: section must survive STL readback as one watertight solid")
    return restored


def section_for_print(meshes: dict[str, trimesh.Trimesh], plan: DesignPlan) -> tuple[dict[str, trimesh.Trimesh], dict]:
    """Return a print-only set in increasing local X order with no kerf or added material."""
    cuts = {item.part: item.cuts_x_mm for item in plan.print_sections}
    if cuts.keys() - meshes.keys():
        raise ValueError("Unknown part requested for print sections")
    output, records = {}, {}
    for name, mesh in meshes.items():
        xs = cuts.get(name, [])
        sections, seams = [], []
        pieces = [(name, mesh)]
        if xs:
            limits = [mesh.bounds[0, 0], *xs, mesh.bounds[1, 0]]
            if not np.all(np.diff(limits) > 0):
                raise ValueError(f"{name}: cuts must increase strictly inside the X bounds")
            remaining = to_manifold(mesh)
            if remaining is None or not mesh.is_volume:
                raise ValueError(f"{name}: invalid print source")
            pieces = []
            for i, x in enumerate(xs, 1):
                _guard(name, x, mesh.bounds, plan)
                before = remaining.surface_area()
                remaining, left = remaining.split_by_plane((1, 0, 0), x)
                # Cutting adds two identical faces, even for a perforated shell.
                area = (left.surface_area() + remaining.surface_area() - before) / 2
                if not math.isfinite(area) or area <= 1e-7:
                    raise ValueError(f"{name} has no bonding face at X={x}")
                label = f"{name}_{i}"
                seams.append(dict(x_mm=x, left=label, right=f"{name}_{i+1}", contact_area_mm2=area))
                pieces.append((label, _readback(label, left)))
            label = f"{name}_{len(xs)+1}"
            pieces.append((label, _readback(label, remaining)))
        for label, piece in pieces:
            if xs and (label in meshes or label in output):
                raise ValueError(f"Duplicate print section name: {label}")
            output[label] = piece
            sections.append(dict(name=label, bounds_mm=piece.bounds.tolist(), volume_mm3=float(piece.volume)))
        total = sum(s["volume_mm3"] for s in sections)
        if not math.isclose(total, mesh.volume, rel_tol=1e-6, abs_tol=1e-5):
            raise ValueError(f"{name}: section volume mismatch after STL readback")
        records[name] = dict(sections=sections, seams=seams, source_volume_mm3=float(mesh.volume),
                             sections_volume_mm3=total, volume_error_mm3=abs(float(mesh.volume) - total))
    return output, dict(passed=True, method="Local X butt joints for bonding; bond strength unverified", parts=records)
