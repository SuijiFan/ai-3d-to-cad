"""Inspect, probe and execute version-bound local design plans in millimetres."""

import argparse
import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import manifold3d as m3d
import numpy as np
import trimesh

from .design_audit import audit_parts
from .model_views import PART_COLORS, render_section, render_views
from .preprocess import from_manifold, to_manifold


def _write(path, data):
    path.write_text(json.dumps(data, indent=2, ensure_ascii=False, allow_nan=False), encoding="utf-8")


def _fresh(folder):
    folder.mkdir(parents=True, exist_ok=True)
    if any(folder.iterdir()):
        raise FileExistsError(f"Use an empty output directory: {folder}")


def _fingerprint(vertices, faces):
    h = hashlib.sha256()
    for data in (vertices, faces):
        h.update(str(data.shape).encode())
        h.update(data.tobytes())
    return h.hexdigest()


def _unit(v):
    a = np.asarray(v, dtype=float)
    if a.shape != (3,) or not 1e-8 < np.linalg.norm(a) < np.inf:
        raise ValueError("Provide finite nonzero directions with independent front and right axes")
    return a / np.linalg.norm(a)


def inspect_model(source: Path, out: Path, *, front: list[float], right: list[float],
                  units: str = "mm", tolerance_mm: float = 0.03) -> dict:
    """Set +Z toward the viewer, +X to the right, origin at bounding box centre."""
    _fresh(out)
    z, x = _unit(front), _unit(right)
    x = _unit(x - (x @ z) * z)
    rotation = np.stack([x, np.cross(z, x), z])
    if source.suffix.lower() not in {".stl", ".glb"} or units not in {"m", "cm", "mm"}:
        raise ValueError("Expected STL or GLB with units m, cm or mm")
    if not 0 <= tolerance_mm <= 0.1:
        raise ValueError("Inspection tolerance must be between 0 and 0.1 mm")
    scale = {"m": 1000, "cm": 10, "mm": 1}[units]
    raw = trimesh.load_mesh(source, skip_materials=True)
    raw.apply_scale(scale)
    raw.merge_vertices(merge_tex=True, merge_norm=True)
    body = to_manifold(raw)
    if body is None or not raw.is_volume or len(body.decompose()) != 1:
        raise ValueError("Inspect one closed, oriented solid. Repair or isolate components first.")
    volume = body.volume()
    if tolerance_mm:
        body = body.simplify(tolerance_mm)
    # Simplification can isolate microscopic shells even on a single solid.
    shells = sorted(body.decompose(), key=lambda s: s.volume(), reverse=True)
    debris = [dict(faces=s.num_tri(), signed_mm3=s.volume(), bounds_mm=list(s.bounding_box()))
              for s in shells[1:]]
    if any(s.num_tri() > 6 or abs(s.volume()) > 2e-5 or
           np.ptp(np.asarray(s.bounding_box()).reshape(2, 3), axis=0).max() > 0.5
           for s in shells[1:]):
        raise ValueError("Simplification disconnected the model. Reduce tolerance_mm.")
    body = shells[0]
    body = body.transform(np.column_stack([rotation, np.zeros(3)]))
    shift = -np.asarray(body.bounding_box()).reshape(2, 3).mean(axis=0)
    local = from_manifold(body.translate(shift))
    if not local.is_volume or len(body.decompose()) != 1 or abs(local.volume / volume - 1) > 0.001:
        raise ValueError("Inspection changed topology or volume by over 0.1%. Reduce tolerance_mm.")
    transform = np.eye(4)
    transform[:3, :3], transform[:3, 3] = rotation * scale, shift
    v, f = local.vertices.astype("<f4"), local.faces.astype("<u4")
    info = dict(source=source.name, source_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
                mesh_sha256=_fingerprint(v, f), input_units=units, tolerance_mm=tolerance_mm,
                source_to_mm=transform.tolist(), mm_to_source=np.linalg.inv(transform).tolist(),
                simplification_debris=debris, source_faces=len(raw.faces), working_faces=len(f), extents_mm=local.extents.tolist(),
                volume_change_pct=float(100 * (local.volume / volume - 1)), bounds_mm=local.bounds.tolist())
    np.savez(out / "model.npz", vertices=v, faces=f)
    _write(out / "inspection.json", info)
    render_views({"body": local}, out / "views.png", title="Inspection  /  +Z front")
    return info


def _load(folder):
    info = json.loads((folder / "inspection.json").read_text(encoding="utf-8"))
    with np.load(folder / "model.npz", allow_pickle=False) as data:
        v, f = data["vertices"], data["faces"]
    if _fingerprint(v, f) != info["mesh_sha256"]:
        raise ValueError("Mesh changed since inspection. Reinspect and replan.")
    body = to_manifold(trimesh.Trimesh(v, f, process=False))
    if body is None:
        raise ValueError("Invalid inspection mesh")
    return body, info


def load_model(folder: Path) -> m3d.Manifold:
    return _load(folder)[0]


def probe(folder: Path, xy_mm: list[list[float]]) -> list[dict]:
    """Return all surface hits along -Z. Multiple intervals are possible."""
    body = load_model(folder)
    low, high = np.array(body.bounding_box()).reshape(2, 3)[:, 2]
    points = np.asarray(xy_mm, dtype=float)
    if points.ndim != 2 or points.shape[1] != 2 or not np.isfinite(points).all():
        raise ValueError("Expected a list of [x, y] positions")
    rows = []
    for x, y in points.tolist():
        hits = body.ray_cast([x, y, high + 1], [x, y, low - 1])
        rows.append(dict(xy_mm=[x, y], hits=[dict(z_mm=h.position[2], normal=list(h.normal),
                                                    face_id=h.face_id) for h in hits]))
    return rows


def _tool(box, grow=0.0, axial=0.0):
    lo, hi = np.asarray(box.min_mm), np.asarray(box.max_mm)
    radius = getattr(box, "radius_mm", 0)
    width = hi[:2] - lo[:2] - 2 * radius
    if np.any(width <= 0):
        raise ValueError("Corner radius must be smaller than half each XY dimension")
    profile = m3d.CrossSection.square(width.tolist(), center=True)
    if radius + grow:
        profile = profile.offset(radius + grow, circular_segments=64)
    center = (lo + hi) / 2
    tool = profile.extrude(hi[2] - lo[2] + 2 * axial).translate([*center[:2], lo[2] - axial])
    angle = getattr(box, "rotate_z_deg", 0.)
    return tool.rotate([0, 0, angle]) if angle else tool


def _volume(solid):
    value = solid.volume()
    if solid.status() != m3d.Error.NoError or not np.isfinite(value) or value < -1e-7:
        raise ValueError(f"Invalid boolean result ({solid.status()}, {value} mm³)")
    return max(0.0, value)


def _apply(parts, op):
    spec = op.model_dump(exclude={"op"})
    if op.op == "feature":
        from .mechanism import feature
        return feature(parts, op)
    if op.op == "pivot":
        from .pivot import add_pivot
        return add_pivot(parts, spec)
    if op.op == "locators":
        from .fit_features import add_locators
        return add_locators(parts, spec)
    a = parts[op.part]
    if op.op == "button":
        from .button import add_button
        return add_button(parts, spec)
    if op.op == "hollow":
        from .design_tooling import hollow
        parts[op.part], report = hollow(a, op.wall_mm, op.pitch_mm)
        return report
    if op.op == "pocket":
        cutter = _tool(op)
        distance = op.min_skin_mm
        outer = _tool(op, distance / np.cos(np.pi / 64), distance)
        if _volume(outer - a) > 1e-6:
            raise ValueError(f"Pocket breaches the {distance:g} mm skin allowance")
        parts[op.part] = a - cutter
        return dict(cavity_volume_mm3=_volume(cutter), min_skin_mm=distance)
    if op.op == "extract":
        tool = _tool(op)
        parts[op.name] = a ^ tool
        parts[op.part] = a - (_tool(op, op.gap_mm) if op.gap_mm else tool)
        if _volume(parts[op.name]) <= 0 or _volume(parts[op.part]) <= 0:
            raise ValueError("Extraction missed the target or consumed it")
        return dict(extracted_mm3=_volume(parts[op.name]), lateral_gap_mm=op.gap_mm,
                    kerf_mm3=_volume(a) - _volume(parts[op.name]) - _volume(parts[op.part]))
    # Rebuild the evaluated surface before cutting. Retaining prior boolean
    # provenance on a hollow body can change the integral at a later cut.
    surface = m3d.Manifold(a.to_mesh64())
    pos, neg = surface.split_by_plane([0, 0, 1], op.z_mm)
    reconstruction = abs(_volume(surface) - _volume(a))
    if reconstruction > max(1e-5, 1e-7 * _volume(a)):
        raise ValueError(f"Surface reconstruction changed volume by {reconstruction:.8g} mm³")
    error = abs(_volume(pos) + _volume(neg) - _volume(surface))
    if min(_volume(pos), _volume(neg)) <= 0 or error > 1e-5:
        raise ValueError("Parting plane missed the material or failed volume conservation")
    del parts[op.part]
    parts[op.positive], parts[op.negative] = pos, neg
    return dict(volume_error_mm3=error, surface_rebuild_error_mm3=reconstruction)


def _protection(body, parts, regions):
    for box in regions:
        expected = body ^ _tool(box)
        original = _volume(expected)
        difference = expected - parts[box.owner]
        if difference.status() != m3d.Error.NoError or not np.isfinite(difference.volume()):
            raise ValueError("Invalid protection check")
        missing = abs(difference.volume())
        # Float32 STL vertices move very slightly when a new seam splits a triangle.
        limit = max(1e-5, original * 1e-6)
        yield dict(name=box.name, owner=box.owner, original_mm3=original, missing_mm3=missing,
                   tolerance_mm3=limit, passed=original > limit and missing <= limit)


def _fdm(meshes, plan, folder, report):
    from .assembly import _export_production_stl
    from .print_optimizer import optimize_print_orientation
    from .print_profiles import (check_hardware_material_compatibility,
                                 get_material_profile, get_printer_profile)
    printer = get_printer_profile(plan.printer)
    material = get_material_profile(plan.material)
    ok, issues = check_hardware_material_compatibility(printer, material)
    if not ok:
        raise ValueError(", ".join(issues))
    folder.mkdir()
    if plan.print_sections:
        from .print_sections import section_for_print
        meshes, report["print_sections"] = section_for_print(meshes, plan)
    checks = report["print_orientations"] = {}
    pin_bases = {p.name: _unit(np.array(p.start_mm) - p.end_mm)
                 for p in plan.operations if p.op == "pivot"}
    for name, mesh in meshes.items():
        oriented, transform, stats = optimize_print_orientation(
            mesh, printer, preferred_down_normal=pin_bases.get(name), seat_flat_tol_mm=0, require_stable=True)
        checks[name] = dict(**stats, assembly_to_print=transform.tolist())
        if not stats["fits_bed"]:
            report["bed_failure"] = dict(part=name, bounds_mm=mesh.bounds.tolist(),
                                         bed_mm=[printer.bed_x_mm, printer.bed_y_mm, printer.usable_z_mm])
            raise ValueError(f"{name}: no stable tested orientation fits {printer.name}")
        _export_production_stl(oriented, folder / f"{name}.stl")


def _previews(meshes, plan, folder):
    # Space successive removals even if several parts leave along the same axis.
    moves = {r.part: (np.asarray(r.direction) / np.linalg.norm(r.direction) * r.distance_mm *
                      (len(plan.removals) - i)).tolist() for i, r in enumerate(plan.removals)}
    if plan.mechanism is not None:
        # Diagram offsets, separate from actual withdrawal distances in the audit.
        span = max(max(m.extents) for m in meshes.values())
        for i, (name, shift) in enumerate(moves.items()):
            moves[name] = (_unit(shift) * span * (.18 + .52*(1-i/len(moves)))).tolist()
    render_views(meshes, folder / "views.png", title=plan.title, explode=moves)
    render_section(meshes, folder / "section.png", offset_mm=plan.section_y_mm)
    for filename, offsets in [("assembled", {}), ("exploded", moves)]:
        scene = trimesh.Scene()
        for i, (name, mesh) in enumerate(meshes.items()):
            visual = mesh.copy()
            visual.apply_translation(offsets.get(name, [0, 0, 0]))
            visual.apply_scale(0.001)  # X right, Y up, Z front. glTF metres.
            visual.visual.face_colors = [*PART_COLORS[i % len(PART_COLORS)], 255]
            scene.add_geometry(visual, geom_name=name, node_name=name)
        target = folder / f"{filename}.glb"
        target.write_bytes(scene.export(file_type="glb"))
        if set(trimesh.load_scene(target).geometry) != set(meshes):
            raise ValueError(f"Incomplete GLB export: {filename}")


def _verify_exports(body, parts, plan, folder, report):
    from .assembly import _export_production_stl
    (folder / "parts").mkdir()
    meshes = {}
    for name, solid in parts.items():
        target = folder / "parts" / f"{name}.stl"
        _export_production_stl(from_manifold(solid), target)
        meshes[name] = trimesh.load_mesh(target)
    restored = {name: to_manifold(mesh) for name, mesh in meshes.items()}
    # A named keepout in the removal list represents a removable placeholder.
    # Include it during earlier removals as well, never in the physical BOM.
    moving = {r.part for r in plan.removals}
    virtual = {k.name: _tool(k) for k in plan.keepouts if k.name in moving}
    installed = {**restored, **virtual}
    check = report["stl_readback"] = audit_parts(
        installed, removals=[r.model_dump() for r in plan.removals],
        keepouts=[k.model_dump() for k in plan.keepouts if k.name not in moving])
    check["virtual_envelopes"] = list(virtual)
    if not check["passed"]:
        raise ValueError("STL assembly, removal or keepout check failed. See stl_readback.failures.")
    active = {**installed, **{k.name: _tool(k) for k in plan.keepouts if k.name not in moving}}
    for move in plan.removals:
        solid = active.pop(move.part)
        if move.part in virtual:
            # The swept volume of a translating convex box equals the hull of its endpoints.
            delta = (_unit(move.direction) * move.distance_mm).tolist()
            swept = m3d.Manifold.batch_hull([solid, solid.translate(delta)])
            for part, obstacle in active.items():
                if _volume(swept ^ obstacle) > 1e-7:
                    raise ValueError(f"{move.part} cannot pass {part} on the service path")
            report.setdefault("service_paths", []).append(dict(name=move.part, passed=True,
                                                               swept_mm3=_volume(swept), checked=list(active)))
    for op in plan.operations:
        if op.op == "button":
            from .button import verify_button
            verification = verify_button(installed, op.model_dump(exclude={"op"}),
                                         [k.model_dump() for k in plan.keepouts],
                                         [r.model_dump() for r in plan.removals])
            report.setdefault("button_readback", []).append(verification)
    report["protected"] = list(_protection(body, restored, plan.protected))
    for row in report["protected"]:
        if not row["passed"]:
            raise ValueError("Protected material absent or changed: " + row["name"])
    if plan.mechanism is not None:
        from .mechanism import verify_mechanism
        verify_mechanism(restored, {k.name: _tool(k) for k in plan.keepouts}, plan, report)
    if plan.process == "fdm":
        _fdm(meshes, plan, folder / "print", report)
    if plan.process == "injection_concept":
        from .design_tooling import tooling_review
        report["tooling"] = tooling_review(restored, plan.min_draft_deg)
    _previews(meshes, plan, folder)
    if plan.mechanism is not None:
        from .motion_preview import export_motion
        export_motion({k: v for k, v in meshes.items() if k not in report["removed_before_motion"]},
                      plan.mechanism, folder)


def execute_plan(folder: Path, plan: dict, out: Path) -> dict:
    """Rebuild from the inspection each time. Never release rejected candidate files."""
    from .design_plan import DesignPlan
    _fresh(out)
    report = dict(passed=False, ready_for_production=False, stage="schema", operations=[],
                  scope="Digital geometry only. Removal paths sampled. No hardware or physical validation.")
    try:
        spec = DesignPlan.model_validate(plan)
        _write(out / "design_plan.json", spec.model_dump())
        report.update(stage="inspection", mesh_sha256=spec.mesh_sha256, process=spec.process,
                      plan_sha256=hashlib.sha256((out / "design_plan.json").read_bytes()).hexdigest())
        body, info = _load(folder)
        if info["mesh_sha256"] != spec.mesh_sha256:
            raise ValueError("Plan targets a different mesh. Reinspect and replan.")
        parts = {"body": body}
        for index, op in enumerate(spec.operations):
            report["stage"] = f"operations[{index}].{op.op}"
            report["operations"].append(dict(op=op.op, **_apply(parts, op)))
        report["stage"] = "assembly"
        report["solids"] = audit_parts(parts, removals=[], keepouts=[])
        if not report["solids"]["passed"]:
            raise ValueError("Invalid part or assembled intersection. See solids.failures.")
        report["stage"] = "export_check"
        with TemporaryDirectory(dir=out) as temp:
            staging = Path(temp)
            _verify_exports(body, parts, spec, staging, report)
            report["sha256"] = {p.relative_to(staging).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest()
                                for p in staging.rglob("*") if p.is_file()}
            for path in staging.iterdir():
                path.rename(out / path.name)
        report.update(passed=True, stage="digital_review")
    except (ValueError, RuntimeError, OSError) as exc:
        report["error"] = str(exc)
    _write(out / "audit.json", report)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    inspect = commands.add_parser("inspect")
    inspect.add_argument("source", type=Path)
    inspect.add_argument("out", type=Path)
    inspect.add_argument("--front", nargs=3, type=float, required=True)
    inspect.add_argument("--right", nargs=3, type=float, required=True)
    inspect.add_argument("--units", choices=["m", "cm", "mm"], required=True)
    inspect.add_argument("--tolerance-mm", type=float, default=0.03)
    ray = commands.add_parser("probe")
    ray.add_argument("folder", type=Path)
    ray.add_argument("--xy", type=float, nargs=2, action="append", required=True)
    run = commands.add_parser("run")
    run.add_argument("folder", type=Path)
    run.add_argument("plan", type=Path)
    run.add_argument("out", type=Path)
    args = parser.parse_args()
    if args.command == "inspect":
        result = inspect_model(args.source, args.out, front=args.front, right=args.right,
                               units=args.units, tolerance_mm=args.tolerance_mm)
    elif args.command == "probe":
        result = probe(args.folder, args.xy)
    else:
        result = execute_plan(args.folder, json.loads(args.plan.read_text(encoding="utf-8")), args.out)
    print(json.dumps(result, ensure_ascii=False, indent=2))
    if args.command == "run" and not result["passed"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
