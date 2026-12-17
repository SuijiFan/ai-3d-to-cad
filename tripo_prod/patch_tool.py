"""Find surface anomalies or apply an explicitly selected plan to a calibrated GLB/STL."""

import argparse
import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import trimesh

from .patch_repair import repair_patch
from .patch_scan import scan_patches


def digest(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def load_surface(source, size):
    if not np.isfinite(size) or size <= 0:
        raise ValueError("Specify the physical maximum dimension in mm")
    mesh = trimesh.load_mesh(source, skip_materials=True)
    mesh.merge_vertices(merge_tex=True, merge_norm=True)
    f = mesh.faces
    keep = (f[:, 0] != f[:, 1]) & (f[:, 0] != f[:, 2]) & (f[:, 1] != f[:, 2])
    removed = int((~keep).sum())
    if removed:
        mesh.update_faces(keep)
        mesh.remove_unreferenced_vertices()
    mesh.apply_translation(-mesh.bounds.mean(axis=0))
    mesh.apply_scale(size/mesh.extents.max())
    return mesh, removed


def _topology(mesh):
    return dict(closed_volume=bool(mesh.is_volume), bodies=int(mesh.body_count),
                faces=len(mesh.faces), vertices=len(mesh.vertices), euler=int(mesh.euler_number))


def _apply(mesh, patches):
    rows = []
    for i, p in enumerate(patches):
        center = np.asarray(p["center_mm"], float)
        limit = p["max_move_mm"]
        if not np.isfinite(limit) or limit <= 0:
            raise ValueError("Specify a positive displacement budget")
        if any(np.linalg.norm(center-q["center_mm"]) < 2*(p["radius_mm"]+q["radius_mm"])
               for q in patches[:i]):
            raise ValueError("Overlapping repair collars require a joint review")
        candidate, report = repair_patch(mesh, center, p["normal"], p["radius_mm"])
        rows.append(report)
        if not report["applied"]:
            return None, rows
        if report["max_move_mm"] > limit:
            report.update(applied=False, reason="movement_budget")
            return None, rows
        mesh = candidate
    return mesh, rows


def run(source, out, *, size=None, radius=None, plan=None):
    sha = digest(source)
    if plan is not None:
        spec = json.loads(plan.read_bytes())
        if spec["source_sha256"] != sha or not spec["patches"]:
            raise ValueError("Select at least one repair on the same source file")
        size = spec["size_mm"]
    mesh, removed = load_surface(source, size)
    report = dict(source=source.name, source_sha256=sha, size_mm=size,
                  frame="input axes, mm, centered bounding box", collapsed_faces_removed=removed,
                  ready_for_production=False)
    out.mkdir(parents=True, exist_ok=False)
    if plan is None:
        report.update(candidates=scan_patches(mesh, radius), patches=[])
        name = "review.json"
    else:
        name = "audit.json"
        report.update(input=_topology(mesh), plan_sha256=digest(plan), passed=False)
        (out/"plan.json").write_bytes(plan.read_bytes())
        if not report["input"]["closed_volume"]:
            report["reason"] = "input_not_closed"
        else:
            fixed, rows = _apply(mesh, spec["patches"])
            report["attempts"] = rows
            if fixed is not None:
                del mesh
                if source.suffix.lower() in (".glb", ".gltf"):
                    fixed.apply_transform([[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0], [0, 0, 0, 1]])
                report["output_axes"] = "Z up for GLB/glTF, unchanged for STL"
                with TemporaryDirectory(dir=out) as tmp:
                    stl = Path(tmp)/"repaired.stl"
                    fixed.export(stl)
                    del fixed
                    report["readback"] = _topology(trimesh.load_mesh(stl))
                    if report["input"] == report["readback"]:
                        (out/"parts").mkdir()
                        report.update(passed=True, sha256={"parts/repaired.stl":digest(stl)})
                        stl.rename(out/"parts/repaired.stl")
                    else:
                        report["reason"] = "export_changed_topology"
    (out/name).write_text(json.dumps(report, indent=2, allow_nan=False), encoding="utf8")
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--size", type=float, help="Calibrated maximum dimension, mm")
    parser.add_argument("--radius", type=float, help="Candidate search radius, mm")
    parser.add_argument("--plan", type=Path, help="Reviewed locations and movement budgets")
    args = parser.parse_args()
    if (args.plan and (args.size or args.radius)) or (not args.plan and not (args.size and args.radius)):
        parser.error("Use --size and --radius for a scan or --plan to repair")
    result = run(**vars(args))
    print(json.dumps(result, indent=2))
    raise SystemExit(0 if result.get("passed", True) else 1)
