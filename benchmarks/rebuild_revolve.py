"""Replay periodic CAD reconstruction on a local, Y-up Tripo GLB."""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import trimesh

from tripo_prod.revolve_rebuild import rebuild
from tripo_prod.port_refine import PortRule


def run(source: Path, out: Path, height: float, plan: Path | None = None) -> dict:
    digest = hashlib.sha256(source.read_bytes()).hexdigest()
    rules = ()
    if plan is not None:
        intent = json.loads(plan.read_bytes())
        if intent["source_sha256"] != digest or intent["height_mm"] != height or not intent["ports"]:
            raise ValueError("Port plan must match the source hash and height and contain at least one rule")
        rules = tuple(PortRule(**item) for item in intent["ports"])
    mesh = trimesh.load_mesh(source, skip_materials=True)
    mesh.merge_vertices(merge_tex=True, merge_norm=True)
    mesh.apply_transform([[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0], [0, 0, 0, 1]])
    scale = height/mesh.extents[2]
    mesh.apply_scale(scale)
    center = mesh.bounds.mean(axis=0)
    center[2] = mesh.bounds[0, 2]
    mesh.apply_translation(-center)
    out.mkdir(parents=True, exist_ok=False)
    mesh.export(out/"raw.stl")
    report = rebuild(mesh, out, rules=rules)
    if plan is not None:
        (out/"port_plan.json").write_text(json.dumps(intent, indent=2), encoding="utf8")
    report["source"] = {"path":source.as_posix(), "sha256":digest,
                        "height_mm":height, "axis_transform":"x,-z,y", "scale":scale,
                        "translation_mm":(-center).tolist(), "euler":int(mesh.euler_number),
                        "volume_mm3":mesh.volume, "faces":len(mesh.faces)}
    report["sha256"] = {p:hashlib.sha256((out/p).read_bytes()).hexdigest()
                        for p in ["raw.stl", "parts/diffuser.stl", "assembly.step"] + (["port_plan.json"] if plan else [])}
    report["ready_for_production"] = False
    (out/"audit.json").write_text(json.dumps(report, indent=2, allow_nan=False), encoding="utf-8")
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("--source", type=Path, default=Path("benchmark_out/real_stress_v09/tripo_inputs/03_class_a_aroma_diffuser.glb"))
    parser.add_argument("--height", type=float, default=155.)
    parser.add_argument("--port-plan", type=Path, help="Source-bound port shape and minimum cylindrical land rules")
    args = parser.parse_args()
    result = run(args.source, args.out, args.height, args.port_plan)
    print(json.dumps({k:v for k, v in result.items() if k!="rotation_profile"}, indent=2))
    print("Lathe P95 (mm)", result["rotation_profile"]["p95_mm"])
    raise SystemExit(0 if result["passed"] else 1)
