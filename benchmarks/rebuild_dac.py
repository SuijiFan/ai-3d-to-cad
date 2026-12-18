"""Recover the panel from a raw Tripo GLB, or edit parameters and rebuild."""

import argparse
import hashlib
import json
from pathlib import Path

import trimesh

from tripo_prod.exterior_audit import audit_exterior
from tripo_prod.panel_rebuild import build, deviation, export, fit, inspect_exports, read_console


def _sha(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def fit_checks(metrics):
    # Prototype fidelity budgets, not shop tolerances. Check small controls
    # independently so the much larger housing cannot mask a missed control.
    return dict(exterior_p95_under_0_5_mm=metrics["all_surface"]["p95_mm"] < .5,
                exterior_p99_under_1_mm=metrics["all_surface"]["p99_mm"] < 1.,
                dial_p95_under_1_mm=all(d["p95_mm"] < 1. for d in metrics["dials"].values()))


def exterior(raw, meshes, params, details, source_hash, hashes, out, *, counterbores=()):
    """Declare the actual cutter/clearance volumes from panel_rebuild.build."""
    cfg = params["construction"]
    zones = [
        dict(name=f"base_counterbore_{i}", views=["-Z"], center_mm=[x, y, 0], normal=[0, 0, 1],
             radius_mm=3.2, axial_mm=[-1, cfg["base_mm"]+10])
        for i, (x, y) in enumerate(details["bosses"], 1)]
    for name, pose in details["controls"].items():
        zones.append(dict(name=name+"_seat", views=["+X", "-X", "+Y", "-Y", "+Z"], **pose,
                          radius_mm=params["controls"][name]["radius_mm"]+cfg["radial_margin_mm"],
                          axial_mm=[-cfg["recess_depth_mm"], cfg["under_knob_mm"]]))
    zones.extend(counterbores)
    result = audit_exterior(raw, trimesh.util.concatenate(list(meshes.values())), declared=zones)
    result.update(source_sha256=source_hash, sha256=hashes,
                  declaration_rule="Report all over-budget samples. Attribute a ray only when every over-budget endpoint is in the same declared cylinder and view.",
                  changes=f"{len(details['bosses'])} boss paths and {len(counterbores)} service counterbores. Three recessed dial seats including the running gap. No dial tops or whole panels exempted.")
    (out/"exterior.json").write_text(json.dumps(result, indent=2, allow_nan=False), encoding="utf8")
    return result


def review_existing(source, existing, out):
    """Recheck the registered source and released STL files without rebuilding them."""
    previous = json.loads((existing/"audit.json").read_bytes())
    params = json.loads((existing/"parameters.json").read_bytes())
    files = ["parameters.json", *[f"parts/{key}.stl" for key in previous["parts"]]]
    hashes = {key:_sha(existing/key) for key in files}
    if _sha(source) != previous["source_sha256"] or any(previous["sha256"][k] != v for k, v in hashes.items()):
        raise ValueError("Geometry differs from the saved DAC audit")
    raw, transform = read_console(source, params["width_mm"])
    if transform.tolist() != previous["source_to_mm"]:
        raise ValueError("Source registration differs from the saved DAC audit")
    meshes = {key:trimesh.load_mesh(existing/"parts"/f"{key}.stl", process=False) for key in previous["parts"]}
    out.mkdir(parents=True, exist_ok=False)
    return exterior(raw, meshes, params, previous["features"], previous["source_sha256"], hashes, out)


def review(source, out, raw, transform, params, parts, details, *, edited=False):
    meshes, report = inspect_exports(out, parts, params, details)
    metrics = deviation(raw, meshes, params)
    files = ["parameters.json", "raw.stl", "assembly.step", *["parts/"+key+".stl" for key in parts]]
    checks = fit_checks(metrics)
    hashes = {key:_sha(out/key) for key in files}
    source_hash = _sha(source)
    local = exterior(raw, meshes, params, details, source_hash, hashes, out)
    checks["local_exterior"] = local["passed"]
    report.update(passed=all(checks.values()), fit_checks=checks, ready_for_production=False, edited_parameters=edited,
                  source=source.name, source_sha256=source_hash, source_to_mm=transform.tolist(),
                  raw_triangles=len(raw.faces), merged_vertices=len(raw.vertices),
                  raw_volume_mm3=float(raw.volume), deviation=metrics, features=details,
                  sha256={**hashes, "exterior.json":_sha(out/"exterior.json")},
                  assumptions=[
                      "Single closed, upright two-plane desktop controller. Width calibrated by the caller.",
                      "Shared left/right draft, ideal planes and right circular dials normal to the panel.",
                      "Added cavity, fastener bosses, lap joint, clearances and D sockets are design choices.",
                      "No electronics, fasteners, encoder retention or physical assembly test."])
    (out/"audit.json").write_text(json.dumps(report, indent=2, allow_nan=False), encoding="utf8")
    return report


def run(source, out, width=165., parameters=None):
    raw, transform = read_console(source, width)
    params = fit(raw.vertices) if parameters is None else json.loads(parameters.read_bytes())
    parts, details = build(params)
    out.mkdir(parents=True, exist_ok=False)
    (out/"parameters.json").write_text(json.dumps(params, indent=2), encoding="utf8")
    raw.export(out/"raw.stl")
    export(parts, out)
    return review(source, out, raw, transform, params, parts, details, edited=parameters is not None)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("source", type=Path)
    cli.add_argument("out", type=Path)
    cli.add_argument("--width", type=float, default=165., help="Raw reference width, mm")
    mode = cli.add_mutually_exclusive_group()
    mode.add_argument("--parameters", type=Path, help="Rebuild from an edited parameters.json")
    mode.add_argument("--review-existing", type=Path, help="Audit saved parts against the raw GLB without rebuilding")
    args = cli.parse_args()
    if args.review_existing:
        report = review_existing(args.source, args.review_existing, args.out)
        print(json.dumps(report["views"], indent=2))
    else:
        report = run(args.source, args.out, args.width, args.parameters)
        print(json.dumps(report["deviation"], indent=2))
    raise SystemExit(0 if report["passed"] else 1)
