"""Measure two perpendicular repairs on one synthetic controller enclosure."""
import argparse
import json
from datetime import datetime
from pathlib import Path

import numpy as np
import trimesh

from tripo_prod.patch_tool import digest


def relief_axis(v):
    return 16 + 3*np.cos(.17*v)


def fixture(out):
    """Cut a through port in the roof and a blind connector recess in the front."""
    out.mkdir(parents=True, exist_ok=False)
    body = trimesh.creation.box([96, 64, 60])
    for _ in range(7):
        body = body.subdivide()
    p = body.vertices
    core = np.clip(p, [-43, -27, -25], [43, 27, 25])
    d = p-core
    p[:] = core+5*d/np.linalg.norm(d, axis=1)[:, None]
    for axis, height, sign in [(2, 30, 1), (1, -32, -1)]:
        face = p[:, axis] == height
        u, v = p[face][:, [0, 3-axis]].T
        taper = np.clip(np.minimum(43-abs(u), 25-abs(v))/3, 0, 1)
        wave = .033*np.sin(1.8*u+.5*v) + .017*np.cos(1.4*v-.65*u)
        relief = sign*.95*np.exp(-.5*((u-relief_axis(v))/1.25)**2)
        p[face, axis] += sign*taper*(wave+relief)
    port = trimesh.creation.cylinder(radius=6.2, height=90, sections=72)
    port.apply_translation([-17, 3, 0])
    # An open underside leaves a 6 mm roof and a 3 mm sleeve around the port.
    cavity = trimesh.creation.box([84, 40, 56])
    cavity.apply_translation([0, 1, -4])
    sleeve = trimesh.creation.cylinder(radius=9.2, height=90, sections=72)
    sleeve.apply_translation([-17, 3, 0])
    cavity = trimesh.boolean.difference([cavity, sleeve], engine="manifold")
    recess = trimesh.creation.box([19.7, 11.4, 14.6])
    recess.apply_translation([-17, -29, 1])
    shell = trimesh.boolean.difference([body, cavity, port, recess], engine="manifold")
    source, plan = out/"source.stl", out/"plan.json"
    shell.export(source)
    center = shell.bounds.mean(axis=0)
    panels = [dict(center_mm=(point-center).tolist(), normal=normal, u_axis=[1, 0, 0],
                   width_mm=80, height_mm=46)
              for point, normal in [([0, 0, 30], [0, 0, 1]), ([0, -32, 0], [0, -1, 0])]]
    spec = dict(source_sha256=digest(source), size_mm=96, max_move_mm=.2, panels=panels)
    plan.write_text(json.dumps(spec, indent=2), encoding="utf8")
    return source, plan


def evaluate(source, product):
    """Score actual STL coordinates on fixed masks, without reading optimizer labels."""
    original = trimesh.load_mesh(source, process=False)
    center = original.bounds.mean(axis=0)
    before = (original.triangles-center).astype("f")
    after = trimesh.load_mesh(product, process=False).triangles
    if before.shape != after.shape:
        return dict(passed=False, reason="triangle_count_changed")
    changed = np.any(before != after, axis=(1, 2))
    x, y, z = original.triangles.transpose(2, 0, 1)
    port = np.hypot(x+17, y-3)-6.2
    recess = np.hypot(np.maximum(abs(x+17)-9.85, 0), np.maximum(abs(z-1)-7.3, 0))
    locked = dict(port=port <= .6,
                  recess=(abs(x+17) <= 10.35) & (abs(z-1) <= 7.8) & (y < -22),
                  interior=(abs(x) <= 42) & (abs(y-1) <= 20) & (z <= 24) & (z > -30),
                  corner=(y <= -27) & (z >= 25))
    allowed = np.zeros(len(before), dtype=bool)
    views = {}
    for name, v, depth, axis, plane, clearance in [("roof", y, z, 2, 30, port),
                                                   ("front", z, y, 1, -32, recess)]:
        inside = (abs(x) < 40) & (abs(v) < 23) & (abs(depth-plane) < 1.2)
        allowed |= inside.all(axis=1)
        distance = abs(x-relief_axis(v))
        locked[name] = inside & (distance <= .7) & (abs(v) < 18)
        # Include unchanged points. Neither predicted locks nor movement define this sample.
        far = inside & (abs(x) < 34) & (abs(v) < 16) & (distance >= 10) & (clearance >= 8)
        truth, idx = np.unique(original.triangles[far], return_index=True, axis=0)
        truth[:, axis] = plane
        raw, final = [float(np.sqrt(np.mean(np.sum((t[far][idx]+center-truth)**2, axis=1))))
                      for t in (before, after)]
        views[name] = dict(samples=len(idx), before_rms_mm=raw, after_rms_mm=final,
                           rms_drop=1-final/raw)
    protected = {k: dict(faces=int(m.any(axis=1).sum()),
                         changed=int((changed & m.any(axis=1)).sum())) for k, m in locked.items()}
    outside = int((changed & ~allowed).sum())
    move = float(np.linalg.norm(after-before, axis=2).max())
    mesh = trimesh.load_mesh(product)
    topology = bool(mesh.is_volume and mesh.body_count == 1 and mesh.euler_number == 0)
    passed = (topology and move <= .20001 and not outside
              and all(v["rms_drop"] >= .5 for v in views.values())
              and all(zone["faces"] and not zone["changed"] for zone in protected.values()))
    return dict(passed=passed, views=views, protected=protected, outside_changed=outside,
                max_move_mm=move, single_closed_body_with_one_tunnel=topology)


def run(out):
    from tripo_prod.multiview_tool import run as optimize

    source, plan = fixture(out)
    audit = optimize(source, plan, out/"result")
    if audit["passed"]:
        report = evaluate(source, out/"result"/"product.stl")
    else:
        report = dict(passed=False, reason=audit["reason"])
    (out/"report.json").write_text(json.dumps(report, indent=2, allow_nan=False), encoding="utf8")
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, help="New output directory")
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    root = parser.parse_args().out or Path("benchmark_out/multiview/challenge")/stamp
    print(root)
    result = run(root)
    print(json.dumps(result, indent=2))
    raise SystemExit(0 if result["passed"] else 1)
