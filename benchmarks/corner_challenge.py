"""Measure repair across two tangencies of a ribbed, bent 2 mm shell."""
import argparse
import json
from datetime import datetime
from pathlib import Path

import numpy as np
import trimesh

from tripo_prod.patch_tool import digest


RADIUS = 11.
ARC = RADIUS*np.pi/2
BOX = np.array([[-20., -10., 4.2], [-14., -5., 10.]])


def _shell():
    # Develop both flats and the bend on one lattice. Both tangencies have a
    # single row of vertices so an untouched seam cannot hide between samples.
    path = np.r_[np.arange(-25., 0, .5), np.linspace(0, ARC, 37), ARC+np.arange(.5, 25.1, .5)]
    x, s = np.meshgrid(np.linspace(-40, 40, 161), path)
    theta = np.clip(s/RADIUS, 0., np.pi/2)
    normal = np.stack([np.zeros_like(x), -np.sin(theta), np.cos(theta)], axis=-1)
    base = np.stack([x, np.maximum(-s, 0), np.minimum(ARC-s, 0)], axis=-1)
    rib = x - (11+2.5*np.cos(.16*s))
    taper = np.clip(np.minimum(25+np.minimum(s, ARC-s), 40-abs(x))/3, 0, 1)
    relief = .95*np.exp(-.5*(rib/1.2)**2)
    wave = .031*np.sin(1.72*s+1.22*x) + .015*np.cos(1.51*x-.58*s)
    truth = base + (RADIUS+taper*relief)[..., None]*normal
    outer = truth + (taper*wave)[..., None]*normal
    inner = base + (RADIUS-2)*normal

    ids = np.arange(x.size).reshape(x.shape)
    border = np.r_[ids[:-1, 0], ids[-1, :-1], ids[:0:-1, -1], ids[0, :0:-1]]
    indices = np.stack([ids[:-1, :-1], ids[1:, :-1], ids[1:, 1:], ids[:-1, 1:]], axis=-1)
    front = indices.reshape(-1, 4)
    walls = np.column_stack([border, border+x.size, np.roll(border, -1)+x.size, np.roll(border, -1)])
    quads = np.vstack([front, front[:, ::-1]+x.size, walls])
    faces = np.vstack([quads[:, [0, 1, 2]], quads[:, [0, 2, 3]]])
    mesh = trimesh.Trimesh(np.vstack([outer, inner]).reshape(-1, 3), faces, process=False)
    return mesh, truth.reshape(-1, 3), x.ravel(), s.ravel(), rib.ravel()


def fixture(out):
    out.mkdir(parents=True, exist_ok=False)
    source, plan = out/"source.stl", out/"plan.json"
    mesh = _shell()[0]
    mesh.export(source)
    center = mesh.bounds.astype("f").astype(float).mean(axis=0)
    spec = dict(source_sha256=digest(source), size_mm=80, max_move_mm=.15, min_wall_mm=1.9,
                center_mm=(-center).tolist(), axis=[1, 0, 0], normal=[0, 0, 1],
                angle_deg=90, radius_mm=RADIUS, length_mm=72, before_mm=21, after_mm=21,
                protected_boxes_mm=[(BOX-center).tolist()])
    plan.write_text(json.dumps(spec, indent=2), encoding="utf8")
    return source, plan


def evaluate(source, product):
    """Compare exported STL corners against the analytic lattice in file order."""
    mesh, truth, x, s, rib = _shell()
    original = trimesh.load_mesh(source, process=False)
    center = original.bounds.mean(axis=0)
    if not np.array_equal(original.triangles, mesh.triangles.astype("f")):
        raise ValueError("unexpected_fixture")
    before = (original.triangles-center).astype("f")
    after = trimesh.load_mesh(product, process=False).triangles
    if before.shape != after.shape:
        return dict(passed=False, reason="triangle_count_changed")
    moved = np.any(before != after, axis=(1, 2))
    inner = mesh.faces >= x.size
    boundary = (abs(x) >= 36) | (s <= -21) | (s >= ARC+21)
    masks = dict(inner=inner.any(axis=1),
                 perimeter=np.r_[boundary, boundary][mesh.faces].any(axis=1),
                 rib=np.r_[abs(rib) <= .7, np.zeros_like(rib, bool)][mesh.faces].any(axis=1),
                 mount=((original.triangles.max(axis=1) >= BOX[0]) &
                        (original.triangles.min(axis=1) <= BOX[1])).all(axis=1))
    protected = {k: dict(faces=int(m.sum()), changed=int((m & moved).sum())) for k, m in masks.items()}

    # Count each original exterior vertex once. Include unchanged points in
    # the mounting box and on both tangent lines, independent of the audit.
    _, index = np.unique(mesh.faces, return_index=True)
    raw, final = [t.reshape(-1, 3)[index[:x.size]]+center for t in (before, after)]
    flat = (abs(x) <= 26) & (abs(rib) >= 10) & (s >= -13.5) & (s <= ARC+13.5)
    regions = dict(roof=s < -2, first_tangent=abs(s) <= 2,
                   arc=(s > 2) & (s < ARC-2), second_tangent=abs(s-ARC) <= 2, front=s > ARC+2)
    scores = {}
    for name, region in regions.items():
        mask = region & flat
        a, b = [float(np.sqrt(np.mean(np.sum((v[mask]-truth[mask])**2, axis=1))))
                for v in (raw, final)]
        scores[name] = dict(samples=int(mask.sum()), before_rms_mm=a, after_rms_mm=b, rms_drop=1-b/a)
    move = float(np.linalg.norm(after-before, axis=2).max())
    other = trimesh.load_mesh(product)
    topology = bool(other.is_volume and other.body_count == 1 and other.euler_number == 2
                    and len(other.vertices) == len(mesh.vertices))
    passed = (topology and move <= .15001 and all(v["rms_drop"] >= .45 for v in scores.values())
              and all(v["faces"] and not v["changed"] for v in protected.values()))
    return dict(passed=passed, regions=scores, protected=protected, max_move_mm=move,
                single_closed_shell=topology)


def run(out):
    from tripo_prod.corner_tool import run as optimize

    source, plan = fixture(out)
    audit = optimize(source, plan, out/"result")
    report = (evaluate(source, out/"result"/"product.stl") if audit["passed"]
              else dict(passed=False, reason=audit["reason"]))
    (out/"report.json").write_text(json.dumps(report, indent=2, allow_nan=False), encoding="utf8")
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, help="New output directory")
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    root = parser.parse_args().out or Path("benchmark_out/corner/challenge")/stamp
    print(root)
    result = run(root)
    print(json.dumps(result, indent=2))
    raise SystemExit(0 if result["passed"] else 1)
