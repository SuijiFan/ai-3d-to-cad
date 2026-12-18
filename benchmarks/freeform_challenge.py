"""Score a tilted cubic saddle against a known surface and a sub-millimetre groove."""
import argparse
import json
from pathlib import Path

import numpy as np
import trimesh
from scipy.spatial.transform import Rotation

from tripo_prod.patch_tool import digest


ROTATION = Rotation.from_euler("xyz", [29., -21., 38.], degrees=True).as_matrix()
BOX = np.array([-13., 8., 0.]) @ ROTATION.T + np.array([[-2., -2., -1.5], [2., 2., 1.5]])
GROOVE = .067


def _shell():
    # Insert five rows across a 0.30 mm channel between the regular grid lines.
    x = np.linspace(-30, 30, 225)
    x = np.sort(np.r_[x[abs(x-GROOVE) > .15], GROOVE+np.linspace(-.15, .15, 5)])
    x, y = np.meshgrid(x, np.linspace(-22.5, 22.5, 169))
    u, v = x/30, y/22.5
    z = 2.8*u**2 - 2.6*v**2 + .85*u**3 + .7*v**3 + .7*u*v
    channel = .20*np.maximum(0., 1-abs(x-GROOVE)/.15)
    wave = .021*np.sin(2.2*x+1.4*y) + .012*np.sin(.93*x-2.91*y)
    wave -= wave.mean()
    clean = np.stack([x, y, z-channel], axis=-1)
    outer = clean.copy()
    outer[..., 2] += wave
    inner = np.stack([x, y, z-2.6], axis=-1)

    ids = np.arange(x.size).reshape(x.shape)
    border = np.r_[ids[:-1, 0], ids[-1, :-1], ids[:0:-1, -1], ids[0, :0:-1]]
    top = np.stack([ids[:-1, :-1], ids[:-1, 1:], ids[1:, 1:], ids[1:, :-1]], axis=-1).reshape(-1, 4)
    walls = np.column_stack([border, np.roll(border, -1), np.roll(border, -1)+x.size, border+x.size])
    quads = np.vstack([top, top[:, ::-1]+x.size, walls])
    faces = np.vstack([quads[:, [0, 1, 2]], quads[:, [0, 2, 3]]])
    points = np.vstack([outer, inner]).reshape(-1, 3) @ ROTATION.T
    mesh = trimesh.Trimesh(points, faces, process=False)
    return mesh, clean.reshape(-1, 3) @ ROTATION.T, x.ravel(), y.ravel()


def fixture(out):
    out.mkdir(parents=True, exist_ok=False)
    source, plan = out/"source.stl", out/"plan.json"
    mesh = _shell()[0]
    mesh.export(source)
    bounds = mesh.bounds.astype("f").astype(float)
    center = bounds.mean(axis=0)
    spec = dict(source_sha256=digest(source), size_mm=float(np.ptp(bounds, axis=0).max()),
                max_move_mm=.15, min_wall_mm=2.3, center_mm=(-center).tolist(),
                normal=ROTATION[:, 2].tolist(), u_axis=ROTATION[:, 0].tolist(),
                width_mm=54., height_mm=39., protected_boxes_mm=[(BOX-center).tolist()])
    plan.write_text(json.dumps(spec, indent=2), encoding="utf8")
    return source, plan


def evaluate(source, product):
    """Score the ordered STL without reading the repair plan, masks or fitted fields."""
    mesh, truth, x, y = _shell()
    raw = trimesh.load_mesh(source, process=False)
    if not np.array_equal(raw.triangles, mesh.triangles.astype("f")):
        raise ValueError("unexpected_fixture")
    center = raw.bounds.mean(axis=0)
    before = (raw.triangles-center).astype("f")
    after = trimesh.load_mesh(product, process=False).triangles
    if before.shape != after.shape:
        return dict(passed=False, reason="triangle_count_changed")

    moved = np.any(before != after, axis=(1, 2))
    edge = (abs(x) >= 27.) | (abs(y) >= 19.5)
    channel = abs(x-GROOVE) <= .150001
    masks = dict(inner=(mesh.faces >= x.size).any(axis=1),
                 boundary=np.tile(edge, 2)[mesh.faces].any(axis=1),
                 groove=np.r_[channel, np.zeros(x.size, bool)][mesh.faces].any(axis=1),
                 mount=((raw.triangles.max(axis=1) >= BOX[0]) &
                        (raw.triangles.min(axis=1) <= BOX[1])).all(axis=1))
    protected = {k: dict(faces=int(m.sum()), changed=int((m & moved).sum())) for k, m in masks.items()}

    # Count every outer vertex in the central rectangle once, including fixed ones.
    _, index = np.unique(mesh.faces, return_index=True)
    errors = [np.linalg.norm(t.reshape(-1, 3)[index[:x.size]]+center-truth, axis=1)
              for t in (before, after)]
    core = (abs(x) <= 21) & (abs(y) <= 14.5)
    regions = {}
    for key, sign_x, sign_y in (("sw", -1, -1), ("se", 1, -1), ("nw", -1, 1), ("ne", 1, 1)):
        mask = core & ((x >= 0) == (sign_x > 0)) & ((y >= 0) == (sign_y > 0))
        a, b = [float(np.sqrt(np.mean(e[mask]**2))) for e in errors]
        regions[key] = dict(samples=int(mask.sum()), before_rms_mm=a, after_rms_mm=b, rms_drop=1-b/a)
    move = float(np.linalg.norm(after-before, axis=2).max())
    final = trimesh.load_mesh(product)
    closed = bool(final.is_volume and final.body_count == 1 and final.euler_number == 2
                  and len(final.vertices) == len(mesh.vertices))
    passed = (closed and move <= .15001 and all(v["rms_drop"] >= .30 for v in regions.values())
              and all(v["faces"] and not v["changed"] for v in protected.values()))
    return dict(passed=passed, regions=regions, protected=protected, max_move_mm=move,
                single_closed_shell=closed)


def run(out):
    from tripo_prod.freeform_tool import run as optimize

    source, plan = fixture(out)
    audit = optimize(source, plan, out/"result")
    report = (evaluate(source, out/"result"/"product.stl") if audit["passed"]
              else dict(passed=False, reason=audit["reason"]))
    report["ready_for_production"] = False
    (out/"report.json").write_text(json.dumps(report, indent=2, allow_nan=False), encoding="utf8")
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    result = run(parser.parse_args().out)
    print(json.dumps(result, indent=2))
    raise SystemExit(0 if result["passed"] else 1)
