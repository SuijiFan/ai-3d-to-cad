"""Find one oblique bend from an unlabelled STL and score against its clean lattice."""
import argparse
import json
from pathlib import Path

import numpy as np
import trimesh
from scipy.spatial.transform import Rotation

from tripo_prod.patch_tool import digest, load_surface


RADIUS = 8.2
ANGLE = 76.
ARC = RADIUS*np.deg2rad(ANGLE)
ROTATION = Rotation.random(random_state=17).as_matrix()


def _shell():
    # Sweep a closed profile in Z. The outer and return paths share their end caps.
    path = np.r_[np.arange(-26., 0., .5), np.linspace(0., ARC, 25), ARC+np.arange(.5, 31.1, .5)]
    s, z = np.meshgrid(path, np.linspace(-41, 41, 165))
    theta = np.clip(s, 0., ARC)/RADIUS
    normal = np.stack([np.cos(theta), np.sin(theta), np.zeros_like(theta)], axis=-1)
    d = s-theta*RADIUS
    base = np.stack([-d*np.sin(theta), d*np.cos(theta), z], axis=-1)
    clean = base+RADIUS*normal
    wave = .025*np.sin(1.43*s-1.59*z+np.sin(.16*z))+.012*np.cos(1.27*s+1.72*z)
    outer = clean+wave[..., None]*normal
    inner = clean-2.6*normal
    points = np.concatenate([outer, inner[:, ::-1]], axis=1).reshape(-1, 3)
    ids = np.arange(len(points)).reshape(len(z), -1)
    nxt = np.roll(ids, -1, axis=1)
    walls = np.stack([ids[:-1], nxt[:-1], nxt[1:], ids[1:]], axis=-1)
    left, right = np.split(ids, 2, axis=1)
    caps = np.column_stack([left[0, :-1], left[0, 1:], right[0, -2::-1], right[0, :0:-1]])
    quads = np.vstack([walls.reshape(-1, 4), caps[:, ::-1], caps+ids[-1, 0]])
    faces = np.vstack([quads[:, [0, 1, 2]], quads[:, [0, 2, 3]]])
    mesh = trimesh.Trimesh(points @ ROTATION.T, faces, process=False)
    return mesh, clean @ ROTATION.T, left, s, z


def fixture(out):
    out.mkdir(parents=True, exist_ok=False)
    source = out/"source.stl"
    mesh = _shell()[0]
    mesh.export(source)
    return source, float(np.ptp(mesh.bounds.astype("f").astype(float), axis=0).max())


def evaluate(source, product):
    """Use fixed windows including the exact tangencies, independent of the scan."""
    mesh, truth, outer, s, z = _shell()
    raw = trimesh.load_mesh(source, process=False)
    if not np.array_equal(raw.triangles, mesh.triangles.astype("f")):
        raise ValueError("unexpected_fixture")
    center = raw.bounds.mean(axis=0)
    before = (raw.triangles-center).astype("f")
    after = trimesh.load_mesh(product, process=False).triangles
    if before.shape != after.shape:
        return dict(passed=False, reason="triangle_count_changed")

    # Lock all return vertices, both end caps and the distant ends of the flats.
    fixed = np.ones(len(mesh.vertices), bool)
    fixed[outer] = (abs(z) == 41) | (s <= -24) | (s >= ARC+29)
    protected = fixed[mesh.faces].any(axis=1)
    changed = np.any(before != after, axis=(1, 2))
    damage = int((changed & protected).sum())
    _, index = np.unique(mesh.faces, return_index=True)
    errors = [np.linalg.norm(t.reshape(-1, 3)[index[outer]]+center-truth, axis=-1)
              for t in (before, after)]
    core = (abs(z) <= 15) & (s >= -5) & (s <= ARC+5)
    regions = dict(first_wall=s < 0, first_tangent=s == 0, arc=(s > 0) & (s < ARC),
                   second_tangent=s == ARC, second_wall=s > ARC)
    scores = {}
    for key, mask in regions.items():
        mask = mask & core
        a, b = [float(np.sqrt(np.mean(e[mask]**2))) for e in errors]
        scores[key] = dict(samples=int(mask.sum()), before_rms_mm=a, after_rms_mm=b, rms_drop=1-b/a)
    move = float(np.linalg.norm(after-before, axis=2).max())
    final = trimesh.load_mesh(product)
    closed = bool(final.is_volume and final.body_count == 1 and final.euler_number == 2
                  and len(final.vertices) == len(mesh.vertices))
    passed = closed and not damage and move <= .15001 and all(v["rms_drop"] >= .35 for v in scores.values())
    return dict(passed=passed, regions=scores, single_closed_shell=closed, max_move_mm=move,
                protected_faces=int(protected.sum()), changed_protected_faces=damage)


def run(out):
    from tripo_prod.corner_scan import scan_corners
    from tripo_prod.corner_tool import run as optimize

    source, size = fixture(out)
    mesh, _ = load_surface(source, size)
    candidates = scan_corners(mesh)
    report = dict(passed=False, reason="no_candidate")
    if candidates:
        plan = dict(candidates[0], source_sha256=digest(source), size_mm=size,
                    max_move_mm=.15, min_wall_mm=2.5)
        path = out/"plan.json"
        path.write_text(json.dumps(plan, indent=2, allow_nan=False), encoding="utf8")
        audit = optimize(source, path, out/"result")
        report = (evaluate(source, out/"result"/"product.stl") if audit["passed"]
                  else dict(passed=False, reason=audit["reason"]))
    report.update(candidate_count=len(candidates), ready_for_production=False)
    (out/"report.json").write_text(json.dumps(report, indent=2, allow_nan=False), encoding="utf8")
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    result = run(parser.parse_args().out)
    print(json.dumps(result, indent=2))
    raise SystemExit(0 if result["passed"] else 1)
