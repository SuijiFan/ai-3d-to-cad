"""Blind geometric benchmark, with reference parts constructed before the split.

Run directly for the per-case results. No category, path, reference part or name
is provided to the splitter. The fixtures use millimeters. Expected counts are
exact. A centered cut with the right part count must still match the interfaces.
"""

from __future__ import annotations

import manifold3d as m3d
import numpy as np
import trimesh

from tripo_prod.product_split import segment_production_parts


M = m3d.Manifold


def _round(z0, z1, radius):
    return M.cylinder(z1 - z0, radius, radius, 48).translate((0, 0, z0))


def _fixtures():
    # An annular closure seam at z=56, away from the product midpoint.
    jar = _round(0, 55, 28) + _round(55, 56, 24)
    lid = _round(56, 57, 24) + _round(57, 77, 28)
    yield "jar", [jar, lid], (0, 0, 0)
    yield "jar_small", [p.scale((0.35,) * 3) for p in (jar, lid)], (0, 0, 0)

    # A rounded rectangular enclosure with a recessed, off-center perimeter join.
    def tray(z0, z1, r):
        return M.batch_hull([_round(z0, z1, r).translate((x, y, 0))
                             for x in (-43, 43) for y in (-24, 24)])

    base = tray(0, 23, 9) + tray(23, 24, 5)
    cover = tray(24, 25, 5) + tray(25, 37, 9)
    yield "tilted_box", [base, cover], (21, -34, 13)

    # Hard case: two narrow seams at z=22 and 57, with an uninterrupted bore.
    bore = _round(-1, 73, 14)
    barrel = [
        (_round(0, 21, 27) + _round(21, 22, 23)) - bore,
        (_round(22, 23, 23) + _round(23, 56, 30) + _round(56, 57, 23)) - bore,
        (_round(57, 58, 23) + _round(58, 72, 28)) - bore,
    ]
    yield "optical_barrel", barrel, (63, 17, -25)

    # Two small captive pins, each below 1% of the assembly volume.
    plate = M.cube((92, 48, 10), center=True)
    pin = _round(-7, 6, 1.9) + _round(6, 8, 3.5)
    offsets = [(-31, 4, 0), (17, -6, 0)]
    for offset in offsets:
        plate -= _round(-8, 8, 2.2).translate(offset)
    yield "pinned_plate", [plate] + [pin.translate(v) for v in offsets], (0, 17, 26)

    # Distinct linked solids, no linear disassembly claim.
    ring = M.revolve(m3d.CrossSection.circle(3.6, 20).translate((17, 0)), 48)
    yield "linked_rings", [ring, ring.rotate((90, 0, 0)).translate((17, 0, 0))], (11, 24, 38)

    # Negative controls: neither a smooth body nor repeated flexible folds are seams.
    yield "smooth_body", [M.sphere(1, 48).scale((23, 15, 42))], (26, -13, 7)
    z = np.linspace(0, 63, 57)
    radius = 21 + 2.4 * np.cos(2 * np.pi * z / 9)
    outer = np.column_stack((radius, z))
    wall = np.vstack((outer, outer[::-1] - [2.2, 0]))
    yield "bellows", [M.revolve(m3d.CrossSection([wall]), 40)], (0, 0, 0)

    # Hard case: both ends are capped while the perpendicular branch is integral.
    body = _round(-36, 36, 13) + _round(36, 38, 10) + _round(-38, -36, 10)
    body = body.rotate((0, 90, 0)) + _round(0, 42, 11)
    cap = _round(38, 39, 10) + _round(39, 54, 16)
    yield "tee_caps", [body, cap.rotate((0, 90, 0)), cap.rotate((0, -90, 0))], (0, 0, 0)


def _inputs():
    for name, parts, angles in _fixtures():
        # Fuse mating faces before rotation to avoid numerical cracks or duplicate triangles.
        solid = M.batch_boolean(parts, m3d.OpType.Add).rotate(angles)
        raw = solid.to_mesh()
        mesh = trimesh.Trimesh(raw.vert_properties[:, :3], raw.tri_verts, process=False)
        assert mesh.is_volume and np.isclose(mesh.volume, sum(p.volume() for p in parts)), name
        yield name, mesh, solid, [p.rotate(angles) for p in parts]


def cases():
    """Yield (name, unlabeled input, minimum parts, maximum parts)."""
    for name, mesh, _, truth in _inputs():
        yield name, mesh, len(truth), len(truth)


def _measure(mesh, original, truth):
    result = segment_production_parts(mesh, "auto")
    predicted = []
    for part in result.parts:
        p = part.mesh
        assert p.is_volume and p.is_watertight, "invalid output mesh"
        solid = M(m3d.Mesh(np.asarray(p.vertices, dtype=np.float32), np.asarray(p.faces, dtype=np.uint32)))
        assert solid.status() == m3d.Error.NoError
        assert sum(c.volume() > 0 for c in solid.decompose()) == 1, "disconnected part"
        predicted.append(solid)
    if not predicted:
        return 0, 1.0, 0.0, result.fallback
    union = M.batch_boolean(predicted, m3d.OpType.Add)
    missing = (original - union).volume()
    added = (union - original).volume()
    overlap = max(0, sum(p.volume() for p in predicted) - union.volume())
    error = (missing + added + overlap) / original.volume()

    def iou(a, b):
        common = (a ^ b).volume()
        return common / (a.volume() + b.volume() - common)

    worst_iou = min(max(iou(p, q) for p in predicted) for q in truth)
    return len(predicted), error, worst_iou, result.fallback


def run_holdout() -> bool:
    passed = total = 0
    for name, mesh, original, truth in _inputs():
        total += 1
        try:
            count, error, iou, fallback = _measure(mesh, original, truth)
            ok = not fallback and count == len(truth) and error <= 1e-4 and iou >= 0.80
            passed += int(ok)
            print(f"{'PASS' if ok else 'MISS'} {name}: {count}/{len(truth)} parts, "
                  f"error={error:.6%}, min IoU={iou:.3f}, fallback={fallback}", flush=True)
        except Exception as exc:
            print(f"FAIL {name}: {type(exc).__name__} {exc}", flush=True)
    print(f"Blind split benchmark: {passed}/{total}")
    return passed == total


if __name__ == "__main__":
    raise SystemExit(0 if run_holdout() else 1)
