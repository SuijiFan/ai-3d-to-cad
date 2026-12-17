"""Read back the actual STL and compare registered surface sections in two GLB trials."""
import json
from pathlib import Path

import numpy as np

from tripo_prod.patch_tool import digest, load_surface


def height(triangles, grid):
    """First intersection from +Z on each parallel ray in a square crop."""
    image = np.full((len(grid), len(grid)), -np.inf)
    for p, q, r in triangles:
        a, b, h = q-p
        c, d, k = r-p
        det = a*d-b*c
        if det <= 1e-12:
            continue
        i, j = np.searchsorted(grid, np.minimum(np.minimum(p, q), r)[:2]-1e-8)
        m, n = np.searchsorted(grid, np.maximum(np.maximum(p, q), r)[:2]+1e-8)
        if i >= m or j >= n:
            continue
        x, y = grid[None, i:m]-p[0], grid[j:n, None]-p[1]
        u, v = (x*d-y*c)/det, (y*a-x*b)/det
        ok = (u >= -1e-8) & (v >= -1e-8) & (u+v <= 1+1e-8)
        block = image[j:n, i:m]
        np.maximum(block, p[2]+h*u+k*v, out=block, where=ok)
    if not np.isfinite(image).all():
        raise ValueError("Missing reference surface in crop")
    return image


def audit(folder, source):
    product = folder/"repair"
    report = json.loads((product/"audit.json").read_bytes())
    plan = json.loads((product/"plan.json").read_bytes())
    stl = product/"parts/repaired.stl"
    assert report["passed"] and digest(source) == plan["source_sha256"] == report["source_sha256"]
    assert digest(stl) == report["sha256"]["parts/repaired.stl"]
    mesh, _ = load_surface(source, plan["size_mm"])
    p, = plan["patches"]
    c, n, radius = np.array(p["center_mm"]), np.array(p["normal"]), p["radius_mm"]
    n /= np.linalg.norm(n)
    a = np.cross(n, np.eye(3)[np.argmin(abs(n))])
    a /= np.linalg.norm(a)
    frame = np.stack([a, np.cross(n, a), n]).T
    # The exporter retains face order. Quantize the reference once to check exact
    # equality outside the disk without mistaking STL rounding for a design change.
    records = np.memmap(stl, offset=84, mode="r", dtype=[("n","<3f4"),("v","<9f4"),("attr","<u2")])
    assert len(records) == len(mesh.faces)
    v = np.asarray(mesh.vertices)
    updated = v.astype(np.float32).astype(float)
    changes = np.zeros(len(v), bool)
    flipped = outside = 0
    for i in range(0, len(records), 65536):
        faces = mesh.faces[i:i+65536]
        tri = records["v"][i:i+65536].reshape(-1, 3, 3)[:, :, [0,2,1]].astype(float)
        tri[:, :, 2] *= -1
        change = np.any(v[faces].astype(np.float32) != tri, axis=2)
        changes[faces[change]] = True
        updated[faces] = tri
        src = v[faces]
        before = np.cross(src[:,1]-src[:,0], src[:,2]-src[:,0])
        after = np.cross(tri[:,1]-tri[:,0], tri[:,2]-tri[:,0])
        flipped += int((np.sum(before*after, axis=1) <= 0).sum())
    shifts = (v[changes]-c) @ frame
    outside = int(((np.linalg.norm(shifts[:, :2], axis=1) > radius) | (abs(shifts[:, 2]) > 1.5*radius)).sum())
    peak = float(np.linalg.norm(updated[changes]-v[changes], axis=1).max())
    assert outside == flipped == 0 and peak <= p["max_move_mm"]
    grid = np.linspace(-1.25*radius, 1.25*radius, 201)
    x, y = np.meshgrid(grid, grid)
    rho = np.hypot(x, y)/radius

    def crop(points, center, basis):
        near = (np.abs(points-center)<2.4*radius).all(axis=1)
        f = mesh.faces[near[mesh.faces].any(axis=1)]
        return height((points[f]-center) @ basis, grid)

    old, new = [crop(w, c, frame) for w in (v, updated)]
    basis = np.stack((np.ones_like(x), x, y, x*x, x*y, y*y), axis=-1)
    band = (rho >= 1.05) & (rho <= 1.24)
    reference = basis @ np.linalg.lstsq(basis[band], old[band], rcond=None)[0]
    disk = rho < .8

    def values(surface, datum, mask):
        err = np.abs((surface-datum)[mask])
        return dict(peak_mm=float(err.max()), p95_mm=float(np.percentile(err,95)),
                    rms_mm=float(np.mean(err**2)**.5))

    stats = dict(changed_vertices=int(changes.sum()), outside_vertices=outside,
                 max_vertex_mm=peak, flipped_faces=flipped, source_sha256=digest(source),
                 stl_sha256=digest(stl), grid_step_mm=grid[1]-grid[0], radius_mm=radius,
                 region="rho < 0.8 R, reference quadratic from 1.05 to 1.24 R on raw GLB",
                 before=values(old, reference, disk), after=values(new, reference, disk))
    if folder.name == "dryer":
        # Independent opposite shell. Mirror in the physical YZ plane, no ICP.
        reflection = np.array([-1,1,1])
        opposite = crop(v, c*reflection, frame*reflection[:,None]*[-1,1,1])[:,::-1]
        stats["mirror"] = dict(region="rho < 0.4 R, raw opposite side",
                               before=values(old, opposite, rho<.4), after=values(new, opposite, rho<.4))
    np.savez_compressed(folder/"sections.npz", grid=grid, before=old, after=new, datum=reference)
    (folder/"inspection.json").write_text(json.dumps(stats, indent=2), encoding="utf8")
    return stats


if __name__ == "__main__":
    base = Path("benchmark_out")
    for key, name in [("04","helmet"),("12","dryer")]:
        glb = next(base.glob("real_stress_v*/tripo_inputs/"+key+"_*.glb"))
        print(name, audit(base/"fair"/name, glb), flush=True)
