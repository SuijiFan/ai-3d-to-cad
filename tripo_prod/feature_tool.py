"""Fair the clear regions of a radial band while retaining original relief triangles."""
import argparse
import json
from pathlib import Path

import numpy as np
import trimesh
from scipy.ndimage import map_coordinates

from .band_tool import _apply, _radii, _sampling, _setup
from .exterior_audit import _locator
from .feature_fit import _distance, fit_features, residual
from .skin_tool import _export_product, _run


def _protect(local, faces, z, mask, cells):
    # Freeze both points under the mask and faces reached by protected rays.
    # The latter can span a thin feature without a single vertex in its core.
    x, y, h = local.T
    n, m = mask.shape
    ids = np.flatnonzero((h >= z[0]) & (h <= z[-1]))
    u = np.arctan2(y[ids], x[ids])*(n/(2*np.pi))
    v = np.clip((h[ids]-z[0])*(m-1)/(z[-1]-z[0]), 0, m-1)
    fixed = np.zeros(len(local), bool)
    fixed[ids] = map_coordinates(mask.astype(float), [u, v], order=1, mode="grid-wrap") > 0
    fixed[faces[cells[mask]]] = True
    return fixed


def _review(before, after, mask, height, budget):
    n, m = before.shape
    pitch = np.array([2*np.pi*np.median(before)/n, height/m])
    # The audit grid is shifted half a cell on both axes. Use the original
    # four corners to define one identical test area for both measurements.
    edges = mask[:,:-1] | mask[:,1:]
    fixed = edges | np.roll(edges,-1,axis=0)
    z = (np.arange(m)+.5)*pitch[1]
    core = (_distance(fixed,pitch) >= 4.5) & (np.minimum(z, height-z) >= 6.)
    if core.mean() < .1:
        raise ValueError("insufficient_review_area")
    changed = abs(before-after)
    if not np.isfinite(changed).all() or changed.max() > budget:
        raise ValueError("exported_feature_displacement")
    d0, d1 = (residual(x, pitch, 1.5) for x in (before,after))
    def rms(d):
        return float(np.sqrt(np.mean(d**2)))
    a, b = rms(d0[core]), rms(d1[core])
    if b >= a or rms(d1) > rms(d0)+1e-6:
        raise ValueError("no_ripple_improvement")
    return dict(pitch_mm=pitch.tolist(), scale_mm=1.5, measured_fraction=float(core.mean()),
                ripple_before_mm=a, ripple_after_mm=b, whole_before_mm=rms(d0),
                whole_after_mm=rms(d1), max_change_mm=float(changed.max())), core


def _build(source, mesh, spec, work):
    center, frame, budget, spans, topology = _setup(mesh, spec)
    local = (mesh.vertices-center) @ frame
    tree, reach, theta = _sampling(local, mesh.faces)
    delta = np.zeros_like(local)
    editable = np.zeros(len(local), bool)
    fits = []
    for lo, hi in spans:
        height = float(hi-lo)
        z = np.linspace(lo, hi, int(np.clip(np.ceil(height/.35),64,480))+1)
        cells = np.empty((len(theta),len(z)), dtype=np.int64)
        raw = _radii(tree, theta, z, reach, cells=cells)
        target, mask = fit_features(raw, height, budget)
        fixed = _protect(local, mesh.faces, z, mask, cells)
        shift, active, motion = _apply(local-[0,0,lo], mesh.faces, height, raw, budget,
                                       protected=fixed, field=target)
        protected_faces = fixed[mesh.faces].any(axis=1)
        if active[mesh.faces[protected_faces]].any():
            raise ValueError("unlocked_feature_face")
        delta += shift
        editable |= active
        fits.append((z, mask, motion, int(protected_faces.sum())))

    other, rotation = _export_product(source, mesh, frame, delta, editable, work, topology,
                                      radial_center=center)
    new_tree = _locator(trimesh.Trimesh((other.vertices @ rotation-center) @ frame,
                                        other.faces, process=False))
    rows = []
    for i, (z, mask, motion, count) in enumerate(fits, 1):
        grid = (theta+np.pi/len(theta), (z[1:]+z[:-1])/2, reach)
        before, after = [_radii(t, *grid) for t in (tree, new_tree)]
        review, core = _review(before, after, mask, z[-1]-z[0], budget)
        name = f"field_{i:02d}.npz"
        np.savez_compressed(work/name, before=before, after=after, core=core,
                            theta=theta, z=z, locked=mask)
        rows.append(dict(field=name, protected_fraction=float(mask.mean()),
                         feature_faces=count, motion=motion, review=review))
    return dict(topology=topology, bands=rows, protected_vertices_checked=int((~editable).sum()),
                rotation_to_output=rotation.tolist())


def run(source, plan, out):
    return _run(source, plan, out, _build)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("plan", type=Path)
    parser.add_argument("out", type=Path)
    result = run(**vars(parser.parse_args()))
    print(json.dumps(result, indent=2))
    raise SystemExit(0 if result["passed"] else 1)
