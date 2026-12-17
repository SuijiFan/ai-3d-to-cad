"""Freeze source-only probe faces, then compare them against the binary STL."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
import trimesh
from scipy.signal import find_peaks
from scipy.spatial import cKDTree

from tripo_prod.patch_tool import digest, load_surface


ROOT = Path("benchmark_out/feature")
INPUTS = Path("benchmark_out/real_stress_v09/tripo_inputs")


def _crest_probes(mesh):
    # Independent horizontal cuts through both walls of the original mesh.
    tree = cKDTree(mesh.vertices)
    y = mesh.vertices[mesh.faces, 1]
    lo, hi = y.min(1), y.max(1)
    mask = np.zeros(len(mesh.vertices), bool)
    probes = []
    n = 1440
    theta = np.arange(n)*2*np.pi/n
    for h in range(-66, 39, 4):
        faces = np.flatnonzero((lo <= h) & (hi >= h))
        edges = trimesh.intersections.mesh_plane(mesh, [0,1,0], [0,h,0], local_faces=faces)
        x, z = edges[:, 0, 0], edges[:, 0, 2]
        r = np.hypot(x, z)
        rs = np.sort(r)
        outside = r > rs[np.argmax(np.diff(rs))]
        profile = np.interp(theta, np.arctan2(-z, x)[outside], r[outside], period=2*np.pi)
        # Peaks at least 0.4 mm above the mean of two shoulders 3 mm away.
        k = round(n*3/(2*np.pi*np.median(profile)))
        rise = profile - (np.roll(profile,k)+np.roll(profile,-k))/2
        peaks = find_peaks(np.tile(rise,3), distance=2*k, height=.4)[0]
        for i in peaks[(peaks >= n) & (peaks < 2*n)]-n:
            xyz = [profile[i]*np.cos(theta[i]), h, -profile[i]*np.sin(theta[i])]
            ids = tree.query_ball_point(xyz, 1.)
            if not ids:
                raise ValueError("empty_crest_probe")
            mask[ids] = True
            probes.append([h, float(i*360/n)])
    return {"crest_1mm": mask}, probes


def _faint_branch(xyz):
    # Post-inspection regression. This is not part of the source-only freeze.
    x, y, z = xyz.transpose(2,0,1)
    a = np.interp(z, [3,8,14,20,26,32,38], [150,142,136,131,125,119,114])
    radius = np.hypot(x,y)
    near = (z>=3) & (z<=38) & (abs(np.arctan2(y,x)-np.deg2rad(a))*radius<=1.2)
    r = np.sort(radius[near])
    outer = near & (radius > r[np.argmax(np.diff(r))])
    return np.flatnonzero(outer.any(axis=1))


def regions(name):
    diffuser = name == "diffuser"
    plan = "diffuser" if diffuser else "channel"
    spec = json.loads(Path("benchmarks/band_plans", plan+".json").read_bytes())
    source = next(INPUTS.glob("03*.glb" if diffuser else "08*.glb"))
    if digest(source) != spec["source_sha256"]:
        raise ValueError("source_changed")
    mesh, _ = load_surface(source, spec["size_mm"])
    x, y, z = mesh.vertices.T
    info = dict(source_sha256=spec["source_sha256"], size_mm=spec["size_mm"])
    if diffuser:
        masks, probes = _crest_probes(mesh)
        info["probes_y_mm_angle_deg"] = probes
    else:
        front = (z > 0) & (abs(x) <= 25)
        masks = dict(groove=front & (np.hypot(x, y+8.7) <= 5),
                     upper_lip=front & (abs(y-1.9) <= .45),
                     lower_lip=front & (abs(y+2.5) <= .4))
    selected = {k: np.flatnonzero(mask[mesh.faces].any(1)) for k,mask in masks.items()}
    if any(not len(ids) for ids in selected.values()):
        raise ValueError("empty_selection")
    info["faces"] = {k: dict(count=len(ids), sha256=hashlib.sha256(ids.astype("<i8")).hexdigest())
                     for k, ids in selected.items()}
    xyz = np.stack([x,-z,y], axis=1).astype("<f4")
    return info, selected, xyz[mesh.faces]


def compare(original, actual, selected):
    if original.shape != actual.shape:
        raise ValueError("unexpected_triangle_count")
    changed = np.any(original != actual, axis=(1,2))
    counts = {k: dict(faces_checked=len(ids), changed_faces=int(changed[ids].sum()))
              for k, ids in selected.items()}
    ok = changed.any() and not any(v["changed_faces"] for v in counts.values())
    return dict(regions=counts, total_changed_faces=int(changed.sum()), passed=bool(ok))


def run(freeze=False):
    ROOT.mkdir(parents=True, exist_ok=True)
    path = ROOT/"regions.json"
    frozen = {} if freeze else json.loads(path.read_bytes())
    report = {}
    for name in ("diffuser","cat"):
        info, selected, original = regions(name)
        if freeze:
            frozen[name] = info
            print(name, {k: len(v) for k,v in selected.items()}, len(info.get("probes_y_mm_angle_deg",[])))
            continue
        if frozen[name] != info:
            raise ValueError("probe_set_changed")
        product = ROOT/name/"product.stl"
        audit = json.loads((product.parent/"audit.json").read_bytes())
        if not audit["passed"] or digest(product) != audit["sha256"][product.name]:
            raise ValueError("unverified_product")
        data = np.memmap(product, dtype=[("normal","<3f4"),("v","<9f4"),("attr","<u2")],
                         mode="r", offset=84)["v"].reshape(-1,3,3)
        report[name] = dict(product_sha256=digest(product), **compare(original, data, selected))
        if name == "diffuser":
            extra = _faint_branch(original)
            changed = int(np.any(original[extra] != data[extra], axis=(1,2)).sum())
            report[name]["post_inspection"] = dict(faces_checked=len(extra), changed_faces=changed)
            report[name]["passed"] &= len(extra) == 605 and changed == 0
    if freeze:
        with path.open("x",encoding="utf8") as f:
            json.dump(frozen, f, indent=2)
        return True
    report["passed"] = all(v["passed"] for v in report.values())
    report["regions_sha256"] = digest(path)
    (ROOT/"protection.json").write_text(json.dumps(report, indent=2), encoding="utf8")
    print(json.dumps(report, indent=2))
    return report["passed"]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--freeze", action="store_true")
    raise SystemExit(0 if run(parser.parse_args().freeze) else 1)
