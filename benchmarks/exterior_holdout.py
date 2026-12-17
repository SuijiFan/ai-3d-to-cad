"""Blind exterior checks on existing, closed Tripo manufacturing proxies.

Run from the repository root with python -m benchmarks.exterior_holdout.
Coordinates are used only for generating physical defects and scoring returned peaks.
"""

import hashlib
import json
from pathlib import Path

import manifold3d as md
import numpy as np
import trimesh as tm


ARCHIVE = Path("benchmark_out/auto_blind")
OUT = Path("benchmark_out/localfit/holdout")
SETTINGS = dict(pitch_mm=.25, tolerance_mm=1., min_area_mm2=2.)
# Ray origin, sphere radius, signed height along the outward triangle normal (mm).
TRIALS = {
    "01": [((300, 0, 175), 3., 2.30), ((-300, 10, 20), 2.30, -1.65)],
    "12": [((0, 300, 215), 2.50, 1.80), ((0, -300, 70), 2.75, -2.15)],
    "16": [((12, 0, -300), 2., 1.50), ((7, 300, 33), 2.10, -1.60)],
}


def mesh_of(solid):
    data = solid.to_mesh64()
    return tm.Trimesh(data.vert_properties[:, :3].copy(), data.tri_verts.copy(), process=False)


def first_hit(solid, ray):
    return solid.ray_cast(ray, [-x if abs(x) == 300 else x for x in ray])[0]


def implant(solid, ray, radius, height):
    hit = first_hit(solid, ray)
    surface, n = np.array(hit.position), np.array(hit.normal)
    center = surface + (height - np.sign(height)*radius)*n
    sphere = md.Manifold.sphere(radius, 48).translate(center)
    altered = solid + sphere if height > 0 else solid - sphere
    peak = altered.ray_cast(surface+4*n, surface-4*n)[0].position
    depth = float(np.dot(peak-surface, n))
    if abs(depth-height) > .05:
        raise ValueError("Interfering geometry at injected surface")
    return altered, dict(kind="protrusion" if height > 0 else "recess", ray_mm=ray,
                         surface_mm=surface.tolist(), center_mm=center.tolist(),
                         radius_mm=radius, target_height_mm=height, actual_height_mm=depth,
                         peak_mm=peak)


def trials(key, mesh):
    solid = md.Manifold(md.Mesh64(np.asarray(mesh.vertices), np.asarray(mesh.faces, dtype=np.uint64)))
    if not mesh.is_volume or solid.status() != md.Error.NoError:
        raise ValueError("Reference must be a closed oriented volume")
    yield "unchanged", mesh.copy(), None
    hit = first_hit(solid, TRIALS[key][0][0])
    center = np.array(hit.position)-6*np.array(hit.normal)
    cavity = md.Manifold.sphere(1.5, 32).translate(center)
    interior = solid - cavity
    if abs(solid.volume()-interior.volume()-cavity.volume()) > 1e-6:
        raise ValueError("Internal cavity must be completely enclosed")
    yield "enclosed_cavity", mesh_of(interior), None
    for spec in TRIALS[key]:
        altered, truth = implant(solid, *spec)
        yield truth["kind"], mesh_of(altered), truth


def score(result, truth):
    active = [r for r in result["regions"] if r["actionable"]]
    if truth is None:
        return dict(correct=result["passed"] and not active, false_alarm=bool(active),
                    offsite_regions=len(active))
    ray = truth["ray_mm"]
    axis = int(np.argmax(np.abs(ray)))
    view = ("+" if ray[axis] > 0 else "-") + "XYZ"[axis]
    # Require correct sign and physical localization in the camera facing this defect.
    matches = [r for r in active if r["kind"] == truth["kind"] and r["view"] == view]
    distances = [float(np.linalg.norm(np.subtract(r["candidate_mm"], truth["peak_mm"]))) for r in matches]
    error = min(distances, default=None)
    hit = error is not None and error <= 1.
    # Other cameras can also see the same injection, including its silhouette.
    offsite = sum(np.linalg.norm(np.subtract(r["point_mm"], truth["center_mm"])) >
                  truth["radius_mm"] + SETTINGS["pitch_mm"] for r in active)
    return dict(correct=bool(hit and not offsite and not result["passed"]), expected_view=view,
                hit=hit, peak_error_mm=error, offsite_regions=int(offsite))


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    from tripo_prod import exterior_audit

    OUT.mkdir(parents=True, exist_ok=True)
    sources = json.loads((ARCHIVE/"source_manifest.json").read_bytes())
    rows = []
    report = dict(settings=SETTINGS, max_peak_error_mm=1., detector_sha256=digest(Path(exterior_audit.__file__)),
                  script_sha256=digest(Path(__file__)), products={}, trials=rows)
    for key in TRIALS:
        path = ARCHIVE/"inputs"/(key+".npz")
        with np.load(path) as f:
            mesh = tm.Trimesh(**f, process=False)
        report["products"][key] = dict(
            name=sources[key]["name"], archived_mfg=Path(sources[key]["source"]).name,
            input=path.as_posix(), sha256=digest(path), faces=len(mesh.faces),
            bodies=int(mesh.body_count), volume_mm3=float(mesh.volume), closed=bool(mesh.is_volume))
        for label, candidate, truth in trials(key, mesh):
            if not candidate.is_volume:
                raise ValueError("Invalid candidate")
            # No coordinates, declarations, semantic labels or masks reach the detector.
            audit = exterior_audit.audit_exterior(mesh, candidate, **SETTINGS)
            measured = score(audit, truth)
            rows.append(dict(product=key, case=label, implanted=truth, score=measured, audit=audit,
                             bodies=int(candidate.body_count), closed=True,
                             volume_change_mm3=float(candidate.volume-mesh.volume)))
            print(key, label, measured, flush=True)
    positives = [r["score"] for r in rows if r["implanted"]]
    negatives = [r["score"] for r in rows if not r["implanted"]]
    report["summary"] = dict(injections=len(positives), hits=sum(r["hit"] for r in positives),
        misses=sum(not r["hit"] for r in positives), controls=len(negatives),
        false_alarms=sum(r["false_alarm"] for r in negatives),
        offsite_regions=sum(r["score"]["offsite_regions"] for r in rows),
        all_correct=all(r["score"]["correct"] for r in rows))
    (OUT/"report.json").write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False),
                                   encoding="utf-8")
    print(report["summary"])


if __name__ == "__main__":
    main()
