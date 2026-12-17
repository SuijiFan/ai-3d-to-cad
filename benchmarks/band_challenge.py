"""Fixed analytic recovery test for a four-patch closed band, independent of CAD."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.interpolate import BSpline


OUT = Path("benchmark_out/band/challenge")
HEIGHT = 28.
LIMITS = dict(max_move_mm=.35, min_drop=.60, clean_peak_mm=.05, noisy_peak_mm=.16,
              c2_tol_mm=1e-6)


def radius(theta, v, groove=False):
    # A varying, asymmetric cross-section. Its slope at the closing seam is nonzero.
    r = (36 + 2.1*v - 3.2*v*v + (1.8+.9*v)*np.cos(2*theta-.42)
         + .95*np.sin(3*theta+.4*v) + .34*np.cos(5*theta-.8*v))
    if groove:
        r -= 1.6*np.exp(-.5*((72*np.sin((theta-.06*(v-.5))/2))/.45)**2)
    return r


def fixtures():
    theta = np.arange(640)[:, None]*(2*np.pi/640)
    v = np.linspace(0, 1, 81)[None, :]
    r = radius(theta, v)
    noise = (.092*np.cos(43*theta+13*v) + .054*np.sin(13*theta-39*v)
             + np.random.default_rng(81403).normal(0, .017, r.shape))
    return {"clean": r, "noisy": r+noise, "groove": radius(theta, v, True)}


def xyz(theta, v, r):
    return np.stack(np.broadcast_arrays(r*np.cos(theta), r*np.sin(theta), HEIGHT*v), axis=-1)


def sample(panel, ku, kv, u, v, order=0):
    rows = BSpline(ku, panel, 3)(u, nu=order)
    return BSpline(kv, rows, 3, axis=1)(v)


def seam_errors(panels, ku, kv):
    v = np.linspace(0., 1., 101)
    # Equal quarter turns share the same U scale. Include the last-to-first join.
    return [max(float(np.linalg.norm(sample(p, ku, kv, [1.], v, d)
                                     - sample(panels[(i+1)%4], ku, kv, [0.], v, d),
                                     axis=-1).max()) for i, p in enumerate(panels))
            for d in range(3)]


def errors(d):
    squared = np.sum(d*d, axis=-1)
    # 10 angular cells on each side of each joint, about 3.5 mm per side.
    zones = np.roll(squared, 10, axis=0).reshape(4, len(d)//4, -1)[:, :20]
    return dict(rms_mm=float(np.sqrt(squared.mean())), peak_mm=float(np.sqrt(squared.max())),
                seam_rms_mm=np.sqrt(zones.mean(axis=(1, 2))).tolist())


def evaluate(case, r, fit):
    n, m = r.shape
    theta = np.arange(n)[:, None]*(2*np.pi/n)
    v = np.linspace(0, 1, m)
    # Compare cell centres to exact coordinates, not just radii at the training nodes.
    a, b = theta+np.pi/n, (v[:-1]+v[1:])/2
    target = xyz(a, b, radius(a, b, case == "groove"))
    avg = (r+np.roll(r, -1, axis=0))/2
    before = errors(xyz(a, b, (avg[:, 1:]+avg[:, :-1])/2)-target)
    row = dict(case=case, before=before)
    try:
        panels, ku, kv, _ = fit(r.copy(), HEIGHT, LIMITS["max_move_mm"])
    except ValueError as exc:
        return dict(row, rejected=True, reason=str(exc), passed=case == "groove")
    if (len(panels) != 4 or np.shape(panels) != (4, len(ku)-4, len(kv)-4, 3)
            or not np.isfinite(panels).all()):
        raise AssertionError("Expected four finite cubic quarter patches")
    seams = seam_errors(panels, ku, kv)

    def full(u, z):
        return np.concatenate([sample(p, ku, kv, u, z) for p in panels])

    u = np.arange(n//4)*4/n
    move = float(np.linalg.norm(full(u, v)-xyz(theta, v, r), axis=-1).max())
    after = errors(full(u+2/n, b)-target)
    ok = max(seams) <= LIMITS["c2_tol_mm"] and move <= LIMITS["max_move_mm"]+1e-8
    if case == "noisy":
        row["drop"] = 1-after["rms_mm"]/before["rms_mm"]
        row["seam_drop"] = [1-y/x for x, y in zip(before["seam_rms_mm"], after["seam_rms_mm"])]
        ok &= min(row["drop"], *row["seam_drop"]) >= LIMITS["min_drop"]
        ok &= after["peak_mm"] <= LIMITS["noisy_peak_mm"]
    else:
        ok &= after["peak_mm"] <= LIMITS["clean_peak_mm"]
    return dict(row, rejected=False, after=after, max_move_mm=move,
                max_join_errors_d0_d1_d2_mm=seams, passed=ok)


def run(freeze=False):
    inputs = fixtures()
    spec = dict(limits=LIMITS, script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                input_sha256_nm={k: hashlib.sha256(np.rint(r*1e6).astype("<i8").tobytes()).hexdigest()
                                 for k, r in inputs.items()})
    OUT.mkdir(parents=True, exist_ok=True)
    manifest = OUT/"fixtures.json"
    if freeze:
        with manifest.open("x", encoding="utf8") as f:
            json.dump(spec, f, indent=2)
        return True
    if spec != json.loads(manifest.read_bytes()):
        raise ValueError("Challenge script, limits or inputs changed")
    from tripo_prod import band_fit
    rows = [evaluate(k, r, band_fit.fit_band) for k, r in inputs.items()]
    report = dict(**spec, fit_sha256=hashlib.sha256(Path(band_fit.__file__).read_bytes()).hexdigest(),
                  trials=rows, passed=all(r["passed"] for r in rows))
    (OUT/"report.json").write_text(json.dumps(report, indent=2, allow_nan=False), encoding="utf8")
    print(sum(r["passed"] for r in rows), "/", len(rows))
    return report["passed"]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--freeze", action="store_true", help="Freeze limits and inputs once")
    raise SystemExit(0 if run(parser.parse_args().freeze) else 1)
