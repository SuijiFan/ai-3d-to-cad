"""Frozen analytic feature protection tests, independent of the fitter and CAD."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np


OUT = Path("benchmark_out/feature/challenge")
HEIGHT = 56.
LIMITS = dict(max_move_mm=.35, min_core_recall=1., min_available=.80,
              min_blank_available=.95, min_rms_drop=.50)


def fixtures():
    t = (np.arange(720)*2*np.pi/720)[:, None]
    z = np.linspace(0, HEIGHT, 161)
    v = z/HEIGHT
    base = (40+1.4*np.sin(2*t-.7*v)+.65*np.cos(3*t+.3)+2.1*v-3.4*v**2)
    noise = (.037*np.sin(68*t+29*v) + .022*np.cos(25*t-101*v)
             + np.random.default_rng(53279).normal(0, .007, base.shape))

    def distance(x):
        # Chord distance wraps across the final-to-first angular sample.
        return abs(80*np.sin((t-x/40)/2))

    ridge = distance(9*np.sin(2*np.pi*(v-.22)))
    axis = 6*np.sin(2*np.pi*(v-.29))
    branch = .54*np.maximum(z-24, 0.)
    groove = np.minimum(distance(axis-branch), distance(axis+branch))
    hole = np.hypot(distance(-.45), z-26)
    # All masks derive from known geometry, before observing a prediction.
    surfaces = {
        "blank": (base, np.full_like(base, np.inf), 0.),
        "ridge": (base+1.25*np.exp(-.5*(ridge/1.25)**2), ridge, 1.),
        "fork": (base-1.65*np.exp(-.5*(groove/.98)**2), groove, .8),
        "hole": (base-3*(1-np.tanh((hole-4.25)/.27)), hole, 4.25),
    }
    return {name: (clean+noise, clean, d <= core, (d >= core+8) & (z >= 8) & (z <= HEIGHT-8))
            for name, (clean, d, core) in surfaces.items()}


def evaluate(name, case, fit):
    raw, truth, core, far = case
    try:
        target, locked = fit(raw.copy(), HEIGHT, LIMITS["max_move_mm"])
    except ValueError as exc:
        return dict(case=name, passed=False, reason=str(exc))
    if (target.shape != raw.shape or locked.shape != raw.shape or locked.dtype != bool
            or not np.isfinite(target).all()):
        raise AssertionError("Expected finite radii and a Boolean lock mask on the input grid")
    move = abs(target-raw)
    recall = float(locked[core].mean()) if core.any() else None
    available = float((~locked[far]).mean())
    # Retain false positives and unmodified samples in the RMS denominator.
    before, after = [float(np.sqrt(np.mean((r[far]-truth[far])**2))) for r in (raw, target)]
    drop = 1-after/before
    fixed = bool(np.all(move[locked | core] == 0.))
    ok = (fixed and (recall is None or recall >= LIMITS["min_core_recall"])
          and available >= LIMITS["min_blank_available" if name == "blank" else "min_available"]
          and drop >= LIMITS["min_rms_drop"] and move.max() <= LIMITS["max_move_mm"]+1e-10)
    return dict(case=name, passed=bool(ok), core_samples=int(core.sum()), core_recall=recall,
                protected_unchanged=fixed, available_fraction=available, far_samples=int(far.sum()),
                before_rms_mm=before, after_rms_mm=after, rms_drop=drop, max_move_mm=float(move.max()))


def run(freeze=False):
    cases = fixtures()
    # Bind both distance masks, noise, and clean radii. Quantize radii to nm.
    hashes = {name: hashlib.sha256(b"".join(np.rint(a*1e6).astype("<i8").tobytes()
                                            for a in data)).hexdigest() for name, data in cases.items()}
    spec = dict(limits=LIMITS, input_sha256_nm=hashes,
                script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
    OUT.mkdir(parents=True, exist_ok=True)
    manifest = OUT/"fixtures.json"
    if freeze:
        with manifest.open("x", encoding="utf8") as f:
            json.dump(spec, f, indent=2)
        return True
    if spec != json.loads(manifest.read_bytes()):
        raise ValueError("Challenge script, limits or fixtures changed")
    from tripo_prod import feature_fit
    rows = [evaluate(k, case, feature_fit.fit_features) for k, case in cases.items()]
    report = dict(**spec, fit_sha256=hashlib.sha256(Path(feature_fit.__file__).read_bytes()).hexdigest(),
                  trials=rows, passed=all(row["passed"] for row in rows))
    (OUT/"report.json").write_text(json.dumps(report, indent=2, allow_nan=False), encoding="utf8")
    print(sum(r["passed"] for r in rows), "/", len(rows))
    return report["passed"]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--freeze", action="store_true", help="Create the reference manifest once")
    raise SystemExit(0 if run(parser.parse_args().freeze) else 1)
