"""Generate a four-hole cover trial and compare two ways to position it."""

import argparse
import csv
import json
from pathlib import Path

import numpy as np

from benchmarks.rebuild_dac import _sha
from benchmarks.register_cover import run
from benchmarks.service_panel import _bottom_pattern
from benchmarks.shop_panel import candidate
from tripo_prod.panel_rebuild import build_stages, fit
from tripo_prod.service_joint import add_joint


def synthetic_console(count=3):
    # Analytic surface patches with different width, panel slope, break and dial layout.
    rng = np.random.default_rng(72)
    rand = rng.uniform
    patches = []
    w, d, m, b = 90., 64., .23, 57.
    x, y = rand(-86,86,80000), rand(-60,60,80000)
    z = np.minimum(b+m*y, 66.6+.01*y)
    patches.append(np.c_[x,y,z])
    for sign in (-1,1):
        z = rand(0,39,12000)
        patches.append(np.c_[sign*(w-.018*z),rand(-58,58,len(z)),z])
        patches.append(np.c_[rand(-86,86,len(z)),sign*(d-.014*z),z])
        for side in (-1,1):
            arm = rand(.05,1.95,len(z))
            patches.append(np.c_[sign*(w-.018*z-arm),side*(d-.014*z-2+arm),z])
        y, cut = rand(-32,32,4000),rand(.05,1.75,4000)
        z = b+y*m-(1.8-cut)*np.hypot(1,m)
        patches.append(np.c_[sign*(w-.018*z-cut),y,z])
    for cx,cy,r,h in [(-56,5,10,11),(-15,-6,13,8),(37,3,20,14)][:count]:
        theta = rand(0,2*np.pi,30000)
        wall = rng.random(len(theta))<.7
        radius = np.where(wall, r, r*np.sqrt(rng.random(len(theta))))
        height = np.where(wall, rand(.5,h,len(theta)), h)
        along = cy+np.sin(theta)*radius
        y = (along-m*height)/np.hypot(1,m)
        z = b + (height+m*along)/np.hypot(1,m)
        patches.append(np.c_[cx+np.cos(theta)*radius,y,z])
    return np.vstack(patches)


def build_fixture(source):
    """Write the nominal parts and blank inspection sheet into a new workspace."""
    (source/"stock").mkdir()
    (source/"finished").mkdir()
    p = candidate(fit(synthetic_console()))
    # A wider outer gap shifts the inner lip close to the fixed lug steps.
    p["construction"]["lap_clearance_mm"] = .75
    parts, _, stages = build_stages(p, bonded_lap=True)
    hardware, joints = add_joint(p, parts, stages)
    (source/"parameters.json").write_text(json.dumps(p))
    _bottom_pattern(source, joints)
    for key in ("base", "upper"):
        stages[key][0].exportStep(str(source/"stock"/f"{key}.step"))
    for key, part in {**parts, **hardware}.items():
        part.exportStep(str(source/"finished"/f"{key}.step"))
    hashes = {path.relative_to(source).as_posix():_sha(path)
              for path in source.rglob("*") if path.is_file()}
    (source/"exterior.json").write_text(json.dumps(dict(sha256=hashes)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path, help="New directory for the synthetic controller and trial")
    out = parser.parse_args().out
    out.mkdir(parents=True, exist_ok=False)
    build_fixture(out)
    with (out/"bottom_nominal.csv").open(encoding="utf-8-sig") as stream:
        rows = list(csv.DictReader(stream))
    for row in rows:
        for key in ("bore_x_mm", "counter_x_mm"):
            row[key] = float(row[key]) + .5
    trial = out/"trial.csv"
    with trial.open("x", newline="", encoding="utf8") as stream:
        writer = csv.DictWriter(stream, list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    report = run(out, trial, out/"registered", .6)
    overlap = report["holes_only_pose"]["pairs"]["lug_1"]["overlap_mm3"]
    fit = report["constrained"]
    print(f"Holes only: lug_1 overlap {overlap:.4f} mm^3")
    print(f"With stops: X shift {fit['shift_mm'][0]:.3f} mm, joint margin {fit['joint_margin_mm']:.3f} mm")
    print("Assembly verified:", report["assembly_verified"])
    print(out/"registered"/"registration.json")
    return 0 if report["assembly_verified"] and overlap > .1 else 1


if __name__ == "__main__":
    raise SystemExit(main())
