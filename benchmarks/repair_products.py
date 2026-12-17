"""Replay failures on archived inspections of two Tripo products."""
import argparse
import json
from math import cos, sin, pi
from pathlib import Path

from .real_mechanism import real_plan
from tripo_prod.design_repair import RepairPolicy, repair_plan


def console(root):
    # Reuse the original failed A1 mini plan. The search does not see the previous manual seams.
    raw = (root/"small-bed-r3/design_plan.json").read_bytes()
    return root/"console", json.loads(raw), RepairPolicy(allow_bonding=["front", "rear"], attempts=6)


def guard(root, capacity=.0052):
    folder = root/"dac"
    plan = real_plan(json.loads((folder/"inspection.json").read_bytes())["mesh_sha256"])
    plan.update(process="fdm", printer="bambu_x1c", material="PLA")
    plan["mechanism"]["loads"]["capacities"]["lift"] = capacity
    plan["assumptions"].append("Screen an assumed holding torque budget. Preserve the original 90 degree gauge.")

    def recess(x, y, radius):
        return dict(op="feature", mode="cut", part="guard",
                    geometry=dict(kind="cylinder", start_mm=[x,y,45.], end_mm=[x,y,47.9], radius_mm=radius))

    ring = [recess(35+17.5*cos(i*pi/3), 17.5*sin(i*pi/3), 8.) for i in range(6)]
    policy = RepairPolicy(attempts=4, proposals=[
        dict(name="dish", when="loads", reason="Cut one large recess under the lid, leaving the top face intact.",
             features=[recess(35,0,24)]),
        dict(name="webs", when="loads", reason="Keep the central witness and radial webs between six reliefs.",
             features=ring)])
    return folder, plan, policy


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("source", type=Path)
    cli.add_argument("out", type=Path)
    cli.add_argument("case", choices=["console","guard","impossible"])
    args = cli.parse_args()
    example = console(args.source) if args.case == "console" else guard(
        args.source, .002 if args.case == "impossible" else .0052)
    print(json.dumps(repair_plan(*example, args.out), indent=2))
