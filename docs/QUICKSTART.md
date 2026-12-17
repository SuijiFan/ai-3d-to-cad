# From a mesh to a checked design

Run two local examples with generated inputs. The first repairs an enclosure and probes its roof. The second splits a robot arm and a folding frame using supplied design plans. Both work offline after installation without a Tripo account, a model API, a slicer or a printer.

## Install from source

Use Python 3.11 or later in an activated virtual environment. Run these commands from the repository root. The examples use the `benchmarks/` directory from the source checkout.

```sh
python -m pip install -e ".[design]"
```

Choose fresh output directories for each run. To repeat an example, change its output path and update subsequent commands to match.

## 1. Repair two faces of an enclosure

```sh
python -m benchmarks.multiview_challenge --out runs/enclosure
```

This builds a 96 mm enclosure with a through hole, sleeve, blind recess, rib and groove. The command creates `source.stl` and a matching `plan.json`, repairs the top and front together, then reads back `result/product.stl`.

- Open `runs/enclosure/report.json`. A pass requires at least a 50% drop in RMS position error in **each** predefined flat region. The check also covers topology, a 0.2 mm movement budget and unchanged triangles in the protected regions and outside both repair areas.
- Compare `result/audit.json` with the report. The audit measures local ripple on offset rays. The benchmark measures error against known planes. These scores answer different questions.

To replay only the repair, run the command below. If a geometry check fails, inspect `runs/replay-repair/audit.json` for the reason. A source hash mismatch stops the command before it creates an output directory.

```sh
python -m tripo_prod.multiview_tool runs/enclosure/source.stl runs/enclosure/plan.json runs/replay-repair
```

Inspect the repaired STL as a potential input to part design.

```sh
python -m tripo_prod.design_studio inspect runs/enclosure/result/product.stl runs/new-inspection --units mm --front 0 0 1 --right 1 0 0 --tolerance-mm 0
python -m tripo_prod.design_studio probe runs/new-inspection --xy 0 0 --xy -17 3
```

Check `runs/new-inspection/views.png` for orientation. The first ray should cross two surfaces about 6 mm apart. The second passes through the hole and should return an empty `hits` list. This is a spot check of the roof and hole.

## 2. Split and test two mechanisms

```sh
python -m benchmarks.mechanism_suite runs/mechanisms
```

The suite generates two separate fused solids. Its [example plans](../benchmarks/mechanism_suite.py) specify cuts, pivots, protected regions, removal order and joint motion. Look under `runs/mechanisms/`.

| Output | What to check |
| --- | --- |
| `suite.json` | The arm has 9 parts and the folding frame has 13. Both should pass their motion checks. |
| `robot/`, `quad/` | Open `motion.glb` or `motion.png`. Compare `design_plan.json` with `audit.json`. The STL files in `parts/` share assembly coordinates. Files in `print/` use individual print orientations. |
| `rejected-*/audit.json` | These are expected failures. For example, the arm can clear a fixture at every waypoint yet hit it during a move. |
| `route_trial.json` | The revised route adds a wrist waypoint. The fixture stays in place, the target stays the same and the STL files must remain byte-identical. |

Replay the arm plan independently against its original inspection.

```sh
python -m tripo_prod.design_studio run runs/mechanisms/robot-inspection runs/mechanisms/robot/design_plan.json runs/replay
```

Look for `"passed": true` in `runs/replay/audit.json`. On rejection, read `stage` and `error`, correct the design and retry in a fresh folder. Keep the original load, clearance and protected-surface requirements.

## 3. Use your own model

Start with one closed, consistently oriented solid in STL or self-contained GLB. Adapt the inspection command above to the source units and viewing axes. The working frame is centered on the bounding box, in millimetres, with +X to the right and +Z toward the viewer.

**Repair and part design use different plans.** A [surface plan](../benchmarks/panel_plans/station_multiview.json) binds `source_sha256` to the original file. A [design plan](../tripo_prod/design_plan.py) binds `mesh_sha256` to the inspected working mesh in `inspection.json`. Reinspect the repaired output before planning cuts. Recompute coordinates for each new model.

For AI assistance, configure an MCP client to launch `python -m tripo_prod.design_mcp runs` over stdio from the repository root after creating `runs/`. Use a dedicated workspace and paths relative to it. Ask the client to inspect the views, probe critical surfaces, read `get_plan_schema` and submit a plan through `execute_plan`. The client supplies the AI. Check its data-sharing settings before opening private models.

**What a pass means.** `ready_for_production` stays false. The arm uses assumed capacities and loads. The unpowered frame folds with the rotor envelopes removed and the locks withdrawn. Physical fit, strength, actuator selection and flight require separate validation.

The archived GLBs, device-specific slicing records and engineering trials referenced in the [surface guide](SURFACE_REPAIR.md) and [design guide](AI_DESIGN.md) are local assets. The examples above generate their own evidence. Optional `--slice` on the mechanism suite needs a local Bambu Studio installation and compatible profiles.
