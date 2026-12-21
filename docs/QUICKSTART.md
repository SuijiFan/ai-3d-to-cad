# From a mesh to a checked design

The first three sections generate their own inputs. Repair an enclosure, test moving assemblies, then compare wall thickness, mold access and turning checks. All examples run locally after installation without a Tripo account, a model API, a slicer or a printer.

## Install from source

Use Python 3.11 or later in an activated virtual environment. Run these commands from the repository root. The examples use the `benchmarks/` directory from the source checkout.

```sh
python -m pip install -e ".[design]"
```

Choose fresh output directories for each run. To repeat an example, change its output path and update subsequent commands to match.

## Reproduce the cover fit

```sh
python -m benchmarks.cover_demo runs/cover
python -m benchmarks.joint_coupon runs/cover/registered runs/corner
```

This example generates a three-dial controller from analytic surfaces. It shifts the four through holes and their counterbores by +0.50 mm in X while keeping the screw axes fixed. Compare `bottom_nominal.csv` and `trial.csv` in `runs/cover`. Neither contains physical measurements.

| Where to look under `runs/cover/registered/` | Expected result |
| --- | --- |
| `registration.json` → `holes_only_pose.pairs.lug_1.overlap_mm3` | About 0.986 mm³ at the centered position |
| `registration.json` → `constrained.shift_mm` and `constrained.joint_margin_mm` | Approximately [−0.275, 0] and 0.175 mm |
| `registration.json` → `stroke` and `assembly_verified` | A clear 25 mm downward stroke after removing the bottom screws and a verified assembly |
| `assembly.step` and `checks.json` | 17 solids, 136 pairs, 25 expected contacts, no detected overlap |

The second command extracts one corner into `runs/corner`. Open its `checks.json` to inspect five solids, ten part pairs and seven expected contacts. Cutting the housing changes its stiffness. This is a local joint trial.

To explore a failure, copy `bottom_nominal.csv` into a new file and add 0.90 to `bore_x_mm` and `counter_x_mm` on all four rows. Run `python -m benchmarks.register_cover runs/cover YOUR_COPY.csv runs/blocked --travel-mm 0.7`. Centering by hole clearance alone looks feasible, but the locating walls block the fit. Expect exit code 1, a diagnostic `registration.json` and no assembly STEP. See the [input conventions](FACTORY_REVIEW_EN.md) before trying measured data.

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

## 3. Check a bent shell and a STEP blank

```sh
python -m benchmarks.corner_challenge --out runs/bend
python -m tripo_prod.wall_scan runs/bend/result runs/walls --min-wall-mm 1.2
```

The first command generates a ribbed shell with a 90° bend. Check `runs/bend/report.json` for RMS error reduction on both flats, both tangencies and the arc. The verifier also compares protected surfaces against the original coordinates. The second command needs the result directory containing the checked STL and its matching audit. A nonzero exit from the screen can indicate short opposing chords or invalid samples. Inspect `runs/walls/wall.json` for counts and locations. A clean sample can miss a narrow edge. Choose a process-specific minimum for production work.

Generate a cylinder with a 6 mm radius and a height of 10 mm under `runs`. The example below assumes you have already run the bend example.

```sh
python -c "import cadquery as cq; cq.Workplane('XY').circle(6).extrude(10).val().exportStep('runs/blank.step')"
python -m tripo_prod.shop_review runs/blank.step --axis 0 0 1 --draft-deg 1 -o runs/pull.json
python -m tripo_prod.shop_review runs/blank.step --axis 0 0 1 --origin-mm 0 0 0 -o runs/turn.json
```

Look under `result` in each file. The cylinder has no obstructed draw lines along Z. Its straight side still falls below the 1° draft threshold. For turning, the cylinder stays unchanged under both sampled rotations about its central axis. A successful command means the review ran. Tools, fixturing and process capability still need verification.

## 4. Use your own model

Start with one closed, consistently oriented solid in STL or self-contained GLB. Adapt the inspection command above to the source units and viewing axes. The working frame is centered on the bounding box, in millimetres, with +X to the right and +Z toward the viewer.

**Repair and part design use different plans.** A [surface plan](../benchmarks/panel_plans/station_multiview.json) binds `source_sha256` to the original file. A [design plan](../tripo_prod/design_plan.py) binds `mesh_sha256` to the inspected working mesh in `inspection.json`. Reinspect the repaired output before planning cuts. Recompute coordinates for each new model.

For AI assistance, configure an MCP client to launch `python -m tripo_prod.design_mcp runs` over stdio from the repository root after creating `runs/`. Use a dedicated workspace and paths relative to it. Ask the client to inspect the views, probe critical surfaces, read `get_plan_schema` and submit a plan through `execute_plan`. The client supplies the AI. Check its data-sharing settings before opening private models.

**What a pass means.** `ready_for_production` stays false. The arm uses assumed capacities and loads. The unpowered frame folds with the rotor envelopes removed and the locks withdrawn. Physical fit, strength, actuator selection and flight require separate validation.

## 5. Review a serviceable controller

Use your own Y-up, closed GLB with two panel planes and three round controls. Replace 165 with the measured reference width in millimetres.

```sh
python -m benchmarks.service_panel controller.glb runs/service --width 165
python -m benchmarks.check_joint runs/service
```

Compare `stock/` with `finished/`. The housing blanks undergo pull checks before machining. The finished parts undergo assembly checks. Files in `removal/` represent ideal subtraction volumes. Never send those solids to a machine as toolpaths. The second command independently rereads the assembly and its 17 parts. Review `checks.json`, the service paths and fit assumptions in `audit.json`, the DXF drawings and the inspection sheet with the [factory review guide](FACTORY_REVIEW_EN.md). The fastener model omits thread geometry. Physical fit, torque and durability need separate trials.

The archived GLBs, device-specific slicing records and engineering trials referenced in the [surface guide](SURFACE_REPAIR.md) and [design guide](AI_DESIGN.md) are local assets. Optional `--slice` on the mechanism suite needs a local Bambu Studio installation and compatible profiles.
