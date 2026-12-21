# AI-3D-to-CAD · Mesh repair, part design and manufacturing review

[简体中文](README_CN.md) · [Quickstart](docs/QUICKSTART.md) · [Factory review](docs/FACTORY_REVIEW_EN.md) · [CLI reference](docs/CLI.md) · [Download v1.4.0](https://github.com/SuijiFan/ai-3d-to-cad/releases/tag/v1.4.0)

[![CI](https://github.com/SuijiFan/ai-3d-to-cad/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/SuijiFan/ai-3d-to-cad/actions/workflows/ci.yml)
[![Version](https://img.shields.io/badge/release-v1.4.0-087f70)](https://github.com/SuijiFan/ai-3d-to-cad/releases/tag/v1.4.0)
[![Python](https://img.shields.io/badge/python-3.11%2B-286997)](pyproject.toml)
[![License](https://img.shields.io/badge/license-MIT-555)](LICENSE)

AI-3D-to-CAD is a local Python toolkit for working with meshes from Tripo, Meshy and other 3D generators. It repairs mesh geometry, separates functional parts, checks joints and motion, and helps review designs for 3D printing, injection molding and turning. You can also inspect an existing single-solid STEP file directly.

You supply the physical dimensions, materials, manufacturing process, assembly requirements and acceptance criteria. The software can infer cuts from geometry or execute a plan written by a designer or an external AI. Local checks report shape deviations, interference and failed constraints.

**Version 1.4.0** adds [cover registration and removal checks](#cover-registration-and-removal) that account for the entire hole pattern, the locating lip and the mounting lugs. It includes separate nominal and inspection sheets, a drilling trial and a five-part corner specimen. The public demo generates the controller and the reports locally.

## Capabilities and outputs

| Task | Input and processing | Main outputs |
| --- | --- | --- |
| Mesh inspection and cleanup | Read GLB, glTF, OBJ, STL or 3MF. Inspect topology, components, noise and symmetry. Set scale, alignment and smoothing. | Diagnostic JSON, `report.json`, `report.md` and selected exports such as GLB, STL, 3MF or STEP |
| Local surface repair | Define views, regions, protected areas and displacement limits. Treat ripples, bends, local folds and punctures. Sample thin regions. | Repaired mesh, movement and protected-region checks, wall samples |
| Part separation and joints | Preserve existing components or infer cuts. Choose connectors, insertion directions and an assembly sequence for the product type. | Depending on the command, part STLs, assembly and exploded views, bill of materials and assembly guide |
| Mechanism design | Specify holes, locating features, revolute or prismatic joints. Check keep-outs, motion paths, removal order and supplied load cases. | `design_plan.json`, `audit.json`, part geometry and motion previews |
| Print preparation | Apply machine and material profiles, review orientation and build volume, add hollowing or drains and optionally invoke Bambu Studio. | Print-oriented STL, `print_report.json` and optional slicer output |
| CAD and manufacturing review | Fit local panels or rotational bands, check individual STEP solids for mold access and rotational symmetry, or evaluate enclosure parting, draft and packaging. | STEP surfaces or solids, process reports and workflow-specific drawings, bills of materials and inspection sheets |

**Output scope.** These workflows run independently. A repaired STL remains a mesh. A general STEP export can contain fitted surfaces, an open set of faces or a faceted approximation. Check closure and geometric error. The controller example reconstructs a specific product family. The software cannot recover an arbitrary model's original feature history, design tolerances or complete production drawings.

## Installation and examples

Use an activated Python 3.11+ virtual environment. The `design` extra includes plan validation and the local MCP server. Once installed, the public examples run offline without a Tripo account, Blender or a slicer.

```sh
git clone https://github.com/SuijiFan/ai-3d-to-cad.git
cd ai-3d-to-cad
python -m pip install ".[design]"
python -m pip check
ai-3d-to-cad --version
```

Alternatively, download the wheel from [Releases](https://github.com/SuijiFan/ai-3d-to-cad/releases/tag/v1.4.0) and run `python -m pip install "ai_3d_to_cad-1.4.0-py3-none-any.whl[design]"` in the download directory. The source distribution includes tests, documentation and frozen benchmark manifests. Use a new output directory for each run.

| Independent example | Command | First file to inspect |
| --- | --- | --- |
| [Multi-view repair](#surface-repair-and-wall-thickness) | `python -m benchmarks.multiview_challenge --out runs/enclosure` | `runs/enclosure/report.json` |
| [Robot arm and folding frame](#part-design-and-motion-checks) | `python -m benchmarks.mechanism_suite runs/mechanisms` | `runs/mechanisms/suite.json` |
| [Controller cover](#cover-registration-and-removal) | `python -m benchmarks.cover_demo runs/cover` | `runs/cover/registered/registration.json` |

## Working with your own mesh

Start with `diagnose`, then choose the operation you need. Each command below reads its own input. Replace the filenames with your paths. The STL cleanup example assumes millimetres.

```sh
ai-3d-to-cad diagnose case.glb
ai-3d-to-cad optimize case.stl -o runs/clean --input-units mm --exports glb,stl --no-blender
ai-3d-to-cad split case.glb bracket.stl -o runs/parts
ai-3d-to-cad assemble case.glb -o runs/assembly --no-slice
ai-3d-to-cad print-opt case.glb -o runs/print --printer bambu_a1_mini --material PLA --no-slice
ai-3d-to-cad factory-dfm case.glb -o runs/dfm --product-type auto
```

- **Dimensions and shape.** Check the input units and orientation against a known dimension. `diagnose` reports the raw mesh. `optimize` applies the chosen preset and records deviations and exports in `report.json`. Request STEP with `--exports glb,stl,step`. The fit uses the exterior mesh. Check hollowing and drain holes separately on the manufacturing mesh.
- **Parts without joints.** `split` preserves existing scene nodes and separate solids first. A fused mesh can remain one part if there is no clear seam. For example, the default split of `result/product.stl` from the multi-view demo returns one part with `single_solid` in the report. Review the batch in `batch_report.json` and each model in `split.json` and `assembled.glb`. An unmet `--target-parts` count returns a nonzero exit status.
- **Parts with joints.** `assemble` generates parts, connectors, `assembly_bom.json` and `assembly_guide.md`. Check collisions, insertion paths, assembly order and machine limits. The default keeps functional parts together. Use `--split-intent print` to allow additional cuts for bed size.
- **Printing and molding.** `print-opt` evaluates print orientation and printer limits. `factory-dfm` assumes an enclosure by default. Use `--product-type auto` for per-part assessment. Read `analysis_scope`, `step_representation` and `step_volume_comparison` in `factory_dfm_report.json`. Clamp tonnage can be unavailable if the process or resin is unresolved.

## Surface repair and wall thickness

![Synthetic enclosure with a protected through-hole, recess, rib and groove. Error maps compare selected roof and front regions before and after repair.](docs/assets/multiview.png)

The multi-view example repairs two surfaces of a 96 mm synthetic enclosure. The [independent benchmark](benchmarks/multiview_challenge.py) reads `result/product.stl` back, compares the selected regions against known planes and checks protected triangles. RMS position error fell from 26.15 to 5.38 µm on the roof and from 26.15 to 12.13 µm on the front. Grey areas are excluded. The measurements describe deviations from digital reference planes.

To adapt the [multi-view plan](benchmarks/panel_plans/station_multiview.json), update `source_sha256`, scale, coordinates, selected areas and protected regions for your mesh. Edits that overlap on the same triangles reject the group. The `corner_scan`, `freeform_scan` and `contact_repair` modules address bends, freeform regions and local contact defects. See the [walkthrough](docs/QUICKSTART.md) and [surface guide in Chinese](docs/SURFACE_REPAIR.md).

```sh
python -m benchmarks.corner_challenge --out runs/bend
python -m tripo_prod.wall_scan runs/bend/result runs/walls --min-wall-mm 1.2
```

This example generates a ribbed shell, checks the arc, both tangencies and adjacent flats, then samples the audited STL. Inspect short chords between opposing surfaces and invalid samples in `runs/walls/wall.json`. The 1.2 mm threshold applies to this example. Sampling can miss narrow areas.

## Part design and motion checks

For parts with functional constraints, `tripo-design` takes a single closed, consistently oriented solid in STL or self-contained GLB. Specify units, front and right directions, then inspect views and critical sections. The first two commands use the enclosure output. The third replays the arm plan from the mechanism suite.

```sh
tripo-design inspect runs/enclosure/result/product.stl runs/inspection --units mm --front 0 0 1 --right 1 0 0 --tolerance-mm 0
tripo-design probe runs/inspection --xy 0 0 --xy -17 3
tripo-design run runs/mechanisms/robot-inspection runs/mechanisms/robot/design_plan.json runs/replay
```

1. **Inspect.** `inspect` writes `inspection.json`, `model.npz` and `views.png`. `probe` casts rays along −Z at specified XY locations. Here the two hits at (0, 0) are about 6 mm apart. The ray through the bore at (−17, 3) returns no hits. A design plan uses the inspected working mesh's `mesh_sha256`. Inspect the mesh again after repair.
2. **Plan.** A designer or external AI uses the intended function, process, loads and protected areas to specify cuts, joints, locating features, bores, axes, travel and removal order. The repository includes [example plans](benchmarks/mechanism_suite.py) and a [local MCP server](tripo_prod/design_mcp.py). The external client supplies the AI model. Check its data-sharing settings before sharing private designs.
3. **Run and review.** Local tools apply Boolean operations, check solids, keep-outs and motion, and read exported STLs back. On success, review `parts/`, `assembled.glb`, `exploded.glb` and `audit.json`. For a rejected plan, check `stage` and `error`. The `repair_plan` tool can test bounded revisions under the original constraints. See the [design guide in Chinese](docs/AI_DESIGN.md).

| [Robot arm · 9 parts](docs/assets/robot-motion.png) | [Folding frame · 13 parts](docs/assets/quad-motion.png) |
| --- | --- |
| ![Gripper moving through the planned poses](docs/assets/robot-motion.png) | ![Four arms folding after the locking pins are withdrawn](docs/assets/quad-motion.png) |

The arm cleared the fixture by more than 18 mm at all four original poses. A jaw collided with the fixture halfway through the second segment. Adding one wrist waypoint kept the same part STLs and final pose. The revised path's computed clearance lower bound was 0.1537 mm against a 0.15 mm target. See `route_trial.json`. The frame example checks folding with locks withdrawn and rotor envelopes removed. Load checks depend on supplied masses and capacities. Fatigue, dynamics and flight require separate validation.

## Cover registration and removal

[![Exploded view of the 17-part controller and sections showing the locating lip against a mounting lug at two cover positions.](docs/assets/cover-fit.png)](docs/FACTORY_REVIEW_EN.md)

The [controller demo](benchmarks/cover_demo.py) uses synthetic surfaces to build an upper housing, a cover, three knobs, four mounting lugs and eight screws. It offsets all four bores and counterbores by +0.50 mm along X. With rotation fixed and XY travel limited to a 0.60 mm radius, the solver compares alignment by holes alone with a position that also accounts for the locating lip and lugs.

| Positioning rule | X shift | Geometry check |
| --- | --- | --- |
| Center the holes | −0.500 mm | The lip interferes with the first lug by 0.050 mm, with a 0.986 mm³ overlap |
| Include the locating stops | −0.275 mm | Minimum joint margin of 0.175 mm and a clear 25 mm removal stroke with the bottom screws removed |

Under `runs/cover/registered/`, `registration.json` records both positions, intersections and the removal check. The STEP read-back report `checks.json` covers 17 solids in `assembly.step`, 136 part pairs and 25 expected contacts. If no position satisfies the constraints, the trial writes a diagnostic report and withholds the assembly.

```sh
python -m benchmarks.joint_coupon runs/cover/registered runs/corner
python -m tripo_prod.pattern_fit runs/cover/trial.csv --sites bottom_1 bottom_2 bottom_3 bottom_4 --travel-mm 0.6 --stops runs/cover/registered/stops.csv -o runs/fit.json
```

The first command clips one corner of the housing and cover, retaining the lug and two screws. It checks ten pairs and seven expected contacts across five solids. The second replays the common XY shift from the simulated CSV. Record actual measurements on a copy of `bottom_inspection.csv` and keep `bottom_nominal.csv` for reference. Use `benchmarks.register_cover` for drilling trials with unchanged hardware and seating heights. Cutting the corner changes stiffness, so test warpage and repeated fastening on complete housings.

## STEP and manufacturing review

```sh
python -m tripo_prod.shop_review housing.step --axis 0 0 1 --draft-deg 1 -o pull.json
python -m tripo_prod.shop_review blank.step --axis 0 0 1 --origin-mm 0 0 0 -o turning.json
python -m benchmarks.service_panel controller.glb runs/service --width 165
python -m benchmarks.check_joint runs/service
```

- **Existing STEP solid.** The first two commands test one valid solid for straight-pull obstructions and low draft, or compare the solid against copies rotated 90° and 37° about a spindle axis. Check `result` after a successful run. Rotational tests leave fixturing, tool reach and operation order open for review.
- **Local surfaces and solids.** `tripo_prod.skin_tool` and `tripo_prod.band_tool` produce local STEP geometry and samples for selected panels or rotational bands. After general STEP export, check `step_valid_raw`, `step_valid`, `is_closed_solid` and `roundtrip_p95_mm` together and remeasure critical interfaces.
- **Controller reconstruction.** The last two commands require a closed, Y-up GLB with two panel planes and three raised round controls. The example uses a calibrated width of 165 mm. The tool separates stock, finished parts, assembly STEP, DXF drawings and inspection sheets. Check mold access on the blank and assembly on finished parts. See the [factory review guide](docs/FACTORY_REVIEW_EN.md).

## Upgrade notes

- For v1.4 cover trials, rerun `benchmarks.service_panel` in a new folder. Preserve `bottom_nominal.csv` as the design reference and use a separate copy of `bottom_inspection.csv` for each specimen.
- When upgrading from v1.2, check the scope of each `factory-dfm` estimate. BOM clamp tonnage can be null when the process or resin is unresolved. Failed ray casts now stop the affected assessment.
- `tripo-prod` remains an alias for `ai-3d-to-cad`. `tripo-v35` remains available for optional Tripo cloud operations.
- `assemble` defaults to `--product-type auto`. Select `generic` for the previous geometric planner. `factory-dfm` keeps its enclosure default. Use `auto` for per-part review.
- The default `--split-intent production` preserves the planned parts. Choose `print` to permit extra bed-size cuts. Recheck old seam assumptions before reusing a job.
- Install the design extra for plan validation and MCP. Those tools use Manifold 3.x. Use `python -m pip check` after upgrading.

## Verification and limits

[CI and local test commands](CONTRIBUTING.md) cover generated surfaces, design rules, rejection cases and the local MCP connection. The [surface guide](docs/SURFACE_REPAIR.md) and [design guide](docs/AI_DESIGN.md) include additional local trials in Chinese. The [v1.1.0 archive](https://github.com/SuijiFan/ai-3d-to-cad/tree/1237f6df2042eccff6355c5d210ecba7079abaee) preserves the original Tripo stress tables. Private meshes and manufacturing outputs are excluded.

Each check covers the supplied geometry, process assumptions and load cases. For example, `assembly_verified` can be true while `ready_for_production` stays false. Confirm measured tolerances, shrinkage and warpage, fastening torque, loads and machine capability through supplier review, trial assembly and first-article inspection.

[Surface QA](docs/assets/surface_qa_comparison.png) · [Assembly](docs/assets/dfa_assembly_qa.png) · [Mold review](docs/assets/factory_dfm_qa.png) · [Drawing](docs/assets/jis_a3_drawing_preview.png) · [Changelog](CHANGELOG.md) · [MIT license](LICENSE)
