# AI-3D-to-CAD

**English** · [简体中文](README_CN.md) · [Quickstart](docs/QUICKSTART.md) · [Factory review](docs/FACTORY_REVIEW_EN.md) · [CLI reference](docs/CLI.md) · [Releases](https://github.com/SuijiFan/ai-3d-to-cad/releases)

[![CI](https://github.com/SuijiFan/ai-3d-to-cad/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/SuijiFan/ai-3d-to-cad/actions/workflows/ci.yml)
[![Version](https://img.shields.io/badge/release-v1.3.0-087f70)](CHANGELOG.md)
[![Python](https://img.shields.io/badge/python-3.11%2B-286997)](pyproject.toml)
[![License](https://img.shields.io/badge/license-MIT-555)](LICENSE)

Repair an AI-generated mesh, split it into parts and check how those parts fit and move. Use Tripo exports or bring a local mesh. An AI client can propose cuts and mechanisms. Local geometry tools execute the plan, measure the result and reject failed candidates.

**New in v1.3.0** — Check mold access on the blank, test a turning operation against its spindle axis, then inspect assembly and removal on the finished parts.

![A test enclosure with its through-hole, blind pocket, rib and groove highlighted. The two error maps compare the same regions before and after repair.](docs/assets/multiview.png)

**Two faces, one enclosure.** On this generated 96 mm shell, RMS position error fell from 26.15 to 5.38 µm on the roof and from 26.15 to 12.13 µm on the front. The [independent check](benchmarks/multiview_challenge.py) compares the exported STL with known planes and checks protected triangles. These are digital test results on specified regions. Grey areas are excluded from the error maps.

## Run it locally

Use an activated Python 3.11+ virtual environment. These examples generate their own inputs. After installation they run without cloud credentials, Blender or a slicer.

```bash
git clone https://github.com/SuijiFan/ai-3d-to-cad.git
cd ai-3d-to-cad
python -m pip install ".[design]"
ai-3d-to-cad --version
python -m benchmarks.multiview_challenge --out runs/enclosure
python -m benchmarks.mechanism_suite runs/mechanisms
```

Open `runs/enclosure/report.json` and `runs/enclosure/result/product.stl`. The second example writes `suite.json`, motion previews and rejected cases under `runs/mechanisms/`. Give each run a fresh directory. The [walkthrough](docs/QUICKSTART.md) shows how to replay a plan, inspect the roof and probe the hole.

For a wheel install, download the wheel from [v1.3.0](https://github.com/SuijiFan/ai-3d-to-cad/releases/tag/v1.3.0) and run `python -m pip install "ai_3d_to_cad-1.3.0-py3-none-any.whl[design]"` in the download directory. Omit `[design]` for the core mesh and CAD tools. The frozen benchmark manifests and tests ship in the source distribution.

## Choose a workflow

| Goal | Entry point | Review first |
| --- | --- | --- |
| Inspect and clean a mesh | `ai-3d-to-cad diagnose` and `optimize` | Units, body count, topology and shape deviation |
| Repair folds or punctures and locate thin areas | `tripo_prod.contact_repair`, `tripo_prod.wall_scan` | Movement budget, keep-outs, short opposing chords and invalid samples |
| Repair a bend or a freeform surface | `tripo_prod.corner_scan`, `tripo_prod.freeform_scan` | Proposed regions, transitions, interior and mounting faces |
| Smooth selected walls while preserving features | `python -m tripo_prod.multiview_tool INPUT PLAN OUT` | Per-view measurements, silhouette and protected areas in `audit.json` |
| Recover a smooth panel or rotational band | `tripo_prod.skin_tool` or `tripo_prod.band_tool` | Local STEP surface, sample solid and read-back checks |
| Split mixed inputs without joints | `ai-3d-to-cad split` | `batch_report.json`, per-model `split.json` and `assembled.glb` |
| Design functional parts or moving assemblies | `tripo-design inspect`, `probe` and `run` | Design plan, removal order, motion and export audit |
| Plan joints, printing or mold review | `assemble`, `print-opt` and `factory-dfm` | Part list, build volume, tooling assumptions and drawings |
| Review a single STEP solid or a serviceable enclosure | `tripo_prod.shop_review`, `benchmarks.service_panel` | Blanks, finished parts, process assumptions, contacts and removal paths |

```mermaid
flowchart LR
    A[Calibrated mesh] --> B[Inspect and repair]
    B --> C[Automatic split]
    B --> D[Human or AI design plan]
    C --> E[Check parts and interfaces]
    D --> E
    E -->|Failed check| D
    E -->|Accepted geometry| F[Review exports and prototype]
```

### Bring your own model

```bash
ai-3d-to-cad diagnose case.glb
ai-3d-to-cad split case.glb bracket.stl -o runs/parts
ai-3d-to-cad assemble case.glb -o runs/assembly --no-slice
ai-3d-to-cad factory-dfm case.glb -o runs/dfm --product-type auto
```

Automatic splitting preserves existing nodes and separate solids first. A fused object can stay in one piece when the algorithm finds no convincing seam. Check inferred cuts against function, especially around screens, fasteners and loads. For a known part count use `--target-parts`. An unmet count returns a nonzero status.

For local repair, bind the [example plan](benchmarks/panel_plans/station_multiview.json) to your own file hash, scale, coordinate frame and protected mounting areas. Overlapping edits reject the group. Reinspect the exported mesh before designing parts. A repair plan and a part design plan use different hashes and coordinate frames.

### From mesh repair to factory review

Generate a bent shell, check both tangencies and screen the repaired STL for thin areas. The 1.2 mm threshold applies only to this example.

```bash
python -m benchmarks.corner_challenge --out runs/bend
python -m tripo_prod.wall_scan runs/bend/result runs/walls --min-wall-mm 1.2
```

The following commands use your own files. The first two inspect single STEP solids for straight pull and concentric turning. The third requires a closed, Y-up GLB of a controller with two panel planes and three dials. The example uses a calibrated width of 165 mm.

```bash
python -m tripo_prod.shop_review housing.step --axis 0 0 1 --draft-deg 1 -o pull.json
python -m tripo_prod.shop_review blank.step --axis 0 0 1 --origin-mm 0 0 0 -o turning.json
python -m benchmarks.service_panel controller.glb runs/service --width 165
python -m benchmarks.check_joint runs/service
```

The [serviceable design](docs/FACTORY_REVIEW_EN.md) uses four identical mounting blocks and eight screws. The independent check compares 17 finished parts with the assembly STEP and checks 25 expected contacts across 136 pairs. Inspect `audit.json` and `checks.json` before reviewing tolerances, strength and process constraints with a supplier.

### Design and test a moving assembly

| [Robot arm · 9 parts](docs/assets/robot-motion.png) | [Folding frame · 13 parts](docs/assets/quad-motion.png) |
| --- | --- |
| ![Arm and gripper moving through four poses](docs/assets/robot-motion.png) | ![Four hinged arms folding from zero to 68 degrees](docs/assets/quad-motion.png) |

All four arm waypoints cleared a fixture by over 18 mm, yet a jaw hit it halfway through the second segment. Adding a wrist waypoint kept the same parts and final pose. The calculated clearance lower bound reached 0.1537 mm against a 0.15 mm target. Inspect `route_trial.json` to reproduce the comparison. The folding frame is an unpowered geometry test with the locks withdrawn and rotor envelopes removed.

The [local MCP server](tripo_prod/design_mcp.py) exposes inspection, planning and review tools to an external AI client. Supply the use case, process, critical interfaces, loads and motion constraints. The client provides the model. Review its data-sharing settings before working on private designs.

## Upgrade notes

- When upgrading from v1.2, check the scope of each `factory-dfm` estimate. BOM clamp tonnage can be null when the process or resin is unresolved. Failed ray casts now stop the affected assessment.
- `tripo-prod` remains an alias for `ai-3d-to-cad`. `tripo-v35` remains available for optional Tripo cloud operations.
- `assemble` defaults to `--product-type auto`. Select `generic` for the previous geometric planner. `factory-dfm` keeps its enclosure default. Use `auto` for per-part review.
- The default `--split-intent production` preserves the planned parts. Choose `print` to permit extra bed-size cuts. Recheck old seam assumptions before reusing a job.
- Install the design extra for plan validation and MCP. Those tools use Manifold 3.x. Use `python -m pip check` after upgrading.

## Verification and limits

[CI and local test commands](CONTRIBUTING.md) cover generated surfaces, design rules, rejection cases and the local MCP connection. The [surface guide](docs/SURFACE_REPAIR.md) and [design guide](docs/AI_DESIGN.md) include additional local trials in Chinese. The [v1.1.0 archive](https://github.com/SuijiFan/ai-3d-to-cad/tree/1237f6df2042eccff6355c5d210ecba7079abaee) preserves the original Tripo stress tables. Private meshes and manufacturing outputs are excluded.

A successful check covers only the supplied geometry and assumptions. Feature-bearing multi-view repairs export a mesh. STEP outputs have their own fit and solid checks. Confirm tolerances, materials, loads and fabrication on physical samples before production. The mechanism examples make no flight or hardware certification claims.

[Surface QA](docs/assets/surface_qa_comparison.png) · [Assembly](docs/assets/dfa_assembly_qa.png) · [Mold review](docs/assets/factory_dfm_qa.png) · [Drawing](docs/assets/jis_a3_drawing_preview.png) · [Changelog](CHANGELOG.md) · [MIT license](LICENSE)
