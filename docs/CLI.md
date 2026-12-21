# Commands, modules and external tools

[Overview](../README.md) · [Quickstart](QUICKSTART.md) · [STEP process review](FACTORY_REVIEW_EN.md) · [中文版](CLI_CN.md)

Run the examples individually with your own paths, dimensions and task IDs. Live cloud calls can upload inputs and use credits. The local workflows need no Tripo credentials.

## Cover fit and service trials

```sh
python -m benchmarks.cover_demo runs/cover
python -m tripo_prod.pattern_fit runs/cover/trial.csv --sites bottom_1 bottom_2 bottom_3 bottom_4 --travel-mm 0.6 --stops runs/cover/registered/stops.csv -o runs/fit.json
python -m benchmarks.joint_coupon runs/cover/registered runs/corner
```

The first command generates the inputs. The second checks a common XY shift at fixed rotation. The third extracts a five-part corner. See [factory review](FACTORY_REVIEW_EN.md) for measured CSV fields, exit codes and how to rerun `benchmarks.register_cover` on changed hole geometry.

## Optional External Backends & Environment Variables

Blender and Bambu Studio are auto-discovered across standard Windows, macOS, and Linux install locations and `PATH`. Use environment variables for custom paths.

| Environment Variable | Purpose | Default / Behavior |
| --- | --- | --- |
| `TRIPO_API_KEY` | Tripo OpenAPI v3 credential (`tsk_*`) | Read in memory only when running cloud `generate`/`cloud-post`/`task`; keep credentials outside project files |
| `TRIPO_API_BASE` | Override Tripo API endpoint | `https://openapi.tripo3d.ai/v3` |
| `TRIPO_V35_CLI` | Override path to `tripo_v35.py` | Bundled `tripo_prod/tripo_v35.py` |
| `TRIPO_BLENDER_EXE` / `BLENDER_EXE` | Path to `blender` executable (4.2–5.3) | Auto-detected across OS install dirs & `PATH` |
| `TRIPO_BAMBU_EXE` / `BAMBU_STUDIO_EXE` | Path to `bambu-studio` CLI executable | Auto-detected across OS install dirs & `PATH` |
| `TRIPO_BBL_PROFILE_DIR` | Path to Bambu Studio `resources/profiles/BBL` dir | Derived automatically from detected Bambu install dir |

Pure-Python / OpenCascade / `manifold3d` pipelines also run headless without Blender (`--no-blender`) or Bambu Studio (`--no-slice`).

---

## Module Architecture

| Track / Stage | Module(s) | Core Responsibility |
| --- | --- | --- |
| **Tripo 3.5 Ingestion & Cloud CLI** | `tripo_v35.py`, `tripo_v35_adapter.py` | Zero-dep Tripo v3 REST CLI, secret redaction, `.task.json` SHA-256 discovery, `Scene.graph` extraction, `auto_size` scaling, P2 quad topology detector |
| **0–2. Diagnostics, Preprocess & Align** | `diagnostics.py`, `preprocess.py`, `alignment.py` | Sampled diagnostics (`350k`), CSR components, `25k` bounded proximity proxy, lockstep multi-part manifold union, leveling & Nelder-Mead bilateral symmetry |
| **3–4. Denoise, Primitives & Parts** | `denoising.py`, `primitives.py`, `parts.py` | Scale-aware + fading-ridge curvature-anisotropy filter (`320k` 2-hop guard, dual-band `--micro-detail`), `GlobFit` analytical fitting, concavity + H3.5 native part mapping |
| **5. Engineering Conditioning** | `engineering.py`, `blender_backend.py` | SDF `open_bottom`, medial-radius `--adaptive-wall` & connected `--infill-lattice gyroid` TPMS + open plenums, `prune_trapped_internal_cavities`, deduplicated drain/vent holes |
| **5B. 3D Printing & Slicing** | `print_profiles.py`, `print_optimizer.py` | `bambu_x1c`/`bambu_a1_mini`/`sla_resin`/`sls_nylon`, `PAHT_CF`/`PPS_CF`/`@BBL A1M`, oblique `45°`/`58°` & Z-neck fracture guards, `tolerance_coupon.stl`, Bambu CLI slicer |
| **5C. DFA Multi-Part Assembly** | `assembly.py` | Functional, localized Collar-Disconnect, `--seam-mode curved_valley` harmonic saddle & build-volume splitting, 4 `manifold3d` connectors, sweep proof, DBG sequencing, STEP |
| **5D. Factory Injection & 2K DFM** | `mold_profiles.py`, `overmolding.py`, `draft_mold.py`, `parting_line.py`, `injection_dfm.py`, `packaging.py`, `factory_pipeline.py` | Dual-cone B-side core, slider clustering, tonnage & `pull_axis` sync, IDW parting & swept lip-groove, cored ribs, volcano bosses, free-beam snaps, 2K `TPE_65A`/`TPU_85A`/`TPV_70A` overmold grips + blind studs |
| **6–7. Exporters, 2D Drawings & QA** | `cad_exporter.py`, `drawing_2d.py`, `parametric_export.py`, `exporters.py`, `visual_qa.py`, `reporting.py` | 3-tier OCP STEP (`g2_subd` Catmull-Clark SubD & `c0_pn` Bezier NURBS) + CadQuery scripts, OCCT `HLRBRep_Algo` JIS/ISO A3 PDF/SVG/DXF, Cycles 4-map + `COLOR_0` PBR baking, Clay/Zebra QA |

---

## CLI Usage & Presets

### Available presets (`--preset`)
`auto`, `hard-surface`, `hybrid`, `organic`, `print-ready`, `cad-ready`, `tripo-h35`, `tripo-h35-parts`, `tripo-p2-quad`.

### Common Workflows (`ai-3d-to-cad` / `tripo-prod`)

```bash
# 0. Headless Tripo 3.5 generation / cloud post-processing / task polling (preview or chain downstream)
ai-3d-to-cad generate --mode multiview --front front.png --back back.png --recipe portfolio --dry-run
ai-3d-to-cad generate --mode image --image lamp.png --recipe parts --task-json lamp.task.json -o lamp_h35.glb --then assemble --then-printer bambu_x1c
ai-3d-to-cad cloud-post convert --task-id TASK_ID --format 3MF --flatten-bottom --pivot-to-center-bottom -o print_ready.3mf --then preview
ai-3d-to-cad task download TASK_ID -o downloaded.glb --then optimize --then-preset tripo-h35

# 1. Fast 4-view Blender 5.3 Workbench Clay+Cavity contact sheet preview (supports .glb/.stl/.obj/.3mf)
ai-3d-to-cad preview path/to/model_h35.glb -o out/preview

# 2. Diagnose any AI GLB/STL/OBJ mesh & inspect Tripo 3.5 ledger metadata + recommended command
ai-3d-to-cad diagnose path/to/model.glb --tripo-task-json path/to/tripo-task.json

# 3. Full 7-stage optimize -> Render GLB/BLEND + G2 SubD NURBS STEP + Organic micro-detail & Gyroid wall
ai-3d-to-cad optimize product.glb -o out/opt --preset organic --nurbs-continuity g2_subd --micro-detail 0.45 --preserve-textures auto --exports glb,stl,step,blend

# 4. 3D-printing orientation, adaptive variable wall + connected Gyroid TPMS lattice & Bambu slice
ai-3d-to-cad print-opt figure.glb -o out/print --preset organic --printer bambu_a1_mini --material PLA --target-height-mm 180 --shell-wall-mm 2.6 --adaptive-wall --infill-lattice gyroid --wall-loops 4

# 5. DFA Multi-Part Assembly (H3.5 native parts, planar or 3D curved concave-valley saddle seams -> STEP & Bambu G-code)
ai-3d-to-cad assemble sculpture.glb -o out/asm --strategy auto --seam-mode curved_valley --printer bambu_a1_mini --material PLA --joint-type auto

# 6. Factory DFM Injection Enclosure + 2K TPE-65A Overmolding Grips -> STEP & JIS A3 drawings
ai-3d-to-cad factory-dfm grip_housing.glb -o out/factory --material PC_ABS --wall-mm 2.4 --pull-axis z --parting-mode silhouette --overmold-grip --overmold-material TPE_65A --overmold-depth-mm 0.9

# 7. Run built-in benchmark suites
ai-3d-to-cad benchmark --suite synthetic
ai-3d-to-cad benchmark --suite assembly
ai-3d-to-cad benchmark --suite factory
ai-3d-to-cad benchmark --suite high-complexity
ai-3d-to-cad benchmark --suite organic
ai-3d-to-cad benchmark --suite real-stress --input-dir path/to/tripo_inputs
```

### Surface repair and offline checks

Run these checks from a source checkout after installation. The tests generate their own surfaces and verify them against the committed manifests. No Tripo credentials, sample GLBs or printer are required.

```bash
python -m benchmarks.panel_challenge
python -m benchmarks.band_challenge
python -m benchmarks.feature_challenge
python -m benchmarks.multiview_challenge
```

Use `python -m tripo_prod.feature_tool INPUT PLAN OUT` to fair a reviewed radial band while preserving relief. Bind the plan to the input SHA-256 and specify the scale, axis and height intervals. The result is a complete STL with an audit. For smooth bands, `tripo_prod.band_tool` also exports a local STEP shell and a separate sample solid. Check the [scope and validation procedure](SURFACE_REPAIR.md) before manufacturing.

### Product-based splitting

For unlabelled models, run a batch without joining hardware. Each file gets its own folder containing millimetre STLs in assembly position, a coloured `assembled.glb` and `split.json`. Check `batch_report.json` for individual failures. Repeated runs keep the earlier folders.

```bash
ai-3d-to-cad split case.stl tool.glb lamp.obj -o out/parts
ai-3d-to-cad split case.stl -o out/pair --input-units mm --target-parts 2
ai-3d-to-cad assemble tool.glb -o out/assembly --target-parts 3 --no-slice
ai-3d-to-cad factory-dfm tool.glb -o out/review --product-type auto
```

- Auto preserves native nodes and independent solids. Overlap belongs to the first node, or to the larger solid for unnamed shells. On fused bodies it searches mass axes, dominant face normals and world axes for grooves, necks and shoulders. It can return a single intact part.
- Use `--target-parts` to request a count. Supplementary cuts balance interface area and part volume. The default `--max-parts 8` limits new cuts. Existing solids survive even when they exceed the budget. Unmet targets retain the outputs and return a nonzero status. Print mode may subsequently add bed cuts.
- Inspect `auto_plan.source` and `cuts`. Planes use `normal · point = offset_mm` in the working frame. A `requested` cut serves the count constraint. `volume_delta_mm3` compares against preprocessed solids after overlap removal. See `auto_plan.preprocess` for scaling and cleanup. Check small detached items and integral shoulders. Geometry alone cannot establish function or protect a screen or a load-bearing feature.

`assemble` defaults to auto. Use `--product-type generic` for the legacy geometric planner. `factory-dfm` keeps the enclosure workflow by default and accepts `auto` for individual part analysis. The 15 explicit recipes expect millimetres, centred XY and +Z up after preprocessing. See `assemble --help` for the list.

```bash
ai-3d-to-cad assemble headphones.glb -o out/bom --product-type over_ear_headphones --target-max-dim-mm 195 --no-slice
ai-3d-to-cad assemble headphones.glb -o out/print --product-type over_ear_headphones --target-max-dim-mm 195 --split-intent print --printer bambu_a1_mini
ai-3d-to-cad factory-dfm headphones.glb -o out/tooling --product-type over_ear_headphones --target-max-dim-mm 195
```

- `production` keeps the manufacturing parts intact. For headphones this gives a continuous headband, two shells and two pads. `print` allows extra cuts after checking oriented size and bed margins. `--no-build-volume-split` disables those cuts. Check `all_fit_bed` if `--max-parts` limits further subdivision. The slicer determines plate count.
- Inspect `assembly_bom.json` for `semantic_fallback`, `semantic_notes` and `split_volume_delta_mm3`. The volume comparison precedes joints and print clearance. STL files are checked again after coordinate rounding and vertex welding. A closed STEP may use a simplified surface.
- `factory_dfm_report.json` identifies enclosure groups, individually analysed parts and purchased cushions. Each enclosure has its own collision check. Material recommendations and draft estimates require engineering review. A null check was not run.

### Python API Example

```python
from tripo_prod import get_preset_config, optimize_tripo_model

cfg = get_preset_config("tripo-h35", target_height_mm=160.0, exports=("glb", "stl", "step"))
result = optimize_tripo_model("model.glb", out_dir="out/api_run", config=cfg, preset="tripo-h35")
print(result.files, result.report["stage5_engineering"]["watertight"])
```
