<div align="center">

# AI-3D-to-CAD: Convert AI 3D Meshes to STEP CAD, Multi-Part 3D Prints & Injection-Molding DFM

**English** | [简体中文](README_CN.md)

[![Version](https://img.shields.io/badge/version-v0.9.1-blue.svg)](CHANGELOG.md)
[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)
[![Python](https://img.shields.io/badge/python-%3E%3D3.11-blue.svg)](pyproject.toml)
[![Tests](https://img.shields.io/badge/tests-65%2F65%20passing-brightgreen.svg)](#unit-tests)
[![Tripo 3.5](https://img.shields.io/badge/Tripo%203.5-H3.5%20%7C%20Texture%20v3.5%20%7C%20P2-purple.svg)](#supported-ai-3d-generators--input-formats)

Turn messy AI-generated 3D meshes (**Tripo 3.5**, **Hunyuan3D**, **Meshy**, **Hyper3D Rodin**, **TRELLIS**, `.glb`/`.stl`/`.obj`/`.3mf`) into **watertight printable parts**, **zero-interference multi-part assemblies**, **editable NURBS/B-Rep `STEP` solids**, **Bambu Studio `.gcode.3mf` slices**, and **injection-molding DFM + JIS/ISO A3 2D drawings**.

*将 AI 生成网格（Tripo 3.5、混元 Hunyuan3D、Meshy、Rodin、TRELLIS 等 GLB/STL/OBJ/3MF）一键重整为可编辑 **STEP/CAD 实体**、零干涉 **3D 打印自动拆件与拓竹切片**、及 **工厂注塑模具 DFM 与 JIS/ISO 2D 工程图纸**。*

</div>

---

## Visual Gallery | 效果一览

| Surface Remesh, Primitives & QA | DFA Multi-Part Joinery & STEP |
| :---: | :---: |
| <img src="docs/assets/surface_qa_comparison.png" width="460" alt="Surface QA Comparison" /> | <img src="docs/assets/dfa_assembly_qa.png" width="460" alt="DFA Multi-Part Assembly QA" /> |
| **Stage 0–7 Remesh + Deviation & Zebra QA**<br/>Crease-preserving denoising, GlobFit analytic primitives, symmetry enforcement, and deviation heatmap (`smart_speaker_dock`). | **Zero-Interference DFA Split & Joinery**<br/>Automatic topological splitting with `dowel_keyed` / `dovetail` / `rabbet_lip` / `screw_boss` connectors, sweep proof, and multi-solid STEP (`cantilever_stool`). |

| Factory Injection-Molding DFM | JIS/ISO A3 2D Engineering Drawings |
| :---: | :---: |
| <img src="docs/assets/factory_dfm_qa.png" width="460" alt="Factory Injection DFM QA" /> | <img src="docs/assets/jis_a3_drawing_preview.png" width="460" alt="JIS A3 Engineering Drawing Preview" /> |
| **Dual-Cone B-Side Draft & Swept Lip-Groove**<br/>Continuous spherical erosion internal cavity, cored anti-sink ribs, drafted volcano bosses, free-beam snap-fits & internal electronics packaging. | **Vector PDF / SVG / DXF Drawings + `DETAIL B (5:1)`**<br/>JIS Third-Angle / ISO First-Angle projection, hatched Section A-A wall callouts, CTQ clamping tonnage, and port Z-datum dimensioning. |

| High-Complexity Topologies (`v0.7.0`) | Organic & Class-A Surfaces (`v0.8.0`) |
| :---: | :---: |
| <img src="docs/assets/high_complexity_qa.png" width="460" alt="v0.7.0 High-Complexity Benchmark Showcase" /> | <img src="docs/assets/organic_v08_qa.png" width="460" alt="v0.8.0 Organic & Class-A Surface Showcase" /> |
| **Multi-Branch, Closed-Loop & High-Genus Cavities**<br/>Localized Collar-Disconnect cuts, DBG deadlock-free closed-loop joints, Genus≥1 inner shut-off lip-grooves + bridge draft, `prune_trapped_internal_cavities`, `2a-cyl` bores, and `denoise_parts_seam_locked`. | **SubD $G^2$ NURBS, Curved Seams, Gyroid TPMS & 2K TPE Grips**<br/>Catmull-Clark $G^2/G^1$ Bezier STEP (`0.00°` smooth edge jump), fading-ridge + `--micro-detail`, `--seam-mode curved_valley` saddle cuts, adaptive wall + connected Gyroid, and `--overmold-grip` (`TPE_65A` + blind studs). |

<div align="center">
<img src="docs/assets/real_world_stress_v09_qa.png" width="940" alt="v0.9.1 Real-World Nano Banana -> Tripo Stress Audit (8 Archetypes x 4 Tracks = 32/32 PASS)" /><br/>
<b>Real-World Nano Banana &rarr; Tripo Stress Audit (<code>v0.9.1</code>)</b> &mdash; 8 diverse AI archetypes (390k&ndash;502k tris) &times; 4 engineering tracks = <b>32/32 PASS</b>: global 3D curved organic seams (<code>seam_mode=&quot;auto&quot;</code>), high-undercut sculpted A-surface DFM preservation (<code>sdf_cached</code> + side sliders), <code>4.6k</code>-tri smooth STEP proxies &amp; <code>22k</code>/<code>16k</code> 2-light QA.
</div>

---

## Supported AI 3D Generators & Input Formats

| Generator / Source | Native Integration Highlights | Supported Engineering Deliverables |
| --- | --- | --- |
| **Tripo 3.5 Flagship** (`H3.5 v3.5-20261108`, `Texture v3.5 --delight`, `P2-20260801`) | Bundled `tripo-v35` cloud CLI (`generate`, `cloud-post`, `task`), `.task.json` SHA-256 ledger + `--auto-size` m→mm calibration, multi-part `Scene.graph` preservation, 1M–5M C++ pre-decimation, P2 quad recovery & 4-map + `COLOR_0` Cycles PBR baking | All 5 tracks (`GLB`/`BLEND`, `STL`/`3MF`/`.gcode.3mf`, `STEP`, `CadQuery`, Injection DFM + A3 2D drawings) |
| **Hunyuan3D / Meshy / Hyper3D Rodin / TRELLIS / TripoSR / Scans** | Direct ingestion of any `.glb`, `.gltf`, `.stl`, `.obj`, or `.3mf` mesh: watertight C++ `manifold3d` repair, canonical leveling, symmetry enforcement, crease-preserving denoising & GlobFit analytical surface fitting | Render PBR bake, 3D-print orientation/hollowing/Bambu slicing, DFA auto-splitting & STEP joinery, Injection DFM & 2D drawings |

---

## Key Capabilities & Five Delivery Tracks

**AI-3D-to-CAD** (`ai-3d-to-cad` / `tripo_prod`) turns raw AI-generated meshes (`.glb` / `.gltf` / `.3mf` / `.obj` / `.stl` — from **Tripo 3.5** or any general 3D generator) into verified engineering outputs across **five production tracks**:

1. **Render & Portfolio Grade (`.glb`, `.obj`, `.blend`)**
   - UV-seam welding, canonical leveling & origin centering, Nelder-Mead bilateral symmetry enforcement, scale-aware guided/bilateral normal denoising (`density_boost` + 2-hop/3-hop & chunked accumulation up to 5M faces), semantic part zoning, Smart UV unwrapping, Weighted Normals, and **Blender 5.3 Cycles Selected-to-Active 4-map PBR baking** (`BaseColor` with metallic isolation, `Roughness`, `Metallic`, `Normal`) **+ `COLOR_0` vertex-color baking** (`baked_from_vertex_colors`), with configurable Collapse render proxy (`--render-max-faces 150000`) and P2 quad recovery (`tris_convert_to_quads`).
2. **3D-Printing & Additive Manufacturing Grade (`.stl`, `.3mf`, `.gcode.3mf`)**
   - Multi-candidate build-plate orientation optimizer (`bambu_x1c`, `bambu_a1_mini`, `sla_resin`, `sls_nylon`) with exact `T_full` ground-trim alignment, **PCA `45°` / `58°` oblique tilt candidates** and Z-slenderness / 10-band thin-neck delamination guards (`audit_structural_printability`, `--wall-loops`), `open_bottom` continuous SDF hollowing, deduplicated paired drain+vent hole punching (`punch_paired_drain_and_vent_holes`), 4-slot `tolerance_coupon.stl`, hardware-material compatibility guards (`PAHT_CF`, `PPS_CF`, `@BBL A1M` native filaments), and headless **Bambu Studio CLI offline slicing**.
3. **DFA Multi-Part Mechanical Assembly Grade (`parts/*.stl`, `assembly_assembled.glb`, `assembly_exploded.glb`, `assembly_cad.step`, `assembly_qa.png`)**
   - Supports both **Tripo H3.5 native multi-part GLBs (`--strategy native_parts`)** and single-mesh topological/build-volume decomposition (`functional`, `build_volume`).
   - Synthesizes zero-interference `manifold3d` solid joints (**`dowel_keyed`**, **`dovetail`**, **`rabbet_lip`**, **`screw_boss`**) with air-gap bridging (`seam_gap_mm`), **`0.85 mm` thin-wall blind-floor cosmetic pierce guard** (clamping depth or falling back to `flush_seam`), insertion-sweep collision proofs, shared-topology OpenCascade `TopoDS_Solid` STEP export, JSON BOM, and Markdown assembly guide.
4. **3-Tier Reverse CAD / B-Rep Grade (`.step`, `.py` via OpenCascade `OCP` & `CadQuery`)**
   - Automatic geometric routing across **Tier A** `Geom_SurfaceOfRevolution` (`BRepPrimAPI_MakeRevol`), **Tier B** GlobFit analytical `Plane`/`Cylinder`/`Cone`/`Sphere` + unified B-Rep faces, and **Tier C** `Geom_BezierSurface` PN-Quad bicubic Coons closed `TopoDS_Solid`, validated with `BRepCheck_Analyzer` and bounded Chamfer surface audit.
5. **Factory Injection-Molding DFM & JIS/ISO 2D Drawings (`factory-dfm`)**
   - End-to-end thermoplastic enclosure engineering across `ABS`, `PC_ABS`, `PC`, `PP`, and `PA66_GF30`:
     - **Dual-Cone B-Side Draft & Clamping Tonnage**: 2-plate ray-cast classification, spatial + directional `side_slider` vs `angled_lifter` clustering, automatic orthogonal pull-axis scoring & clamping tonnage (`projected_area × cavity_pressure × 1.20`), circular-cone A-surface draft (`>= 2°`), and continuous spherical Minkowski erosion (`DraftEnvelopeGrid.erode_solid_manifold`) for smooth B-side core cavities.
     - **Injection DFM Features**: single-pass smoothed `SDFVolumeCache`, cored anti-sink ribs with cruciform intersection relief, `1.6°`-drafted volcano screw bosses, and free-cantilever snap-fit beams with flexible back-relief pockets & 3D port keepout checks.
     - **Electronics Packaging Sync**: JSON `PackagingSpec` (`pcb`, `battery_cyl`, `battery_pouch`, `speaker`) + auto layout, orthogonal XY PCB basis preservation (`_component_basis`), and **automatic `transform_packaging_spec()` sync when `pull_axis != ±Z`**.
     - **Non-Convex Parting & 3D Swept Lip-Groove (`止口`)**: Regularized Shepard IDW parting surface for L/U non-convex shells + anti-self-intersection swept lip-and-groove + `v_groove` / `u_groove` / `step_offset` reveal grooves.
     - **JIS / ISO A3 Drawings**: Vector **PDF + SVG + R2010 DXF + PNG** supporting JIS/ASME Third-Angle (default) and ISO First-Angle projections, `OCCT HLRBRep_Algo` curves (`ocp_hlr`), hatched Section A-A, `DETAIL B (5:1)` parting lip zoom, pitch/port datums, and executable CadQuery parametric scripts.

---

## Tripo 3.5 Full-Stack Support

- **Models & Recipes (`tripo_v35.py` + `tripo_v35_adapter.py`)**: Native presets & validation for **H3.5 (`v3.5-20261108`)** standard/detailed/parts, **Texture v3.5 (`v3.5-20260815`)** with `--delight`, and **Tripo P2 (`P2-20260801`)** quad topology (blocks retired `v2.5` models and invalid param combinations pre-flight).
- **Ledger Provenance & Scaling**: Discovers `--tripo-task-json` ledgers with strict SHA-256 & path disambiguation, checks 7-day `files_expire_at`, auto-scales `auto_size` meters to mm, preserves glTF/3MF `Scene.graph` transforms, and writes `.task.json` sidecars on downloaded `cloud-post` assets.
- **Native Multi-Part & 1M–5M Dense Mesh Defenses**: Pre-decimates ultra-dense meshes (`>650k`) to `600k` via C++ `manifold3d` before slow topological repair (`working_faces=0`, override with `--working-faces -1`), locks 2-hop bilateral filtering above `320k` faces with chunked normal accumulation, uses vectorized signed volume + `25k`/`40k` bounded proximity proxies (eliminating multi-minute pure-Python R-tree stalls when `embree` is unavailable), and runs exact C++ boolean unions on overlapping H3.5 sub-parts without voxel blurring.
- **Complete Headless Cloud Bridge + Offline Clay Preview**: Built-in `generate`, `cloud-post` (`segment`, `complete`, `decimate`, `texture`, `convert`), `task` (`status`, `wait`, `download`), `--dry-run`, `--then` chaining (`diagnose | preview | optimize | print-opt | assemble | factory-dfm`) with parameter forwarding, strict `KEY_REDACT_RE` redaction, and `preview` Blender 5.3 Workbench Clay+Cavity 4-view contact sheets (supporting `.3mf` scene graphs).

---

## Installation & Environment Setup

### 1. Python Package

Python **3.11 – 3.13** is required:

```bash
git clone https://github.com/SuijiFan/ai-3d-to-cad.git
cd ai-3d-to-cad
pip install -e .
```

This installs three console entrypoints (and exposes `import tripo_prod`):
- `ai-3d-to-cad` (`tripo_prod.cli:main`, primary CLI)
- `tripo-prod` (`tripo_prod.cli:main`, backward-compatible alias)
- `tripo-v35` (`tripo_prod.tripo_v35:main`, standalone zero-dependency Tripo v3 CLI)

### 2. Optional External Backends & Environment Variables

Blender and Bambu Studio are auto-discovered across standard Windows, macOS, and Linux install locations and `PATH`. Override paths or pass credentials explicitly via environment variables when needed:

| Environment Variable | Purpose | Default / Behavior |
| --- | --- | --- |
| `TRIPO_API_KEY` | Tripo OpenAPI v3 credential (`tsk_*`) | Read in memory only when running cloud `generate`/`cloud-post`/`task`; never printed or written unredacted |
| `TRIPO_API_BASE` | Override Tripo API endpoint | `https://openapi.tripo3d.ai/v3` |
| `TRIPO_V35_CLI` | Override path to `tripo_v35.py` | Bundled `tripo_prod/tripo_v35.py` |
| `TRIPO_BLENDER_EXE` / `BLENDER_EXE` | Path to `blender` executable (4.2–5.3+) | Auto-detected across OS install dirs & `PATH` |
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

### Available Presets (`--preset`)
`auto`, `hard-surface`, `hybrid`, `organic`, `print-ready`, `cad-ready`, `tripo-h35`, `tripo-h35-parts`, `tripo-p2-quad`.

### Common Workflows (`ai-3d-to-cad` / `tripo-prod`)

```bash
# 0. Headless Tripo 3.5 generation / cloud post-processing / task polling (preview or chain downstream)
ai-3d-to-cad generate --mode multiview --front front.png --back back.png --recipe portfolio --dry-run
ai-3d-to-cad generate --mode image --image lamp.png --recipe parts --task-json lamp.task.json -o lamp_h35.glb --then assemble --then-printer bambu_x1c
ai-3d-to-cad cloud-post convert --task-id <TASK_ID> --format 3MF --flatten-bottom --pivot-to-center-bottom -o print_ready.3mf --then preview
ai-3d-to-cad task download <TASK_ID> -o downloaded.glb --then optimize --then-preset tripo-h35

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
ai-3d-to-cad factory-dfm grip_housing.glb -o out/factory --material PC_ABS --wall-mm 2.4 --pull-axis z --parting-mode nonplanar --overmold-grip --overmold-material TPE_65A --overmold-depth-mm 0.9

# 7. Run built-in benchmark suites
ai-3d-to-cad benchmark --suite synthetic
ai-3d-to-cad benchmark --suite assembly
ai-3d-to-cad benchmark --suite factory
ai-3d-to-cad benchmark --suite high-complexity
ai-3d-to-cad benchmark --suite organic
ai-3d-to-cad benchmark --suite real-stress --input-dir path/to/tripo_inputs
```

### Python API Example

```python
from tripo_prod import get_preset_config, optimize_tripo_model

cfg = get_preset_config("tripo-h35", target_height_mm=160.0, exports=("glb", "stl", "step"))
result = optimize_tripo_model("model.glb", out_dir="out/api_run", config=cfg, preset="tripo-h35")
print(result.files, result.report["stage5_engineering"]["watertight"])
```

---

## Verified Benchmark Results

### 1. Factory DFM & Injection-Molding Suite (`benchmarks/factory_dfm_suite.py`)

All 4 scenarios verified cleanly (`all_watertight=True`, `all_single_component=True`, `max_collision_mm3=0.0`, `packaging_collision_free=True`, `lip_groove_applied=True` **4/4**, valid STEP, and JIS Third-Angle A3 PDF/SVG/DXF drawings with `DETAIL B` for Upper & Lower housings):

| Scenario | Material / Wall / Clamp | Draft (Pre → Post A-Surf / B-Side Zero-Draft U/L) | Packaging, Lip-Groove & Injection DFM | Parting / Parametric Tier | STEP & 2D Deliverables |
| --- | --- | --- | --- | --- | --- |
| `smart_speaker_enclosure` | `PC_ABS` / `2.20 mm` / **`47.87 TON`** | `67.6%` → **`2.1% / 1.2%`** A-surf (`B-side 5.2% / 17.5%`; `18` merged sliders) | `2` internals (`0.0 mm³` col), `4` standoffs, `2` ports, **Lip-Groove=ON** (`323 mm³` tongue), `26` ribs (`20` coring nodes), `4×` M2.5 volcano bosses, `4×` free-beam snaps (`1.87%`, `SF=1.18`) | `silhouette` (`z=47.58 mm`, `ΔZ=1.46 mm`), `v_groove` / `hybrid_organic_parametric_dfm` | `3` STEP solids (`valid=True`), `2×` JIS A3 (`PDF/SVG/DXF/PNG` + `DETAIL B`) |
| `organic_handheld_controller` | `ABS` / `2.20 mm` / **`34.75 TON`** | `1.0%` → **`1.8% / 1.1%`** A-surf (`B-side 32.8% / 24.9%`; `16` sliders/lifters) | `2` internals (`0.0 mm³` col), `4` standoffs, `2` ports, **Lip-Groove=ON** (`277 mm³` tongue), `18` ribs (`20` coring nodes), `4×` M2.5 bosses, free-beam snap (`2.125%`, `SF=1.18`) | `silhouette` (`ΔZ=12.13 mm`), `v_groove` / `hybrid_organic_parametric_dfm` | `3` STEP solids (`valid=True`), `2×` JIS A3 (`PDF/SVG/DXF/PNG` + `DETAIL B`) |
| `ergonomic_vessel_injection` | `PP` / `2.50 mm` / **`54.08 TON`** | `11.6%` → `28.8% / 1.5%` A-surf (`enforce_draft=False`, B-side `15.7% / 3.1%`) | Hollow closed PP halves (`has_hollow_cavity=True`), **Lip-Groove=ON** (`557 mm³` tongue), `0` collisions | `planar` (`z=69.12 mm`), `step_offset` / **`native_analytical_revolved`** | **`2` analytical STEP solids** (`valid=True`), `2×` JIS A3 (`ocp_hlr` vector curves + `DETAIL B`) |
| Sculpted organic Tripo reference | `ABS` / `2.20 mm` / **`67.98 TON`** | `1.7%` (UC `23.2%`) → **`1.8% / 2.4%`** A-surf (`B-side 6.6% / 8.0%`; `50` merged sliders) | Hollow shell (`has_hollow_cavity=True`), **Lip-Groove=ON** (`groove_cut=35.7 mm³`), `28` ribs (`25` coring nodes) | `silhouette` (`ΔZ=30.85 mm`), `v_groove` / `hybrid_organic_parametric_dfm` | `1` STEP solid + shell (`valid=True`), `2×` JIS A3 (`PDF/SVG/DXF/PNG` + `DETAIL B`) |

### 2. 3D Printing & Multi-Part Assembly Suite (`benchmarks/production_assembly_suite.py`)

Verified end-to-end with headless **Bambu Studio CLI** G-code slicing (`outside_bed=False`) and OpenCascade `BRepCheck_Analyzer`:

| Scenario | Parts / Split Type | Connector Type | Collision / Sweep | Multi-Body STEP Solids | Real Bambu X1C `.gcode.3mf` |
| --- | --- | --- | --- | --- | --- |
| `smart_speaker_dock` | `2` (cover shoulder) | `screw_boss` (`2×` M3 + D-pin) | `0.0 mm³` / `PASS` | `2` solids (valid) | `1` plate, `14.68 MB`, `442` layers, `253.98 g`, `~6.1 h`, `outside_bed=False` |
| `ergonomic_vessel` (`3 mm` shell) | `2` (neck transition) | `rabbet_lip` (`2.5 mm` stepped) | `0.0 mm³` / `PASS` | `2` solids (valid) | `1` plate, `34.92 MB`, `615` layers, `157.78 g`, `~4.2 h`, `outside_bed=False` |
| `cantilever_stool` (`0.55×` X1C) | `5` (seat + 4 legs) | `4× dowel_keyed` (D-tenon) | `0.0 mm³` / `PASS` | `5` solids (full-scale, valid) | `2` plates, `39.35 MB`, `109` layers, `347.64 g`, `~12.4 h`, `outside_bed=False` |
| `200 mm` hollow Tripo sculpture | `1` (auto-oriented `-33.2%` support) | Single hollow (`3.07 mm` wall) | `—` | `—` | `1` plate, `86.57 MB`, `993` layers, `171.76 g`, `~7.3 h`, `outside_bed=False` |
| `260 mm` 500k-face Tripo chair | `4` (functional + build-volume split) | `3× dowel_keyed` | `6.4e-14 mm³` / `PASS` | `3` solids + `1` shell (valid) | `3` plates, `146.86 MB`, `1,189` layers, `1,008.34 g`, `~35.7 h`, `outside_bed=False` |

### 3. High-Complexity 3D Product Suite (`benchmarks/high_complexity_suite.py`, v0.7.0)

Evaluates multi-branch, closed-loop, high-genus, bridged, trapped-cavity, and multi-bore assemblies (`ai-3d-to-cad benchmark --suite high-complexity`):

| Scenario | Topological / Structural Focus | Verified Benchmark Result (`high_complexity_summary.json`) |
| --- | --- | --- |
| `quad_arm_drone_frame` | Localized Collar-Disconnect branch cuts (`split_solid_localized`) | `3` parts (`6` localized candidates detected), `collision_free=True`, `all_sweeps_pass=True`, `deadlock_free=True`, `step_valid=True` |
| `closed_loop_portal_gantry` | Closed-loop secondary contacts & Directional Blocking Graph (`plan_assembly_sequence`) | `4` parts, `4` joints, `deadlock_free=True`, `3` assembly waves (`order=[0, 1, 2, 3]`), `step_valid=True` |
| `bridged_kettle_housing` | Multi-layer arch draft + Genus≥1 inner shut-off lip & reveal grooves | `genus=1`, `multi_bridge_preserved=True`, `inner_shutoff_loops_applied=1`, `reveal_inner_loops=1`, `post_lip_overlap_mm3=0.0` |
| `dual_chamber_acoustic_horn` | Sealed internal resin/powder trap detection (`prune_trapped_internal_cavities`) | `1` trapped chamber sealed (`15,487.01 mm³` pruned), `0` residual traps, `watertight=True`, `21.23%` drained shell savings |
| `multi_bore_actuator_manifold` | Step `2a-cyl` bore recovery, `parallel_cyl_axis_snaps` & `denoise_parts_seam_locked` | `2` analytical cylinder patches, `1` parallel axis snap, `181` seam-locked vertices, `step_valid=True` |

### 4. Organic & Class-A Surface Suite (`benchmarks/organic_surface_suite.py`, v0.8.0)

Evaluates Class-A SubD NURBS continuity, fading-ridge + micro-detail fairing, curved concave-valley saddle cuts, adaptive variable wall + connected Gyroid TPMS hollowing, and 2K soft-touch TPE overmolding (`ai-3d-to-cad benchmark --suite organic`):

| Scenario | Organic / Class-A Focus | Verified Benchmark Result (`organic_surface_summary.json`) |
| --- | --- | --- |
| `class_a_subd_nurbs_torus` | Catmull-Clark $G^2/G^1$ SubD Bezier STEP (`_compute_catmull_clark_subd_bezier_nets`) | `100.0%` regular $G^2$ quads, smooth cross-edge normal jump **`0.291° → 0.00°`**, `max_c0_gap_mm=0.0`, **`828`** BSpline STEP faces (`step_valid=True`, `g2_catmull_clark_subd`) |
| `fading_ridge_micro_handle` | Anisotropic fading-ridge lock + dual-band micro-detail re-injection | **`28`** fading-ridge protected vertices, `micro_detail_strength=0.65`, `mean_vertex_disp_mm=0.4333`, **`24.92%`** NNI noise reduction |
| `curved_valley_sculpture` | Harmonic 3D curved concave-valley saddle cut (`--seam-mode curved_valley`) | **`2`** parts, `dowel_keyed` pin joint, `collision_free=True`, `max_collision_mm3=9.32e-18`, `step_valid=True` |
| `adaptive_gyroid_vessel` | Medial-radius variable wall + connected Gyroid TPMS + open drainage plenums | Wall **`1.872–3.77 mm`** adaptive range, **`1`** connected solid component, **`64.2%`** volume saved, `watertight=True` |
| `overmold_2k_ergo_grip` | 2K soft-touch `TPE_65A` elastomer grip synthesis (`synthesize_2k_overmold_grip`) | **`2`** recessed TPE pads (`4.94 g`), **`6`** blind interlock pins, `max_tpe_collision_mm3=0.0`, `all_watertight=True`, **`4`** STEP solids |

### 5. Real-World Nano Banana → Tripo Stress Audit Suite (`benchmarks/real_world_stress_suite.py`, v0.9.1)

Generated 8 contrasting studio product concepts via Nano Banana (`390k–502k` raw Tripo triangles across hard-surface tools, cantilevered fixtures, asymmetric/organic forms, twin-column kiosks, and multi-island figures) and stressed all 4 downstream tracks (`ai-3d-to-cad benchmark --suite real-stress`), achieving **`32/32` PASS (`8/8` Track A closed STEP, `8/8` Track C valid STEP with `deadlock_free=True` across all 7 non-cyclic archetypes, `8/8` Track D valid STEP)**:

| Model Archetype (Raw Faces) | Track A (`optimize` + STEP) | Track B (`print-opt` / Gyroid / Bambu) | Track C (`assemble` + DFA + STEP) | Track D (`factory-dfm` + STEP + 2D) | Key `v0.9.0 → v0.9.1` Upgrade / Fix |
| --- | --- | --- | --- | --- | --- |
| `01_cordless_ergo_drill` (`496k`) | `52.5s`, `hybrid`, `sym=True`, `pn_quad_nurbs`, `closed=True` | `19.3s`, `wt=True`, **`-78.29%`** vol saved | `70.1s`, `5` parts (planar + `4× D-pin`), **`fit=True`**, `col=6.0e-15`, `5` STEP (`OK`) | `264.9s`, **sliders `68→3`**, `28` ribs, `2K TPE=True`, `6` STEP (`step=OK`) | Hybrid sharp-crease planar guard keeps crisp mechanical cuts; `4.6k`-tri STEP |
| `02_cantilever_gooseneck_lamp` (`483k`) | `57.4s`, `hybrid`, `sym=True`, `pn_quad_nurbs`, `closed=True` | **`10.5s`** (`217.0s→`), **`gyroid=True`**, **`-41.97%`**, `wt=True` | `45.4s`, `5` parts, `fit=True`, `dl=True`, `col=0.0`, `5` STEP (`OK`) | `68.6s`, **`sdf_cached` A-surf intact**, sliders=`11`, `28` ribs, `3` boss, `2` STEP | Preserves cantilevered bridge & organic silhouette (`organic_slider_mold_a_surface_preserved`) |
| `03_class_a_aroma_diffuser` (`390k`) | `51.0s`, `organic`, **`sym=False`**, `NNI -11.0%`, `closed=True` | **`64.8s`** (`431.7s→`), **`gyroid=True`**, `-37.26%`, **Bambu X1C OK** | `13.4s`, `2` parts (curved saddle + `D-pin`), `fit=True`, `dl=True`, `col=2.3e-14`, `2` STEP | `178.6s`, **`sdf_cached` A-surf intact**, sliders=`8`, `28` ribs, `2K TPE=True`, `6` STEP | Global 3D curved clamshell seam + Class-A S-ridge preserved intact |
| `04_real_shared_helmet` (`501k`) | `72.1s`, `organic`, `sym=True`, `pn_quad_nurbs`, `closed=True` | `19.3s`, `wt=True`, **`-88.32%`** vol saved | `36.8s`, `6` parts (**visor-arch seams + `5× D-pin`**), **`fit=True`**, **`dl=True`**, `6` STEP | `169.9s`, sliders=`7`, `28` ribs, `4` boss, **`2` STEP (`step=OK`)** | Vertical-ruled visor-arch dome cuts (`dw/dZ=0`, `dl=True`) + `4.6k` smooth STEP |
| `05_real_docking_station` (`502k`) | `138.1s`, `hybrid`, `79.7%` analyt, **`closed=True`**\* | `18.2s`, `wt=True`, **`-79.59%`** vol saved | **`13.2s`**, `5` parts, `fit=True`, **`dl=True`**, `col=0.0`, `5` STEP (`OK`) | `204.6s`, **Twin Cols Intact**, sliders=`9`, `28` ribs, **`4` STEP (`step=OK`)** | Multi-column structural preservation + deferred-tree planar DFA (`48×` faster) |
| `06_real_jade_frog` (`495k`) | `83.7s`, `organic`, `sym=True`, `pn_quad_nurbs`, `closed=True` | **`25.4s`** (**`>644s` hang→**), **`gyroid=True`**, **`-62.86%`** | `5.4s`, `1` part, `fit=True`, `dl=True`, `col=0.0`, `1` STEP (`OK`) | **`127.9s`**, **`sdf_cached` sculpted A-surf**, sliders=`15`, `multi_bridge=True`, `2` STEP | High-undercut (`22.2%`) frog eyes/limbs preserved intact (`no 2.5D column block`) + `22k` QA |
| `07_real_floating_baby` (`491k`) | `94.2s`, `hybrid`, **`sym=False`**, `closed=True`\* | `10.9s`, **`2` comps intact**, `wt=True`, `-39.94%` | `30.2s`, `3` parts (curved seams), `fit=True`, `dl=True`, `col=0.0`, `3` STEP (`OK`) | `50.2s`, sliders=`2`, `14` ribs, `1` boss, `col=0.0`, `2` STEP (`step=OK`) | Preserved 2 sculpted islands, smooth curved splits & multi-shell closed STEP |
| `08_real_cat_tumbler` (`501k`) | `76.3s`, `organic`, `sym=True`, **`surface_of_revolution`**, `closed=True` | `163.4s`, **`gyroid=True`**, **`-68.10%`**, **Bambu X1C OK** | `7.3s`, `2` parts (**3D wave seam + sloped `D-pin`**), `fit=True`, `dl=True`, **`col=0.0`**, `2` STEP | `152.7s`, sliders=`1`, `28` ribs, `2K TPE=True`, `6` STEP (`step=OK`) | Sloped curved-seam pin clearance (`0.0 mm³` col) + revolved STEP + Gyroid Bambu slice |

*\*Under `< 85%` analytical surface coverage, `05_real_docking_station` (`79.73%`) and `07_real_floating_baby` (`26.73%`) close into multi-shell B-Rep solids via the bounded `analytical_hybrid` fallback; `≥ 85%` analytical CAD assemblies retain native exact analytic `plane`/`cylinder` surfaces.*

### 6. Core Geometry & CAD Benchmarks

- **Synthetic CAD (`benchmarks/synthetic_suite.py`)**: `smart_speaker_dock` (`-80.5%` NNI, `98.3%` analytical area, GT Chamfer `2.15 → 1.63 mm`), `ergonomic_vessel` (`surface_of_revolution` closed solid in **3 faces / `9.2 KB`**, `3.01 mm` wall, `H=159.09 mm`), `cantilever_stool` (`standing_stable=True`, GT Chamfer `7.93 → 4.83 mm`).
- **500k Tripo Production GLBs**: chair (`502,052` full faces, NNI `3.59° → 2.58°`, `pn_quad_nurbs` closed solid **`1,607` BSplines / `7.2 MB`**), sculpture (`494,340` full faces, NNI `6.01° → 4.91°`, **`3.07 mm`** SDF wall, `71.4%` material saved).

---

## Honest Engineering Boundaries (v0.9.1)

- **No Moldflow thermal/flow or structural FEA**: Gate positioning, weld-line thermal strength, cooling channels, shrinkage warpage, and fatigue life still require dedicated Moldflow/Moldex3D and FEA verification before steel mold cutting.
- **Single-enclosure assumption for `factory-dfm`**: While `assemble` handles multi-part H3.5 GLBs (including seam-locked co-denoising, localized Collar-Disconnect branch splits, 3D curved concave-valley / global organic seams, closed-loop contacts, and DBG wave sequencing), `factory-dfm` splits one unified outer housing (including `genus >= 1` inner shut-off loops, multi-layer macro bridges, and optional 2K TPE/TPU/TPV overmolding grip pads) into Upper/Lower mold halves (+ elastomer overmold bodies); multi-part molded assemblies require running `factory-dfm` per molded part.
- **Deep undercuts & observed real-world edge caveats**: For deep high-undercut organic sculptures (`undercut_pct >= 14%`, `< 40%` analytical area, `> 3 mm` straight-pull distortion — such as `02`, `03`, `06`), `factory-dfm` now preserves the exact sculpted A-surface (`organic_slider_mold_a_surface_preserved`) and shells via `SDFVolumeCache` while outputting clustered `side_slider` / `angled_lifter` vectors for multi-action tooling sign-off. In the 8-model real-world audit, `01_cordless_ergo_drill` Track C reports `deadlock_free=False` on its tight closed genus-1 D-handle loop, and oversized assemblies (`01`, `02`, `04`, `05`) require Track C splitting to fit within the `180 mm` Bambu A1 mini bed.
- **Offline verification vs live Tripo API**: All 65 offline unit tests run locally (including real Blender 5.3 Cycles/Workbench & Bambu Studio X1C / `@BBL A1M` slicing); `generate`, `cloud-post`, and `task` endpoints are regression-tested offline via `--dry-run` / mocks without spending live API credits. Physical T1 shots remain mandatory prior to mass production.

---

## Unit Tests

```bash
python -u tests/test_tripo_v35_cli.py
python -u tests/test_tripo_v35_adaptation.py
python -u tests/test_pipeline_stages.py
python -u tests/test_print_and_assembly.py
python -u tests/test_factory_dfm.py
python -u tests/test_high_complexity_v07.py
python -u tests/test_organic_v08.py
python -u tests/test_real_stress_v09.py
```

Covers **65/65 passing offline tests** (`7 + 14 + 9 + 6 + 9 + 6 + 6 + 8`): Tripo v3 CLI guardrails & secret redaction, Tripo 3.5 `.task.json` SHA-256 discovery & expiry, `auto_size` m→mm scaling, C++ multi-part union & air-gap bridging pins, localized Collar-Disconnect & global 3D curved organic saddle/visor-arch seams (`--seam-mode auto`), closed-loop 4-part DBG sequence verification, `genus >= 1` inner shut-off lip-grooves, high-undercut sculpted A-surface preservation (`organic_slider_mold_a_surface_preserved`), `prune_trapped_internal_cavities`, C++ VTK stencil solid voxelization (`vtk_voxelize_solid`), multi-body DFM & `4.6k`-tri multi-resolution OCCT STEP fallback preservation, P95 tail asymmetry guards, localized functional Z-cuts protecting overhanging shades, span-reducing bed splits with deferred collision trees, macro genus filtering & tall-tool lateral bed orientation, medial-radius adaptive variable wall & connected Gyroid TPMS lattice, 2K TPE/TPU/TPV overmolding grips with blind interlocks, Step `2a-cyl` cylindrical bore extraction, Catmull-Clark $G^2/G^1$ SubD Bezier STEP continuity & seam-locked/fading-ridge + dual-band micro-detail denoising, Blender 5.3 4-map PBR + `COLOR_0` vertex-color Cycles baking, `.3mf` Workbench 4-view preview, `25k`/`40k` bounded proximity speedups, exact `T_full` print orientation + `45°`/`58°` slender-neck Z-fracture guards, `@BBL A1M` slicing & hardware-material compatibility blocking, thin-wall blind-joint pierce protection, XY PCB basis preservation, and non-Z `pull_axis` `PackagingSpec` sync.

---

## License

Released under the [MIT License](LICENSE). See [CONTRIBUTING.md](CONTRIBUTING.md) and [CHANGELOG.md](CHANGELOG.md) for development rules and release history.
