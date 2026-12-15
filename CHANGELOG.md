# Changelog | 更新日志

[English](README.md) | [简体中文](README_CN.md)

All notable releases of **AI-3D-to-CAD (`ai-3d-to-cad` / `tripo-prod`)** are documented below in both English and Chinese.

---

## v0.6.2 (2026-12-16) — Mechanical Strength, Coordinate Sync & Performance Hardening

### English
- **Open-Source Release Preparation & Portability**:
  - Bundled `tripo_prod/tripo_v35.py` directly inside the package (`tripo-v35` console script) and replaced hardcoded local paths with cross-platform auto-discovery (`resolve_default_blender_exe`, `resolve_default_bambu_exe`, `resolve_default_bbl_profile_dir`, `resolve_default_tripo_v35_cli`) plus env overrides (`TRIPO_BLENDER_EXE`, `TRIPO_BAMBU_EXE`, `TRIPO_BBL_PROFILE_DIR`, `TRIPO_V35_CLI`).
  - Added bilingual English & Simplified Chinese open-source documentation (`README.md`, `README_CN.md`, `CHANGELOG.md`, `CONTRIBUTING.md`), MIT `LICENSE`, `.gitignore`, and synthetic `docs/assets/*.png` showcase visuals.
- **3D Printing & Structural Mechanics (`print_profiles.py`, `print_optimizer.py`, `engineering.py`)**:
  - Fixed `optimize_print_orientation()` `T_full` 4x4 transform bug where `dz_seat` ground micro-trim translation was omitted (`< 1e-4 mm` box bound accuracy).
  - Added PCA `45°` / `58°` oblique tilt candidates, Z-slenderness & 10-band interior neck fracture penalties, `audit_structural_printability()`, and `--wall-loops` (auto-boosting wall loops to `>= 4` on thin Z necks; e.g. a `4.4 mm` slender wand tilts horizontal to `Z = 24.04 mm`, `slenderness_z = 1.006`, cutting support volume proxy by **`75.4%`**).
  - Added `PAHT_CF` & `PPS_CF` material profiles, `bambu_a1_mini` native `@BBL A1M` filament mapping (`resolve_filament_json_for_printer`), and pre-slice hardware-material checks (`check_hardware_material_compatibility`) blocking incompatible builds (`bambu_a1_mini + ABS`, `bambu_x1c + PPS_CF`) while slicing `bambu_a1_mini + PLA` cleanly.
  - Deduplicated drain/vent hole punching via `punch_paired_drain_and_vent_holes()` across `condition_for_manufacturing()` and `optimize_for_3d_printing()`.
- **Thin-Wall DFA Assembly Guard (`assembly.py`)**:
  - Enforced `MIN_BLIND_WALL_MM = 0.85` in `synthesize_joint()`, clamping blind pockets (`rabbet_lip`, `dovetail`, `screw_boss`, `dowel_keyed`) below `local_p_depth - z_tol - 0.85` and falling back cleanly to `flush_seam` to avoid piercing cosmetic exterior skins.
- **Dense Mesh Speed & Bounded Proximity (`diagnostics.py`, `alignment.py`, `visual_qa.py`, `cad_exporter.py`)**:
  - Added vectorized `_fast_signed_volume`, `build_distance_proxy`, and `bounded_closest_distances` (`25k` proxy when `embree` is absent), skipped multi-million-face adjacency scans above threshold, and bounded alignment symmetry checks (`3,000` queries against `40k` sampled `cKDTree`).
- **Packaging Orientation & Non-Z Pull-Axis Sync (`packaging.py`, `factory_pipeline.py`)**:
  - Fixed 90° XY rotation bug in `_component_basis()` when `axis=[0,0,1]` (preserving PCB length/width axes) and added `transform_packaging_spec(spec, T)` synced with `T_world_to_mold` when `pull_axis != ±Z`.
- **Vertex-Color Cycles Baking, `.3mf` Preview & CLI Completeness (`exporters.py`, `blender_backend.py`, `cli.py`, `tripo_v35_adapter.py`)**:
  - Auto-linked `ShaderNodeAttribute -> Principled BSDF.Base Color` when baking `COLOR_0` vertex-color GLBs (`baked_from_vertex_colors`); upgraded `run_blender_workbench_4views` to load `.3mf` scene graphs via `load_tripo_scene`.
  - Added `tripo-prod task <status|wait|download>`, `--then preview` and parameter forwarding (`--then-out`, `--then-preset`, `--then-target-height-mm`, `--then-printer`, `--then-material`), plus `.task.json` sidecar generation in `run_tripo_v35_post`.
- **Tests**: Expanded offline verified test suite to **45/45 PASS** across all 5 suites (`7 + 14 + 9 + 6 + 9`).

### 中文
- **开源发布与跨平台便携化加固**：
  - 将无依赖云端桥接脚本内置为 `tripo_prod/tripo_v35.py`（注册 `tripo-v35` 命令），并用跨平台路径自动探测（`resolve_default_blender_exe`、`resolve_default_bambu_exe`、`resolve_default_bbl_profile_dir`、`resolve_default_tripo_v35_cli`）与环境变量覆盖取代本机硬编码路径。
  - 补全中英双语开源文档（`README.md`、`README_CN.md`、`CHANGELOG.md`、`CONTRIBUTING.md`）、MIT `LICENSE`、`.gitignore` 与脱敏合成演示图 `docs/assets/*.png`。
- **3D 打印摆盘精度、细颈防断裂与硬件-材料兼容拦截（`print_profiles.py`, `print_optimizer.py`, `engineering.py`）**：
  - 修复 `optimize_print_orientation()` 返回矩阵 `T_full` 漏计底面微削量 `dz_seat` 的偏差（`< 1e-4 mm`）。
  - 新增 PCA `45°` / `58°` 斜向候选、Z 长细比/10 段内部细颈惩罚、`audit_structural_printability()` 与 `--wall-loops`（细颈自动增厚封闭壁圈数 ≥ 4；`4.4 mm` 细颈件自动横放至 `Z=24.04 mm`，长细比 `1.006`，支撑体积代理降 **`75.4%`**）。
  - 新增 `PAHT_CF` / `PPS_CF`、A1 mini 原生 `@BBL A1M` 耗材匹配及 `check_hardware_material_compatibility()` 切片前硬件兼容拦截；`punch_paired_drain_and_vent_holes()` 消除抽壳与打印联动时的排液孔重复打孔。
- **DFA 薄壁盲孔防刺穿护栏（`assembly.py`）**：
  - `synthesize_joint()` 新增 `0.85 mm` 最小残余壁厚护栏，严格钳制凹槽深度并在超薄壁上自动退让为 `flush_seam`，杜绝穿透装饰外观面。
- **超密网格 O(F) 加速与有界代理（`diagnostics.py`, `alignment.py`, `visual_qa.py`, `cad_exporter.py`）**：
  - 引入向量化有向体积 `_fast_signed_volume` 与共享 `25k` 面有界距离代理，避免千万面 R-tree 长时间阻塞。
- **PCB 方位修复与非 Z 轴开模坐标联动（`packaging.py`, `factory_pipeline.py`）**：
  - 修复 `axis=[0,0,1]` 时长宽正交基偏转 90° 的缺陷，并在非 Z 轴开模旋转时同步通过 `transform_packaging_spec()` 转换显式 `PackagingSpec`。
- **`COLOR_0` 顶点色烘焙、`.3mf` 四视图与 CLI 补完**：
  - 补齐无纹理顶点色 GLB 的 Cycles `BaseColor` 重烘焙、`.3mf` 多节点白模 4 视图预览、`tripo-prod task <status|wait|download>` 独立子命令、`--then` 参数透传与 `cloud-post` `.task.json` Sidecar 落盘。
- **回归测试**：5 个测试套件总计 **`45/45` 全部离线实测通过**。

---

## v0.6.1 (2026-12-12) — Tripo 3.5 Cloud Post-Processing, 4-Map Cycles PBR Bake & Air-Gap Bridging

- Added `cloud-post` (`segment|complete|decimate|texture|convert`), `task`, and offline Blender 5.3 `BLENDER_WORKBENCH` 4-view `preview` contact sheet.
- Added strict SHA-256 `.task.json` matching (`discover_task_json`), `quad` recipe isolation (`P2-20260801`), and regex API key redaction (`KEY_REDACT_RE`).
- Replaced overlapping multi-part voxel union fallback with exact C++ `manifold3d` boolean union, added `seam_gap_mm` bridging pin extension in `assembly.py`, and implemented full 4-map (`BaseColor`, `Roughness`, `Metallic`, `Normal`) Cycles PBR baking with `render_max_faces` Collapse proxy decimation (**`39/39` tests**).
- 补齐 `cloud-post` / `task` 与 Blender 5.3 Workbench 4 视图 `preview`、SHA-256 账本校验与密钥脱敏、多部件精确 `manifold3d` 布尔并集、`seam_gap_mm` 跨缝插接销、4 通道 Cycles PBR 重烘焙与渲染代理减面（`39/39` 测试通过）。

---

## v0.6.0 (2026-12-12) — Full Tripo 3.5 (H3.5 / Texture v3.5 / P2) Native Adaptation

- Introduced `tripo_v35_adapter.py` (`Scene.graph` transform preservation, `--auto-size` m->mm calibration, H3.5 1M–5M ultra-dense pre-decimation to `600k` + chunked bilateral denoising, `P2` quad-diagonal protection, and `generate` bridge) (**`34/34` tests**).
- 实现 Tripo H3.5、Texture `--delight` 与 P2 四边面全量感知适配、百万面 C++ 预降维与分块双边去噪、`generate_parts` 原生分件全链路贯通（`34/34` 测试通过）。

---

## v0.5.0 (2026-12-09) — Factory Injection-Molding DFM & JIS/ISO A3 2D Drawings

- Added Dual-Cone Spherical Minkowski Erosion for B-side drafted internal cavities, physical slider/lifter aggregation, pull-axis & clamping tonnage search (`TON`), single-pass `SDFVolumeCache`, cored anti-sink ribs, drafted volcano screw bosses, free-beam snap-fits with dynamic port keepouts, non-convex contour parting + 3D swept tapered lip-and-groove (`止口`), and OCCT `HLRBRep_Algo` JIS/ISO A3 PDF/SVG/DXF drawings with `DETAIL B (5:1)`.
- 完成双锥面 B 面真拔模、物理滑块聚类与锁模吨位、消肉筋/火山口螺丝柱/自由臂卡扣与端口避让、非凸轮廓分模+3D扫掠止口，以及 JIS 第三角法/ISO 第一角法 A3 矢量工程图。

---

## v0.3.0 (2026-12-08) — 3D Printing Optimizer, DFA Multi-Part Assembly & Bambu Slicing

- Added multi-candidate print orientation, `open_bottom` SDF shelling, drain/vent punching, calibration tolerance coupon, 4 zero-interference solid joint types (`dowel_keyed`, `dovetail`, `rabbet_lip`, `screw_boss`), insertion sweep verification, multi-solid STEP export, and headless Bambu Studio CLI `.gcode.3mf` slicing.
- 完成 3D 打印摆盘/抽壳/测试块/拓竹离线切片，与 4 类零干涉实体连接件、装配扫掠验真及多实体 STEP 导出。

---

## v0.1.0 – v0.2.0 (2026-12-07) — 7-Stage Geometry & 3-Tier NURBS/Analytical CAD Engine

- Built Stages 0–4 (`diagnostics`, `preprocess`, `alignment`, `denoising`, `primitives` GlobFit, `parts`), Blender 5.3 Cycles QA comparison rendering, and 3-tier OpenCascade STEP export (`surface_of_revolution`, analytical `B-Rep`, `PN-Quad NURBS`).
- 建成 7 阶段几何清理/对称/特征保真去噪与基元正则化、Blender Cycles 对比质检与 3 级 OCCT NURBS/解析 CAD STEP 导出引擎。
