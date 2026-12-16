# Changelog | 更新日志

[English](README.md) | [简体中文](README_CN.md)

All notable releases of **AI-3D-to-CAD (`ai-3d-to-cad` / `tripo-prod`)** are documented below in both English and Chinese.

---

## v0.9.1 (2026-12-17) — Global 3D Curved Organic Seams, Sculpted A-Surface DFM Preservation & Smooth STEP/QA

### English
- **Global 3D Curved Organic Seams (`assembly.py`, `cli.py`, `benchmarks/real_world_stress_suite.py`)**:
  - Upgraded `assemble --seam-mode` default from `"planar"` to `"auto"` and added `_should_use_global_curved_seam()`, `_fit_global_curved_seam_harmonics()`, and `split_solid_curved_global()` (`40×40` C-inf heightfield manifold partition) so smooth organic forms (`02`, `03`, `04`, `06`, `07`, `08`) split along contoured 3D curved seams instead of flat orthogonal boxes while hybrid sharp-crease tools (`01_drill`, `05_dock`) keep clean planar mechanical joints.
  - Enforced symmetric vertical-ruled visor-arch lateral curves (`dw/dZ = 0, dw/d|h| < 0`) and overflow-axis ordering in `Pass 2` (`04_real_shared_helmet`: `6` curved parts, `5× dowel_keyed`, `all_fit_bed=True`, **`deadlock_free=True`**), plus uphill socket clearance guards for sloped curved seams (`08_real_cat_tumbler`: `0.0000 mm³` collision, **`dowel_keyed`** active without falling back to `flush_seam`).
- **High-Undercut Sculpted Organic A-Surface Preservation (`factory_pipeline.py`)**:
  - Added the `is_deep_organic_sculpture` gate (`undercut_pct >= 14.0`, `analytical_area_pct < 40.0`, `max_dev > 3.0` or `p95_dev > 0.90`) routing deep sculpted silhouettes (`06_real_jade_frog`, `03_class_a_aroma_diffuser`, `02_cantilever_gooseneck_lamp`) to `reason="organic_slider_mold_a_surface_preserved"` + `core_method="sdf_cached"` with side-slider clustering, eliminating 2.5D vertical pillar over-extrusion.
- **High-Res Smooth STEP Solids & 2-Light QA Renders (`assembly.py`, `factory_pipeline.py`)**:
  - Raised housing STEP decimation cap (`1600 → 4600`) with `4800`-tri VTK proxy cascade `((112, 1, 5), (96, 1, 5), (76, 0, 7), (64, 1, 7))` (`04_real_shared_helmet` Track D now exports **`2` valid STEP solids**) and increased QA mesh density (`3.4k → 22k` in Track D, `3.2k → 16k` in Track C) with 2-light hemisphere shading so internal ribs no longer starve exterior organic A-surfaces.
- **Regression Tests & Stress Re-Verification**: Refreshed `benchmark_out/real_stress_v09/stress_audit_v09_after.json` (**`32/32 PASS`**, `8/8` closed Track A STEP, `8/8` bed-fit zero-collision Track C STEP, `8/8` Track D STEP), updated `docs/assets/real_world_stress_v09_qa.png`, and added 2 `v0.9.1` regression tests in `tests/test_real_stress_v09.py` (total **`65/65 PASS`**).

### 中文
- **全局 3D 有机曲面分件与防死锁波浪接口（`assembly.py`, `cli.py`, `benchmarks/real_world_stress_suite.py`）**：
  - 将 `assemble --seam-mode` 默认值切换为 `"auto"`，新增 `_should_use_global_curved_seam()`、`_fit_global_curved_seam_harmonics()` 与 `split_solid_curved_global()`（`40×40` 连续 C-inf 高度场流形切分），消除纯有机模型的平直盒切（`02`/`03`/`04`/`06`/`07`/`08`），同时保留混合硬表面锐角工具（`01`/`05`）的平整机械平面接口。
  - 引入垂直直纹风镜拱对称曲率（`dw/dZ = 0, dw/d|h| < 0`）与 Pass 2 溢出主轴顺序守护（`04_real_shared_helmet` 拆为 `6` 件曲缝部件 + `5× dowel_keyed`，全部纳入 A1 mini 且 **`deadlock_free=True`**），并提升曲面斜坡处孔口上坡清理深度（`08_real_cat_tumbler` 稳定激活 `dowel_keyed`，碰撞 `0.0000 mm³`）。
- **高倒扣有机雕塑 A 面原貌保留（`factory_pipeline.py`）**：
  - 新增 `is_deep_organic_sculpture` 门控（`undercut_pct >= 14.0`、解析占比 `< 40%` 且直拔失真显著时自动走 `reason="organic_slider_mold_a_surface_preserved"` + `core_method="sdf_cached"` 三维抽壳与滑块集群），彻底解决 `06_real_jade_frog`、`03_class_a_aroma_diffuser` 与 `02_lamp` 被强行拔模成垂直方柱的问题。
- **高分辨率保形 STEP 实体与双光源光滑 QA 出图（`assembly.py`, `factory_pipeline.py`）**：
  - 将注塑壳体 STEP 导出面数上限由 `1600` 提至 `4600`（配合 `((112, 1, 5), (96, 1, 5), (76, 0, 7), (64, 1, 7))` VTK 代理级联，`04_helmet` Track D 导出 **`2` 个闭合 STEP 实体**），并将 QA 出图网格密度由 `3.4k / 3.2k` 提升至 `22k / 16k` 配双光源平滑着色，避免内部直角加强筋抢走 QEM 三角形预算导致外壳呈低模棱角。
- **全量回归验证**：重刷 8 模型 32 项压力审计（**32/32 PASS**），更新 `docs/assets/real_world_stress_v09_qa.png` 前后对比看板，并在 `tests/test_real_stress_v09.py` 新增 2 项 `v0.9.1` 专项回归测试（全库 **65/65 离线单测通过**）。

---

## v0.9.0 (2026-12-16) — Real-World Tripo Stress Hardening & C++ VTK Engine

### English
- **C++ VTK Stencil Solid Voxelization Engine (`preprocess.py`, `engineering.py`, `injection_dfm.py`, `draft_mold.py`, `packaging.py`)**:
  - Added `vtk_voxelize_solid()` powered by `vtkPolyDataToImageStencil` + `vtkImageStencil`, replacing multi-minute pure-Python ray/EDT `voxelized().fill()` stalls (`217–644s+` → `10.5–64.8s` on 480k–500k real Gyroid meshes; `< 1s` vs `3.5%` tolerance on synthetic manifold rings).
  - Replaced `trimesh` R-tree `signed_distance` calls in `engineering.py` (18k DFM audit proxy, paired drain/vent punching, `coo_matrix` trapped cavity pre-check, 110k boolean caps), `draft_mold.py`, and `packaging.py` with `build_distance_proxy` / `bounded_closest_distances`.
- **P95/P99 Tail Asymmetry Guard (`alignment.py`, `pipeline.py`)**:
  - Updated `_mirror_error_stats` and `align_and_symmetrize` to reject false bilateral symmetrization when tail Hausdorff deviations exceed asymmetry guards, preserving intentional curved S-ridges (`03_class_a_aroma_diffuser`, `sym=False`) and disconnected multi-island sculptures (`07_real_floating_baby`, `sym=False`).
- **Multi-Body Structural Preservation & Empty CAF Crash Fix (`parting_line.py`, `factory_pipeline.py`, `injection_dfm.py`, `draft_mold.py`)**:
  - Fixed `_keep_dominant_housing`, `_keep_significant_manifold`, `min_keep`, and `sig_min` so twin columns and multi-bridge sub-bodies survive splitting instead of being deleted by naive `comps[0]` pruning (`05_real_docking_station` twin columns intact).
  - Guarded empty `cq.Assembly` CAF transfers, bumped STEP simplification budget (`1600`/`900`), and added area-scaled slider denoising + `35°`/diagonal merging (`01_cordless_ergo_drill` sliders `68→3`, `03_class_a_aroma_diffuser` sliders `61→4`, `05_real_docking_station` sliders `26→9`), turning `02_lamp` and `04_helmet` Track D baseline crashes into valid STEP deliverables (`step_valid=True`).
- **Localized DFA Cuts, Span-Reducing Bed Splits & Multi-Resolution VTK Proxy OCCT Solid (`assembly.py`)**:
  - Added 70k working decimation, localized functional Z-cuts protecting cantilevered overhanging bell shades (`02_lamp`), span-reducing Pass-2 build-volume quadrant splitting (`01`, `04` `all_fit_bed=True`), and deferred-tree Pass-2.5 collision checks (`05_docking_station` Track C `710.9s → 14.8s`, `48×` faster, `deadlock_free=True`).
  - Hardened `_mesh_to_ocp_solid` and `_single_component_to_ocp_solid` with multi-body decomposition, `UnifySameDomain <= 3200` caps, and a multi-resolution VTK proxy cascade `((96, 1, 5), (76, 0, 7), (64, 1, 7))`—never running `BRepBuilderAPI_Sewing` on `>3000` triangles (`4/4` `02_lamp` & `06_frog` housings pass `BRepCheck_Analyzer` in `4.78–12.02s`).
- **Macro Genus Filtering, Multi-Shell B-Rep Closure & Tall-Tool Orientation (`cad_exporter.py`, `print_optimizer.py`)**:
  - Added `96`-grid VTK macro genus estimation (`01_drill` genus `15→1`), multi-shell `_sew_and_solidify` compounding, and guarded `analytical_hybrid` closed B-Rep fallback (`< 85%` analytical area only, preserving exact native `plane`/`cylinder` surfaces on `>= 85%` CAD shapes while closing `05`/`07` real meshes).
  - Added tall-tool lateral bed-fit penalty in `optimize_print_orientation`.
- **Benchmark, Visual QA & Tests**: Added `benchmarks/real_world_stress_suite.py` (`ai-3d-to-cad benchmark --suite real-stress`, 8 real Nano Banana → Tripo archetypes × 4 tracks = **`32/32 PASS`**, `8/8` closed Track A STEP, `8/8` Track C STEP, `8/8` Track D STEP, real Bambu X1C Gyroid slicing on `03` & `08`), `docs/assets/real_world_stress_v09_qa.png`, and `tests/test_real_stress_v09.py` (`6/6 PASS`, total **`63/63 PASS`**).

### 中文
- **C++ VTK 模板实体体素引擎（`preprocess.py`, `engineering.py`, `injection_dfm.py`, `draft_mold.py`, `packaging.py`）**：
  - 基于 `vtkPolyDataToImageStencil` + `vtkImageStencil` 实现 `vtk_voxelize_solid()`，消除纯 Python 体素化与 R-tree `signed_distance` 卡顿，将 48 万–50 万面 Gyroid 抽壳由 `217–644s+` 加速至 `10.5–64.8s`（`06_real_jade_frog` 从超时卡死提速至 `25.4s` 减重 `62.86%`）。
- **P95/P99 尾部非对称守护（`alignment.py`, `pipeline.py`）**：
  - 当镜像偏差尾部 Hausdorff 指标显著时抑制误对称化，完整保留 `03_class_a_aroma_diffuser`（S 形腰线）与 `07_real_floating_baby`（分离双岛）的设计非对称特征。
- **多体注塑结构完整保留、空 CAF 崩溃修复与滑块降噪（`parting_line.py`, `factory_pipeline.py`, `injection_dfm.py`, `draft_mold.py`）**：
  - 修复 `comps[0]` 误删多立柱/多岛问题（`05_real_docking_station` 双立柱完整保留），修正 `cq.Assembly` 空装配 CAF 崩溃（`02_lamp`、`04_helmet` Track D 从崩溃恢复为合法 STEP），合并面积加权降噪滑块（`01` 滑块 `68→3`、`03` `61→4`、`05` `26→9`）。
- **悬臂保护 DFA 切分、48× 延迟碰撞与多分辨率 VTK 代理 OCCT 闭合（`assembly.py`）**：
  - 新增局部功能 Z 刀避让悬臂灯罩（`02`）、降跨度 4 象限拆床（`01`/`04` 全部纳入拓竹 A1 mini 热床）与延迟树 Pass-2.5 碰撞校核（`05` Track C **`710.9s → 14.8s`**）；为高面数薄壁外壳配备 `((96, 1, 5), (76, 0, 7), (64, 1, 7))` 多分辨率 VTK 代理级联（彻底杜绝 `>3000` 面缝合卡死，`02`/`06` 四壳体 `4.78–12.02s` 闭合通过）。
- **宏观亏格过滤、`analytical_hybrid` 闭合回退边界与长工具平躺摆盘（`cad_exporter.py`, `print_optimizer.py`）**：
  - `96` 栅格宏观亏格过滤（`01_drill` 噪点亏格 `15→1`），并在 `< 85%` 解析占比时激活多壳闭合 B-Rep 回退（既保证 `05`/`07` 实测网格闭合导出，又保住 `>= 85%` 硬表面 CAD 的原生圆柱/平面解析曲面）。
- **基准与回归测试**：新增 `benchmarks/real_world_stress_suite.py`（`ai-3d-to-cad benchmark --suite real-stress`，8 款真实模型 × 4 轨 = **32/32 全通过**）、`docs/assets/real_world_stress_v09_qa.png` 与 `tests/test_real_stress_v09.py`（全库 **63/63 离线单测全部通过**）。

---

## v0.8.0 (2026-12-16) — Organic & Class-A Surface Engine

### English
- **Class-A Catmull-Clark $G^2 / G^1$ SubD NURBS STEP (`cad_exporter.py`, `config.py`)**:
  - Added `_eval_bezier_surf_and_normal`, `_compute_catmull_clark_subd_bezier_nets`, and `audit_bezier_patch_continuity`, fitting star-neighborhood planarized limit corner/edge/interior stencils across regular & extraordinary vertices with linear-thirds fallback across `>32°` creases.
  - Enabled `cad_nurbs_continuity="g2_subd"` default (with automatic `"c0_pn"` fallback and `--nurbs-continuity` CLI flag), reducing deformed torus smooth cross-edge normal jump from `0.291° → 0.00°` (`max_c0_gap_mm = 0.0`, `828` BSpline STEP faces).
- **Fading-Ridge Fairing & Dual-Band Micro-Detail Re-Injection (`denoising.py`)**:
  - Added `_compute_fading_ridge_protection()` (directional dihedral sharpness × curvature anisotropy modulation) integrated into `_compute_organic_vertex_weights()`, preserving sculpted character lines that taper out softly into Class-A blends.
  - Added optional dual-band micro-detail extraction (`micro_detail_strength` / `--micro-detail`), separating scan jitter from intentional surface pore/leather grain and re-injecting it cleanly without fold-overs (`28` fading-ridge protected vertices, `24.92%` NNI reduction).
- **3D Curved Concave-Valley Harmonic Saddle Seam Cutting (`assembly.py`)**:
  - Extended `SplitPlane` (`curved_valley`, `valley_harmonics`, `valley_amplitude_mm`) with `_fit_curved_valley_harmonics()`, `_eval_harmonic_saddle_uv()`, and `_build_curved_collar_slab_manifold()`, cutting contoured organic shoulder/limb joints along sculpted concave creases (`--seam-mode curved_valley | planar | auto`) and automatically synthesizing air-gap-bridged `dowel_keyed` joints (`max_collision_mm3 = 9.32e-18`, `step_valid=True`).
- **Adaptive Variable-Wall Shelling & Connected Gyroid TPMS Lattice (`engineering.py`, `print_optimizer.py`)**:
  - Upgraded `_python_sdf_shell_fallback` and added `shell_mesh_organic_sdf()` with smoothed medial-radius wall thickness variation (`--adaptive-wall`, e.g., `1.872–3.77 mm` from slender necks to bulky grips) and optional self-supporting bi-continuous TPMS Gyroid infill (`--infill-lattice gyroid`, `--gyroid-period-mm`, `--gyroid-wall-mm`) bounded by open top/bottom drainage plenums and cavity pruning (`connected_components=1`, `64.2%` volume savings, `watertight=True`).
- **2K Soft-Touch TPE/TPU/TPV Overmolding Grip Synthesis (`overmolding.py`, `factory_pipeline.py`, `cli.py`)**:
  - Added `tripo_prod/overmolding.py` (`ElastomerMaterial`, `OVERMOLD_ELASTOMERS` for `TPE_65A`, `TPU_85A`, `TPV_70A`, and `synthesize_2k_overmold_grip`) to recess ergonomic A-surface grip zones, synthesize mating elastomer pads anchored with blind B-side mechanical interlock studs (avoiding parting lines and port keepouts), and export multi-solid STEP + GLB/STL assemblies (`--overmold-grip`, `2` pads + `6` interlock studs, `4` STEP solids, `0.0 mm³` collision).
- **Tests & Visual QA**: Added `tests/test_organic_v08.py` (**6/6 PASS**), total **57/57 offline tests PASS** (`7 + 14 + 9 + 6 + 9 + 6 + 6`), added `ai-3d-to-cad benchmark --suite organic` (`benchmarks/organic_surface_suite.py`), and added `docs/assets/organic_v08_qa.png`.

### 中文
- **Catmull-Clark $G^2 / G^1$ SubD 极限 Bezier NURBS STEP 曲面（`cad_exporter.py`, `config.py`）**：
  - 新增 `_compute_catmull_clark_subd_bezier_nets()` 与 `audit_bezier_patch_continuity()`，在规则 4 价点通过邻域面心极限模版构造 $G^2$ 内控制点、极点邻域执行切平面共面投影，跨越 `>32°` 锐折边退回线性三分点防过冲（`cad_nurbs_continuity="g2_subd"` 默认开启并保留 `c0_pn` 回退，CLI 新增 `--nurbs-continuity`）。
  - 变形有机环面实测规则 $G^2$ 面占比 **`100.0%`**，平滑跨边法向跳变由 **`0.291° → 0.00°`**，`max_c0_gap_mm = 0.0`，无缝导出 `828` 张 BSpline STEP 曲面。
- **曲率各向异性消逝特征脊线保护与双频微纹理保真（`denoising.py`）**：
  - 新增 `_compute_fading_ridge_protection()` 并接入 `_compute_organic_vertex_weights()`，对顺滑渐逝型工业特征线按邻域方向极差动态赋权锁定（实测保护 `28` 个关键脊线顶点）；新增 `--micro-detail` 双频高反差表面纹理提取与无折转重注，在消除扫描噪点同时保留皮革/磨砂/有机肌理（NNI 噪声下降 `24.92%`）。
- **3D 凹谷谐波马鞍曲面分件切割与榫销装配（`assembly.py`）**：
  - `SplitPlane` 扩展 `curved_valley` / `valley_harmonics` / `valley_amplitude_mm`，新增 `_fit_curved_valley_harmonics()` 与 `_build_curved_collar_slab_manifold()`，沿手臂/肩部天然凹谷轮廓拟合二次傅里叶马鞍裁切板局部剥离（`--seam-mode curved_valley | auto | planar`），自动匹配跨越曲线峰谷的 `dowel_keyed` 防呆销与 3D 扫掠防碰撞验证（`max_collision_mm3 = 9.32e-18`、`step_valid=True`）。
- **中轴半径自适应变壁厚与自支撑连通 Gyroid TPMS 晶格抽壳（`engineering.py`, `print_optimizer.py`）**：
  - 升级 `_python_sdf_shell_fallback` 并新增 `shell_mesh_organic_sdf()`：依据局部中轴距动态插值变壁厚（如由细颈 `1.872 mm` 过渡至肥厚握持区 `3.77 mm`，CLI 参数 `--adaptive-wall`）；新增双连续自支撑 Gyroid 三周期极小曲面晶格填充（`--infill-lattice gyroid`、`--gyroid-period-mm`、`--gyroid-wall-mm`）+ 顶底贯通泄流廊与死腔清理，实测输出水密单连通实体（`connected_components=1`）、减重 **`64.2%`**。
- **2K 双色软胶包胶（TPE/TPU/TPV）让位设计与盲孔机械锚柱（`overmolding.py`, `factory_pipeline.py`, `cli.py`）**：
  - 新增 `tripo_prod/overmolding.py`（内置 `TPE_65A` / `TPU_85A` / `TPV_70A` 材料库及 `synthesize_2k_overmold_grip`），在安全避让分模线与接口开孔的侧握区域向基材让位挖槽并合成软胶包胶件，同时在基材内壁无刺穿地生成盲孔咬合锚柱（`--overmold-grip`、`--overmold-material`、`--overmold-depth-mm`）；实测生成 `2` 块 TPE-65A 垫片（`4.94 g`）+ `6` 根咬合锚柱、多实体 STEP 含 `4` 个全水密零干涉实体（`max_tpe_collision_mm3 = 0.0`）。
- **测试与实景套件**：新增 `tests/test_organic_v08.py`（**6/6 PASS**），全库 **57/57 离线测试全部通过**；新增 `ai-3d-to-cad benchmark --suite organic` 5 场景测试集（`benchmarks/organic_surface_suite.py`）及质检总览图 `docs/assets/organic_v08_qa.png`。

---

## v0.7.0 (2026-12-16) — High-Complexity 3D Product Engine

### English
- **Localized Branch Splitting, Closed-Loop Contacts & DBG Sequencing (`assembly.py`)**:
  - Added `detect_localized_branch_splits()` (3D cardinal + 45° diagonal neck scanner) and `split_solid_localized()` using cylindrical Collar-Disconnect boolean slicing so protruding arms/limbs separate without bisecting the central hub or opposite branches.
  - Added AABB-pruned `_aabbs_overlap()` checks and **closed-loop secondary parallel-axis contact synthesis** (`cos >= cos(14°)` with causal DAG cycle protection and tight `0.45 mm` contact-band PCA alignment) so 4-part closed frames receive mating joints on closing corners without deadlock cycles.
  - Added `plan_assembly_sequence()` Directional Blocking Graph (DBG) topological wave sorter driving BOM ordering, exploded GLB spacing, and stage-aware QA rendering; hardened `_mesh_to_ocp_solid()` with `BRepCheck_Analyzer`-guarded `ShapeUpgrade_UnifySameDomain` and adaptive `max_tris`.
- **High-Genus Shut-Off Parting Loops & Multi-Layer Bridge Draft (`parting_line.py`, `draft_mold.py`, `factory_pipeline.py`)**:
  - Extended `PartingSurface` with `inner_contours_xyz`, `inner_normals_xy`, and `inner_loops()`, automatically carving & lip-grooving inner shut-off apertures alongside the outer parting seam (`inner_shutoff_loops_applied >= 1`, `post_lip_overlap_mm3 = 0.0`) on `genus >= 1` housings.
  - Upgraded `reconstruct_drafted_solid()` with macro multi-layer bridge/arch tunnel carving (`bridge_pct > 5.0`, gap `> max(15 mm, 25% Z)`) and `DraftEnvelopeGrid.bridge_tunnel_edt_mm` distance-field clearance during `erode_solid_manifold()`.
- **Higher-Resolution SDF Shelling & Trapped Void Pruning (`engineering.py`)**:
  - Raised Python EDT SDF voxel cap from `220³` to `320³` (`290³` scaling target), added pre-isosurface micro-pocket filtering, and added `prune_trapped_internal_cavities()` (identifying both negative-volume `manifold3d.decompose()` void shells and inner `trimesh.split()` shells to seal isolated SLA resin / SLS powder traps solid while keeping opened/drained chambers intact).
- **Sub-Patch Cylinder Recovery, Adaptive Sharp Quadriflow & $C^0$ Shared-Edge NURBS (`primitives.py`, `blender_backend.py`, `cad_exporter.py`)**:
  - Added Step `2a-cyl` sub-patch cylindrical bore/boss extraction inside freeform zones + `_apply_globfit` `parallel_cyl_axis_snaps` & X=0 cylinder mirror coupling + `_fit_sphere` face-center/normal-coplanarity guard blocking false sphere fits on 2-ring extruded cylinders.
  - Added `_estimate_mesh_genus_and_sharp_ratio()`, `preserve_sharp` Quadriflow remeshing, genus/sharpness-adaptive NURBS & Tier B facet budgets, and canonical undirected shared-edge `_compute_shared_bezier_control_nets()` (bit-identical `C^0` continuity across quads + linear thirds across `>32°` creases).
- **Seam-Locked Multi-Part Co-Denoising & High-Complexity Benchmark (`denoising.py`, `cli.py`, `benchmarks/high_complexity_suite.py`)**:
  - Added `vertex_mobility` masking to `denoise_hybrid()` and `denoise_parts_seam_locked()` (surface-sampled proximity locking within `r_lock` + low-poly `<120`-face CAD guard), wired into H3.5 `native_parts` preprocessing and `ai-3d-to-cad benchmark --suite high-complexity`.
- **Tests & Visual QA**: Added `tests/test_high_complexity_v07.py` (6/6 PASS), total **51/51 offline tests PASS**, verified all 5 high-complexity benchmark scenarios, and added `docs/assets/high_complexity_qa.png`.

### 中文
- **局部衣领分支拆分、闭环多向接触与 DBG 无死锁装配规划（`assembly.py`）**：
  - 新增 `detect_localized_branch_splits()`（3D 主轴 + 45° 对角扫掠颈部定位）与圆柱衣领局部切断 `split_solid_localized()`，超限四肢/机翼仅沿局部截断颈剥离，彻底避免平面切刀误切中心机身与对侧肢体。
  - 新增 AABB 预剪枝与**闭环次级平行轴接触合成**（带 `0.45 mm` 紧接触带 PCA 法向校准与 DAG 因果防环护栏），四边闭环框架可自动在闭合角点补齐对接销且零环路冲突。
  - 新增基于有向阻塞图（DBG）的拓扑波次调度器 `plan_assembly_sequence()` 驱动 BOM 装配次序、爆炸图间距与阶段校验；`_mesh_to_ocp_solid()` 引入受 `BRepCheck_Analyzer` 保护的共面合并与自适应面片上限。
- **`Genus ≥ 1` 内孔封口止口与多层拱桥保留拔模重建（`parting_line.py`, `draft_mold.py`, `factory_pipeline.py`）**：
  - `PartingSurface` 新增 `inner_contours_xyz` / `inner_normals_xy` / `inner_loops()`，在带视窗/通孔结构上同步对内外双环执行 3D 扫掠止口与美工缝切割（`post_lip_overlap_mm3 = 0.0`）。
  - `reconstruct_drafted_solid()` 升级为支持 `bridge_pct > 5.0`、净高 `> max(15 mm, 25% Z)` 宏观跨桥的开放通道保留重建（`multi_bridge_preserved=True`），并在 `DraftEnvelopeGrid.erode_solid_manifold()` 同步引入 `bridge_tunnel_edt_mm` 内壁退让防穿孔。
- **`320³` 高精抽壳与 SLA/SLS 封闭死腔自动封印（`engineering.py`）**：
  - Python EDT 抽壳体素上限由 `220³` 提升至 `320³` 并增设等值面前微气泡剔除；新增 `prune_trapped_internal_cavities()`，联合检测 `manifold3d.decompose()` 负体积内部空腔与封闭内表面并自动回填封印，杜绝不可排出残余树脂/粉末陷阱同时完整保留有效排液主腔。
- **圆柱孔子面恢复、锐边 Quadriflow 与共边严格 $C^0$ Bezier 缝合（`primitives.py`, `blender_backend.py`, `cad_exporter.py`）**：
  - 新增 `Step 2a-cyl` 自由曲面内圆柱孔/boss 提取、`_apply_globfit` 平行圆柱轴群自动对齐（`parallel_cyl_axis_snaps`）与双边镜像耦合，及 `_fit_sphere` 面心/法向共面护栏修复双环柱面误判球面缺陷。
  - 新增 `_estimate_mesh_genus_and_sharp_ratio()` 驱动的自适应 Quadremesher（支持 `use_preserve_sharp`）、无向边标准缓存共边 `C^0` 零间隙控制网 `_compute_shared_bezier_control_nets()`（跨越 `>32°` 折角自动退回线性三分点防过冲），及自适应 Tier B 分片预算。
- **跨部件接缝零漂移协同去噪与高复杂度基准套件（`denoising.py`, `cli.py`, `benchmarks/high_complexity_suite.py`）**：
  - `denoise_hybrid()` 支持 `vertex_mobility` 权重掩膜，新增 `denoise_parts_seam_locked()`（表面采样紧邻锁定半径 `r_lock` + `<120` 面粗网格 CAD 跳过保护），已接入 H3.5 原生多部件预处理并新增 `ai-3d-to-cad benchmark --suite high-complexity` 与 5 场景实景质检图 `docs/assets/high_complexity_qa.png`。
- **测试验证**：新增 `tests/test_high_complexity_v07.py`（6/6 PASS），全库 **51/51 离线单元测试全通过**。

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
