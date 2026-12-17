<div align="center">

# AI-3D-to-CAD：AI 3D 模型转 STEP 实体 CAD、3D 打印自动拆件切片与注塑 DFM 工程图引擎

[English](README.md) | **简体中文**

[试验功能 · 由 AI 按用途设计分件，再用本地几何工具验收](docs/AI_DESIGN.md)

[Tripo 原始网格表面修复、参数化重建与实测边界](docs/SURFACE_REPAIR.md)

[![Version](https://img.shields.io/badge/version-v1.1.0-blue.svg)](CHANGELOG.md)
[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)
[![Python](https://img.shields.io/badge/python-%3E%3D3.11-blue.svg)](pyproject.toml)
[![Tests](https://img.shields.io/badge/tests-73%2F73%20passing-brightgreen.svg)](#单元测试与回归验证)
[![Tripo 3.5](https://img.shields.io/badge/Tripo%203.5-H3.5%20%7C%20Texture%20v3.5%20%7C%20P2-purple.svg)](#支持的-ai-3d-生成器与输入格式)

**将 AI 生成网格（Tripo 3.5、混元 Hunyuan3D、Meshy、Hyper3D Rodin、TRELLIS 等 `.glb`/`.stl`/`.obj`/`.3mf`）转换为水密可打印分件、零干涉机械装配体、可编辑 NURBS / B-Rep `STEP` 实体、拓竹 `.gcode.3mf` 切片与工厂注塑 DFM 及 JIS/ISO A3 工程图纸。**

*Turn AI-generated 3D meshes (Tripo 3.5, Hunyuan3D, Meshy, Rodin, TRELLIS, GLB/STL) into editable STEP CAD solids, zero-interference multi-part 3D prints, Bambu G-code slices, injection-molding DFM & 2D engineering drawings.*

</div>

---

## 效果与输出实景

| 表面重整、基元识别与偏差质检 | DFA 多部件拆装与零干涉 STEP |
| :---: | :---: |
| <img src="docs/assets/surface_qa_comparison.png" width="460" alt="表面优化与偏差对比质检" /> | <img src="docs/assets/dfa_assembly_qa.png" width="460" alt="DFA 多部件拆装与步进导出质检" /> |
| **Stage 0–7 网格重整 + 斑马纹 / 偏差热图**<br/>保折角双边法向滤波、GlobFit 解析基元拟合、对称矫正及原始网格偏差分布评估（`smart_speaker_dock`）。 | **零干涉多部件自动拆分与机械连接件**<br/>自动拓扑分件、`dowel_keyed` / `dovetail` / `rabbet_lip` / `screw_boss` 实体接口生成、装配扫掠无碰撞验真与多实体 STEP 导出（`cantilever_stool`）。 |

| 工厂注塑模具 DFM 与内部堆叠 | JIS / ISO A3 矢量工程图输出 |
| :---: | :---: |
| <img src="docs/assets/factory_dfm_qa.png" width="460" alt="工厂注塑 DFM 与内腔结构质检" /> | <img src="docs/assets/jis_a3_drawing_preview.png" width="460" alt="JIS 第三角法 A3 工程图预览" /> |
| **Dual-Cone 双锥面 B 面真拔模与 3D 止口**<br/>连续球形侵蚀 B 面内腔、消肉十字加强筋、带火山口防缩水螺丝柱、自由悬臂卡扣与 PCB/电池/端口内部堆叠验证。 | **矢量 PDF / SVG / DXF + `DETAIL B (5:1)` 局部放大**<br/>支持 JIS 第三角法 / ISO 第一角法投影、剖视图 A-A 局部壁厚标引、锁模吨位 CTQ 参数表与端口高度尺寸链。 |

| 高复杂度拓扑与闭环装配（`v0.7.0`） | 有机曲面与 Class-A 造型套件（`v0.8.0`） |
| :---: | :---: |
| <img src="docs/assets/high_complexity_qa.png" width="460" alt="v0.7.0 高复杂度五场景质检对比" /> | <img src="docs/assets/organic_v08_qa.png" width="460" alt="v0.8.0 有机曲面与 Class-A 五场景质检对比" /> |
| **多分支、闭环 DBG 与 Genus≥1 通孔拔模**<br/>Collar-Disconnect 局部枝干拆分、闭环多向接触 DBG 防死锁、内孔双环止口+跨桥拔模、`prune_trapped_internal_cavities` 与 `denoise_parts_seam_locked`。 | **SubD $G^2$ NURBS、曲面马鞍拆缝、Gyroid 晶格与双色包胶**<br/>Catmull-Clark $G^2/G^1$ Bezier STEP（平滑跨边法向跳变 `0.00°`）、消逝特征脊线+双频纹理、3D 凹谷马鞍分件、自适应壁厚+连通 Gyroid、与 `TPE_65A` 双色包胶锚柱。 |

<div align="center">
<img src="docs/assets/real_world_stress_v11_qa.png" width="940" alt="v1.1.0 Wave-2 超密 500 万面 Tripo 3.5 模型 32 项工程压力审计汇总" /><br/>
<b>Wave-2 超密 Tripo 3.5（<code>H3.5</code>，478 万–500 万面）全链路压力审计（<code>v1.1.0</code>）</b>—— 8 大工业造型（<code>genus=8</code>）&times; 4 轨 = <b>32/32 全通过</b>（叠加 Wave-1 共 <b>16 款真机模型 / 64 项压力测试全通过</b>）：扁平机身 <code>-Y</code> 正面朝向与 <code>±Y</code> 蚌壳包胶双翼、<code>2,231</code> 四边面 $G^2$ SubD 与 1:1 拓扑闭合解析 STEP、<code>X=0</code> 头梁跨拱劈分与 <code>7/7</code> 全实体装配、以及零穿透（<code>0.0000 mm³</code>）曲面壳体电子堆叠。<br/><br/>
<img src="docs/assets/real_world_stress_v09_qa.png" width="940" alt="v1.0.0 8 款真实 Nano Banana → Tripo 模型 32 项工程压力审计汇总" /><br/>
<b>Wave-1 真实 AI 网格全链路压力审计（<code>v1.0.0</code>）</b>—— 8 大类典型工业造型（390k–502k 面真实 Tripo 产物）&times; 4 条下游工程轨 = <b>32/32 全通过</b>（<b>8/8 零死锁 <code>deadlock_free=True</code></b>、<b>8/8 零干涉</b>）。
</div>

---

## 支持的 AI 3D 生成器与输入格式

| 模型 / 来源 | 原生协同能力 | 可直接生成的工程交付物 |
| --- | --- | --- |
| **Tripo 3.5 全链路旗舰适配**（`H3.5 v3.5-20261108`、`Texture v3.5 --delight`、`P2-20260801`） | 内置零依赖云端 CLI（`tripo-v35`：`generate` / `cloud-post` / `task`）、`.task.json` SHA-256 账本校验与 `--auto-size` 米→毫米缩放、`Scene.graph` 原生分件传递、1M–5M 超密 C++ 预降维、P2 四边面保护及 4 通道 + `COLOR_0` 顶点色 Cycles 烘焙 | 全部 5 条生产交付轨（`GLB`/`BLEND`、`STL`/`3MF`/`.gcode.3mf`、`STEP`、`CadQuery`、注塑 DFM 与 A3 工程图纸） |
| **Hunyuan3D（混元 3D）/ Meshy / Rodin / TRELLIS / TripoSR / 三维扫描件** | 通用读取任意 `.glb` / `.gltf` / `.stl` / `.obj` / `.3mf` 网格：C++ `manifold3d` 水密流形修复、自动找正对称、保折角双边滤波去噪与 GlobFit 解析基元拟合 | 展示级重烘焙模型、3D 打印自动摆盘与拓竹切片、DFA 自动分件装配与 STEP、工厂注塑模具 DFM 与 2D 工程图 |

---

## 核心能力与五大生产交付链路

**AI-3D-to-CAD**（`ai-3d-to-cad` / `tripo_prod`）可将 **Tripo 3.5** 或任意通用 3D 生成模型（`.glb` / `.gltf` / `.3mf` / `.obj` / `.stl`）转化为可落地的工程级交付物：

1. **渲染与作品集展示级（`.glb`, `.obj`, `.blend`）**
   - 拓扑级 UV 接缝焊接、自动找正置平与原点归中、Nelder-Mead 双边对称校准、尺度感知双边去噪（`density_boost` + 2-hop/3-hop 及千万面分块累加）、凹凸感知语义分区、Smart UV 展平与加权法线。
   - **Blender 5.3 Cycles 四通道 PBR + `COLOR_0` 顶点色重烘焙**：支持 `--delight` 消除阴影后的 `BaseColor`（自动隔离开源 Metallic 以防漫反射黑图）、`Roughness`、`Metallic`、`Normal` 完整烘焙，及无贴图纯顶点色（`COLOR_0`）GLB 自动连接 `ShaderNodeAttribute` 烘出纹理；超面数自动执行 `render_max_faces=150000` Collapse 渲染代理并支持 P2 四边面恢复。
2. **3D 打印与增材制造直出级（`.stl`, `.3mf`, `.gcode.3mf`）**
   - 多候选摆盘方向优化（内置 `bambu_x1c`、`bambu_a1_mini`、`sla_resin`、`sls_nylon`），返回精确包含底面微削量 `dz_seat` 的 4×4 `T_full` 齐次变换矩阵；支持 **PCA `45°` / `58°` 斜放候选**与 Z 向长细比 / 10 段内部细颈防层间断裂惩罚（`audit_structural_printability`、`--wall-loops`）。
   - `open_bottom` 非破坏连续 SDF 抽壳、去重配对排液/排气孔（`punch_paired_drain_and_vent_holes`）、4 槽公差测试块 `tolerance_coupon.stl`、`PAHT_CF` / `PPS_CF` 高性能耗材与 A1 mini 原生 `@BBL A1M` 耗材匹配及切片前硬件-耗材相容性拦截（`check_hardware_material_compatibility`），调用**拓竹 Bambu Studio CLI 离线实切**并审计层数、耗材克重与出界状态。
3. **DFA 多部件机械装配级（`parts/*.stl`, `assembly_assembled.glb`, `assembly_exploded.glb`, `assembly_cad.step`, `assembly_qa.png`）**
   - 同时支持 **H3.5 原生多部件 GLB（`--strategy native_parts`）** 与单一体模型的拓扑/打印体积自动拆分（`functional` / `build_volume`）。
   - 合成零干涉 `manifold3d` 实体连接件（**`dowel_keyed`** D 形防呆销、**`dovetail`** 燕尾榫、**`rabbet_lip`** 阶梯止口、**`screw_boss`** 螺丝柱+防转销），支持原生分件空气隙跨缝桥接（`seam_gap_mm`）与 **`0.85 mm` 薄壁盲孔防刺穿护栏**（超薄外观壁自动退让为 `flush_seam`），提供装配路径扫掠防干涉校验、共享拓扑 OCCT 多实体 STEP、JSON BOM 表与分步装配指南。
4. **3 级逆向 B-Rep CAD 级（`.step`, `.py`，基于 OpenCascade `OCP` 与 `CadQuery`）**
   - 自动路由至 **Tier A** 旋转体精确扫描曲面 `Geom_SurfaceOfRevolution`（`BRepPrimAPI_MakeRevol`）、**Tier B** GlobFit 解析平面/圆柱/圆锥/球面与共享边拓扑缝合，或 **Tier C** `Geom_BezierSurface` PN-Quad 双三次 Coons 闭合 NURBS 实体，强制经 `BRepCheck_Analyzer` 与有界 Chamfer 表面偏差校核。
5. **工厂注塑模具 DFM 与 JIS/ISO A3 工程图纸级（`factory-dfm`）**
   - 覆盖 `ABS`、`PC_ABS`、`PC`、`PP`、`PA66_GF30` 等热塑性工程塑料的全流程模具与结构设计：
     - **Dual-Cone 双锥面 B 面真拔模与锁模吨位**：2-plate 射线拔模/倒扣分类、空间+法向滑块/斜顶物理聚类（`side_slider` vs `angled_lifter`）、正交开模轴自动寻优与锁模力估算（`TON`）、A 面圆锥投影拔模重建与连续球形 Minkowski 侵蚀平滑 B 面内腔（`DraftEnvelopeGrid`）。
     - **注塑防缩水筋、火山口螺丝柱与自由悬臂卡扣**：单趟平滑 `SDFVolumeCache`、带十字交汇消肉芯柱的 `1.6°` 拔模加强筋、带火山口根部减肉的 M2/M2.5/M3 螺丝柱、带后端避让空隙的自由悬臂卡扣及动态 3D 端口避让检查。
     - **电子元器件堆叠与非 Z 轴开模坐标同步**：JSON `PackagingSpec`（PCB、柱状/软包电池、扬声器）或自动布局、带长宽正交轴保真（`_component_basis`）的碰撞/净距审计，以及在 `pull_axis != ±Z` 自动旋转模具轴时通过 `transform_packaging_spec()` 同步旋正内部器件坐标。
     - **非凸轮廓分模与 3D 扫掠止口 + JIS/ISO A3 出图**：正则化 Shepard IDW 曲率分模面、防自交 3D 扫掠公母止口（`0.15 mm` 径向 / `0.25 mm` 轴向间隙）与多种美工缝（`v_groove` / `u_groove` / `step_offset`）；输出**矢量 PDF + SVG + R2010 DXF + PNG**，支持 JIS 第三角法 / ISO 第一角法、OCCT `HLRBRep_Algo` 精确投影曲线、`DETAIL B (5:1)` 放大图及可复用 CadQuery 参数化脚本。

---

## Tripo 3.5 全链路原生适配

- **云端模型与配方守卫（`tripo_v35.py` + `tripo_v35_adapter.py`）**：原生适配 **H3.5 (`v3.5-20261108`)**、**Texture v3.5 (`v3.5-20260815` `--delight`)** 与 **Tripo P2 (`P2-20260801` `--quad`)**，发包前即拦截退役 `v2.5` 模型与冲突参数组合，全链严格执行 `KEY_REDACT_RE` 密钥脱敏。
- **账本指纹校验与单位/场景树保留**：自动匹配 `--tripo-task-json` 账本（支持 `glb_sha256` / 路径精准消歧与 7 天过期提醒），自动将 `--auto-size` 米制网格缩放至毫米，保留 glTF/3MF `Scene.graph` 组件节点变换，并为 `cloud-post` 下载结果自动落盘同级 `.task.json` Sidecar。
- **百万至 500 万面超密网格全入口防御**：采样代理诊断（`max_diag_faces=350k`，向量化体积与 CSR 连通计数跳过百万面邻接表）、超 `650k` 面前置 C++ `manifold3d` 精确预降维至 `600k`（可用 `--working-faces -1` 关闭）、`>320k` 锁定 2-hop 与分块双边滤波、以及无 Embree 时共享 `25k`/`40k` 有界距离代理（彻底消除纯 Python R-tree 卡死），重叠 H3.5 原生分件使用精确 C++ 布尔并集而非模糊体素重构。
- **无头云端工作流 + Workbench 4 视图预览**：内置 `generate`、`cloud-post`（`segment|complete|decimate|texture|convert`）、`task`（`status|wait|download`）独立子命令，支持 `--dry-run` 与 `--then`（`diagnose | preview | optimize | print-opt | assemble | factory-dfm`）参数透传，及支持 `.3mf` 场景图的 Blender 5.3 `BLENDER_WORKBENCH` 四向灰模拼图预览（`preview`）。

---

## 安装部署与环境变量配置

### 1. 安装包与命令行入口

需 **Python 3.11 – 3.13** 环境：

```bash
git clone https://github.com/SuijiFan/ai-3d-to-cad.git
cd ai-3d-to-cad
pip install -e .
```

安装后全局提供三条 CLI 命令（同时兼容 `import tripo_prod`）：
- `ai-3d-to-cad`（主工程管线入口 `tripo_prod.cli:main`）
- `tripo-prod`（兼容旧命令别名 `tripo_prod.cli:main`）
- `tripo-v35`（内置无外部依赖 Tripo v3 CLI 入口 `tripo_prod.tripo_v35:main`）

### 2. 可选外部软件与环境变量配置

系统会自动在 Windows、macOS、Linux 常见安装路径与 `PATH` 中探测 Blender 与 Bambu Studio；如有自定义路径或云端调用需求，可按需配置以下环境变量：

| 环境变量 | 用途 | 默认行为 |
| --- | --- | --- |
| `TRIPO_API_KEY` | Tripo OpenAPI v3 密钥（`tsk_*`） | 仅在执行云端 `generate` / `cloud-post` / `task` 时于内存读取，绝不落盘明文 |
| `TRIPO_API_BASE` | 覆盖 Tripo API 地址 | `https://openapi.tripo3d.ai/v3` |
| `TRIPO_V35_CLI` | 覆盖 `tripo_v35.py` 路径 | 默认使用内置 `tripo_prod/tripo_v35.py` |
| `TRIPO_BLENDER_EXE` / `BLENDER_EXE` | 指定 Blender 可执行文件（4.2–5.3+） | 自动扫描常用系统/Steam 安装目录与 `PATH` |
| `TRIPO_BAMBU_EXE` / `BAMBU_STUDIO_EXE` | 指定 Bambu Studio 命令行可执行文件 | 自动扫描常用系统安装目录与 `PATH` |
| `TRIPO_BBL_PROFILE_DIR` | 指定 Bambu Studio `resources/profiles/BBL` 配置文件目录 | 由已探测到的 Bambu 安装目录自动推导 |

无 Blender 或无拓竹环境时，核心几何清理、STEP 导出、DFA 装配拆分与注塑 DFM / 2D 图纸同样可纯 Python + OpenCascade 独立运行（`--no-blender`、`--no-slice`）。

---

## 模块架构一览

| 阶段 / 链路 | 核心模块 | 关键算法与工程守卫 |
| --- | --- | --- |
| **Tripo 3.5 接入与云端桥** | `tripo_v35.py`, `tripo_v35_adapter.py` | 无依赖 Tripo v3 CLI、密钥正则脱敏、SHA-256 账本校验、`Scene.graph` 节点保留、`auto_size` 米→毫米缩放、P2 四边面识别 |
| **0–2. 诊断、预处理与对齐** | `diagnostics.py`, `preprocess.py`, `alignment.py` | `350k` 采样诊断、CSR 连通统计、`25k` 有界距离代理、多部件 C++ 精确布尔并集、找正置平与 Nelder-Mead 双边对称 |
| **3–4. 去噪、基元与部件** | `denoising.py`, `primitives.py`, `parts.py` | 尺度感知 + 消逝脊线各向异性滤波（`>320k` 2-hop + 双频 `--micro-detail`）、`GlobFit` 解析约束、凹凸感知与 H3.5 原生分件 |
| **5. 工程抽壳与审校** | `engineering.py`, `blender_backend.py` | `open_bottom` SDF、中轴半径自适应变壁 `--adaptive-wall`、双连续连通 `--infill-lattice gyroid` 晶格+上下泄流廊、`prune_trapped_internal_cavities` |
| **5B. 3D 打印摆盘与切片** | `print_profiles.py`, `print_optimizer.py` | `bambu_x1c`/`bambu_a1_mini`/`sla_resin`/`sls_nylon`、`PAHT_CF`/`PPS_CF`/`@BBL A1M` 兼容校验、`45°`/`58°` 防断裂倾斜、拓竹离线切片 |
| **5C. DFA 多部件机械装配** | `assembly.py` | 功能分割、局部衣领枝干切、3D 凹谷谐波马鞍切缝（`--seam-mode curved_valley`）与体积拆件、4 类连接件、扫掠验真与 DBG STEP |
| **5D. 工厂注塑与双色包胶** | `mold_profiles.py`, `overmolding.py`, `draft_mold.py`, `parting_line.py`, `injection_dfm.py`, `packaging.py`, `factory_pipeline.py` | 双锥 B 面真拔模、滑块与锁模吨位、`pull_axis` 同步、非凸分模+3D止口、消肉筋/火山口螺丝柱/自由臂卡扣、2K `TPE_65A`/`TPU_85A`/`TPV_70A` 软胶握柄+盲孔锚柱 |
| **6–7. 导出、工程图与 QA** | `cad_exporter.py`, `drawing_2d.py`, `parametric_export.py`, `exporters.py`, `visual_qa.py`, `reporting.py` | 3 级 OCCT STEP（`g2_subd` Catmull-Clark SubD / `c0_pn` Bezier NURBS）+ CadQuery、`HLRBRep_Algo` JIS/ISO A3 矢量图、Cycles PBR + `COLOR_0` 烘焙、Clay/Zebra QA |

---

## CLI 命令行与预设参数

### 内置预设（`--preset`）
`auto`、`hard-surface`、`hybrid`、`organic`、`print-ready`、`cad-ready`、`tripo-h35`、`tripo-h35-parts`、`tripo-p2-quad`。

### 常用指令示例（`ai-3d-to-cad` / `tripo-prod` 等效）

```bash
# 0. 无头调用 Tripo 3.5 生成 / 云端后处理 / 任务状态与下载（支持 --dry-run 与 --then 下游流水线）
ai-3d-to-cad generate --mode multiview --front front.png --back back.png --recipe portfolio --dry-run
ai-3d-to-cad generate --mode image --image lamp.png --recipe parts --task-json lamp.task.json -o lamp_h35.glb --then assemble --then-printer bambu_x1c
ai-3d-to-cad cloud-post convert --task-id <TASK_ID> --format 3MF --flatten-bottom --pivot-to-center-bottom -o print_ready.3mf --then preview
ai-3d-to-cad task download <TASK_ID> -o downloaded.glb --then optimize --then-preset tripo-h35

# 1. Blender 5.3 Workbench 四向灰模快速审图（支持 .glb/.stl/.obj/.3mf 多部件场景树）
ai-3d-to-cad preview path/to/model_h35.glb -o out/preview

# 2. 任意 AI 模型拓扑诊断与 Tripo 3.5 元数据检查
ai-3d-to-cad diagnose path/to/model.glb --tripo-task-json path/to/tripo-task.json

# 3. 7 阶段重整 -> G2 SubD NURBS STEP + 消逝脊线与双频微肌理保真 + 渲染 GLB/BLEND
ai-3d-to-cad optimize product.glb -o out/opt --preset organic --nurbs-continuity g2_subd --micro-detail 0.45 --preserve-textures auto --exports glb,stl,step,blend

# 4. 3D 打印摆盘 + 中轴变壁抽壳 + 自支撑连通 Gyroid TPMS 晶格与拓竹离线切片
ai-3d-to-cad print-opt figure.glb -o out/print --preset organic --printer bambu_a1_mini --material PLA --target-height-mm 180 --shell-wall-mm 2.6 --adaptive-wall --infill-lattice gyroid --wall-loops 4

# 5. DFA 多部件拆装（支持平面、局部枝干或 3D 凹谷谐波马鞍分件 -> STEP 与拓竹切片）
ai-3d-to-cad assemble sculpture.glb -o out/asm --strategy auto --seam-mode curved_valley --printer bambu_a1_mini --material PLA --joint-type auto

# 6. 工厂注塑外壳 + 双色软胶包胶（2K TPE_65A 握柄让位 + 盲孔机械锚柱）-> 多实体 STEP 与 JIS 图纸
ai-3d-to-cad factory-dfm grip_housing.glb -o out/factory --material PC_ABS --wall-mm 2.4 --pull-axis z --parting-mode nonplanar --overmold-grip --overmold-material TPE_65A --overmold-depth-mm 0.9

# 7. 运行内建基准测试集
ai-3d-to-cad benchmark --suite synthetic
ai-3d-to-cad benchmark --suite assembly
ai-3d-to-cad benchmark --suite factory
ai-3d-to-cad benchmark --suite high-complexity
ai-3d-to-cad benchmark --suite organic
ai-3d-to-cad benchmark --suite real-stress --input-dir path/to/tripo_inputs
```

### 按产品结构拆件（v1.2 开发版）

未知类别可直接批量分件。每个模型独立输出原位毫米 STL、彩色 `assembled.glb` 和 `split.json`，不添加接头。批次结果见 `batch_report.json`。已存在的子目录保留，新结果使用序号后缀。

```bash
ai-3d-to-cad split case.stl tool.glb lamp.obj -o out/parts
ai-3d-to-cad split case.stl -o out/pair --input-units mm --target-parts 2
ai-3d-to-cad assemble tool.glb -o out/assembly --target-parts 3 --no-slice
ai-3d-to-cad factory-dfm tool.glb -o out/review --product-type auto
```

- 自动模式优先保留原生节点和分离实体。原生件重叠时，按输入顺序保留共有材料。无节点的实体按体积从大到小处理。单体沿主轴、主要平面法向和坐标轴扫描凹槽、收颈和台阶。证据不足时保留整件。
- 已知件数时，`--target-parts` 会补充兼顾切口面积和体积平衡的几何切面。`--max-parts` 默认 8，仅限制新增分件，已有实体不会为了凑数而合并。目标未达时保留输出，命令以非零状态结束。打印模式还可能因热床尺寸继续分件。
- 查看 `auto_plan.source` 和 `cuts`。切面方程为 `normal · point = offset_mm`，坐标基于预处理后的毫米网格。`requested` 表示按件数补切。`volume_delta_mm3` 相对于预处理、去重后的实体计算。原始网格缩放、修复和微小碎屑过滤见 `auto_plan.preprocess`。孤立小配件、盲孔和一体成型台阶需要复核。仅靠几何无法保证识别屏幕、受力件或装配功能。

`assemble` 默认自动分件，`--product-type generic` 可使用原几何规划器。`factory-dfm` 默认保留原注塑外壳流程，指定 `auto` 可逐件分析。已有 15 类生产规则仍可显式指定，预处理后按毫米、XY 居中、+Z 朝上处理。用 `assemble --help` 查看类别。

```bash
ai-3d-to-cad assemble headphones.glb -o out/bom --product-type over_ear_headphones --target-max-dim-mm 195 --no-slice
ai-3d-to-cad assemble headphones.glb -o out/print --product-type over_ear_headphones --target-max-dim-mm 195 --split-intent print --printer bambu_a1_mini
ai-3d-to-cad factory-dfm headphones.glb -o out/tooling --product-type over_ear_headphones --target-max-dim-mm 195
```

- 默认的 `production` 按生产结构拆件，耳机保留整根头梁、两只耳壳和两只耳垫。`print` 会考虑实际摆放方向和热床余量，只对放不下的零件追加切缝。`--no-build-volume-split` 禁止追加切缝。达到 `--max-parts` 后应查看 `all_fit_bed`。实际盘数以切片结果为准。
- `assembly_bom.json` 中的 `semantic_fallback` 和 `semantic_notes` 说明是否回退及原因。`split_volume_delta_mm3` 记录拆件总体积与输入网格的差值，在添加接头和留隙之前计算。STL 另做坐标舍入和顶点合并后的回读检查。STEP 实体允许使用简化曲面。
- `factory_dfm_report.json` 分列外壳组、单件和外购耳垫。各外壳组分别检查碰撞，材料建议和拔模估算仍需工程复核。检查值为 `null` 表示该项未执行。

### Python API 调用示例

```python
from tripo_prod import get_preset_config, optimize_tripo_model

cfg = get_preset_config("tripo-h35", target_height_mm=160.0, exports=("glb", "stl", "step"))
result = optimize_tripo_model("model.glb", out_dir="out/api_run", config=cfg, preset="tripo-h35")
print(result.files, result.report["stage5_engineering"]["watertight"])
```

---

## 实测基准表现

### 1. 工厂注塑 DFM 4 场景全量测试（`benchmarks/factory_dfm_suite.py`）

4 个典型外壳与雕塑案例全部通过（`all_watertight=True`、`all_single_component=True`、`max_collision_mm3=0.0`、`packaging_collision_free=True`、3D 扫掠止口激活 **4/4**、STEP 有效且输出上下壳 JIS 第三角法 A3 矢量工程图与 `DETAIL B`）：

| 场景 | 材料 / 壁厚 / 锁模吨位 | A/B 面零拔模比例优化 | 内部堆叠、3D 止口与注塑结构 | 分模方式 / 参数化层级 | STEP 与 2D 图纸产物 |
| --- | --- | --- | --- | --- | --- |
| `smart_speaker_enclosure` | `PC_ABS` / `2.20 mm` / **`47.87 TON`** | A 面 `67.6% → 2.1% / 1.2%`；B 面降至 `5.2% / 17.5%`；滑块合并且减至 `18` 个 | `2` 内部器件（`0.0 mm³` 干涉），`4` PCB 柱、`2` 端口，**止口=ON**（`323 mm³` 公舌），`26` 筋（`20` 消肉孔），`4×` M2.5 火山柱，`4×` 自由臂卡扣 | `silhouette`（`ΔZ=1.46 mm`），`v_groove` / `hybrid_organic_parametric_dfm` | `3` 个 STEP 实体，`2×` JIS A3（`PDF/SVG/DXF/PNG` + `DETAIL B`） |
| `organic_handheld_controller` | `ABS` / `2.20 mm` / **`34.75 TON`** | A 面 `1.0% → 1.8% / 1.1%`；B 面 `32.8% / 24.9%`；`16` 个滑块/斜顶 | `2` 内部器件（`0.0 mm³` 干涉），`4` 柱、`2` 端口，**止口=ON**（`277 mm³` 公舌），`18` 筋（`20` 消肉孔），`4×` M2.5 柱，自由臂卡扣（应变 `2.125%`） | `silhouette`（`ΔZ=12.13 mm`），`v_groove` / `hybrid_organic_parametric_dfm` | `3` 个 STEP 实体，`2×` JIS A3（`PDF/SVG/DXF/PNG` + `DETAIL B`） |
| `ergonomic_vessel_injection` | `PP` / `2.50 mm` / **`54.08 TON`** | A 面 `11.6% → 28.8% / 1.5%`；B 面降至 `15.7% / 3.1%` | 闭合中空 PP 上下壳，**止口=ON**（`557 mm³` 公舌，`0.0 mm³` 干涉） | `planar`（`z=69.12 mm`），`step_offset` / **`native_analytical_revolved`** | **`2` 个解析旋转 STEP 实体**，**原生 `ocp_hlr` 矢量 A3 图纸** + `DETAIL B` |
| 实测有机雕塑壳体参考 | `ABS` / `2.20 mm` / **`67.98 TON`** | A 面 `1.7% → 1.8% / 2.4%`；B 面 `6.6% / 8.0%`；滑块收敛至 `50` 组 | 中空闭合壳，**止口=ON**（母槽切削 `35.7 mm³`），`28` 加强筋（`25` 消肉孔） | `silhouette`（`ΔZ=30.85 mm`），`v_groove` / `hybrid_organic_parametric_dfm` | `1` STEP 实体 + 壳体，`2×` JIS A3（`PDF/SVG/DXF/PNG` + `DETAIL B`） |

### 2. 3D 打印与 DFA 多部件拆装 5 场景全量测试（`benchmarks/production_assembly_suite.py`）

全流程通过**拓竹 Bambu Studio CLI 离线实切**（`outside_bed=False`）与 OpenCascade `BRepCheck_Analyzer` 校验：

| 场景 | 拆分部件数 / 策略 | 连接件类型 | 干涉 / 装配扫掠 | 多实体 STEP 校验 | 拓竹 X1C 真实 `.gcode.3mf` |
| --- | --- | --- | --- | --- | --- |
| `smart_speaker_dock` | `2`（顶盖肩部） | `screw_boss`（2× M3 + 防呆销） | `0.0 mm³` / `PASS` | `2` 实体（有效） | `1` 盘，`14.68 MB`，`442` 层，`253.98 g`，`~6.1 h`，`outside_bed=False` |
| `ergonomic_vessel`（`3 mm` 抽壳） | `2`（颈部过渡） | `rabbet_lip`（2.5 mm 阶梯止口） | `0.0 mm³` / `PASS` | `2` 实体（有效） | `1` 盘，`34.92 MB`，`615` 层，`157.78 g`，`~4.2 h`，`outside_bed=False` |
| `cantilever_stool`（`0.55×` X1C） | `5`（座面 + 4 腿） | `4× dowel_keyed`（D 形榫） | `0.0 mm³` / `PASS` | `5` 全尺寸实体（有效） | `2` 盘，`39.35 MB`，`109` 层，`347.64 g`，`~12.4 h`，`outside_bed=False` |
| `200 mm` 中空雕塑打印件 | `1`（自动摆盘支撑降 `-33.2%`） | 单件抽壳（`3.07 mm` 壁厚） | `—` | `—` | `1` 盘，`86.57 MB`，`993` 层，`171.76 g`，`~7.3 h`，`outside_bed=False` |
| `260 mm` 50 万面实测椅 | `4`（功能 + 热床超限拆分） | `3× dowel_keyed` | `6.4e-14 mm³` / `PASS` | `3` 实体 + `1` 壳体（有效） | `3` 盘，`146.86 MB`，`1,189` 层，`1,008.34 g`，`~35.7 h`，`outside_bed=False` |

### 3. 高复杂度拓扑与闭环装配 5 场景测试（`benchmarks/high_complexity_suite.py`，v0.7.0）

针对多分支超限、闭环框架、Genus≥1 通孔止口、多层拱桥、封闭死腔及多圆柱孔等高复杂度产物进行离线定量验收（`ai-3d-to-cad benchmark --suite high-complexity`）：

| 场景 | 验证核心难点 | 实测输出指标（`high_complexity_summary.json`） |
| --- | --- | --- |
| `quad_arm_drone_frame` | 局部衣领切断分支拆件（`split_solid_localized`） | 拆为 `3` 件（检出 `6` 处局部枝颈），`collision_free=True`、`all_sweeps_pass=True`、`deadlock_free=True`、`step_valid=True` |
| `closed_loop_portal_gantry` | 闭环 4 件多轴平行接口合成 + DBG 装配序列化 | `4` 件/`4` 接口，`deadlock_free=True`、`3` 级装配波次（`order=[0, 1, 2, 3]`）、`step_valid=True` |
| `bridged_kettle_housing` | 多层拱桥保留拔模重建 + Genus≥1 内孔封口止口 | `genus=1`、`multi_bridge_preserved=True`、`inner_shutoff_loops_applied=1`、`reveal_inner_loops=1`、`post_lip_overlap_mm3=0.0` |
| `dual_chamber_acoustic_horn` | SLA/SLS 封闭死腔检测与回填封印（`prune_trapped_internal_cavities`） | 精准封印 `1` 个不可排液封闭上腔（`15,487.01 mm³`），剩余死腔 `0`、`watertight=True`、有效抽壳减重 `21.23%` |
| `multi_bore_actuator_manifold` | `2a-cyl` 圆柱孔恢复、`parallel_cyl_axis_snaps` 与 `denoise_parts_seam_locked` | 检出 `2` 个解析圆柱孔、`1` 次平行轴自动对齐、接缝锁死 `181` 顶点（零间隙漂移）、`step_valid=True` |

### 4. 有机曲面与 Class-A 造型 5 场景测试（`benchmarks/organic_surface_suite.py`，v0.8.0）

全面评测 Catmull-Clark SubD $G^2/G^1$ 光顺曲面 STEP、消逝脊线与双频微肌理滤波、3D 凹谷谐波马鞍拆缝、自适应变壁 + 连通 Gyroid TPMS 晶格抽壳及双色 TPE 软胶包胶与盲孔锚柱（`ai-3d-to-cad benchmark --suite organic`）：

| 场景 | 验证核心特性 | 实测输出指标（`organic_surface_summary.json`） |
| --- | --- | --- |
| `class_a_subd_nurbs_torus` | Catmull-Clark $G^2/G^1$ SubD Bezier NURBS STEP（`_compute_catmull_clark_subd_bezier_nets`） | **`100.0%`** 规则 $G^2$ 四边面，平滑跨边法向跳变从 **`0.291° → 0.00°`**，`max_c0_gap_mm=0.0`，导出 **`828`** 张 BSpline STEP 曲面（`step_valid=True`） |
| `fading_ridge_micro_handle` | 曲率各向异性消逝特征脊线保护 + 双频高反差表面纹理回注 | 精确锁定 **`28`** 个消逝特征脊线顶点，`micro_detail_strength=0.65`，`mean_vertex_disp_mm=0.4333`，法向噪声下降 **`24.92%`** |
| `curved_valley_sculpture` | 3D 凹谷自适应谐波马鞍曲面拆件（`--seam-mode curved_valley`） | 拆为 **`2`** 件带波浪贴合 D 形防呆销部件，`collision_free=True`，`max_collision_mm3=9.32e-18`，`step_valid=True` |
| `adaptive_gyroid_vessel` | 中轴半径自适应变壁厚 + 单连通自支撑 Gyroid TPMS + 顶底泄流廊 | 变壁范围 **`1.872–3.77 mm`**、单连通水密体（`connected_components=1`）、省料减重 **`64.2%`**、`watertight=True` |
| `overmold_2k_ergo_grip` | 2K 双色 `TPE_65A` 软胶包胶让位 + 防穿刺盲孔锚柱（`synthesize_2k_overmold_grip`） | 生成 **`2`** 块 TPE 软胶垫片（预估质量 `4.94 g`）与 **`6`** 根盲孔咬合锚柱，`max_tpe_collision_mm3=0.0`，**`4`** 个 STEP 实体全部水密无干涉 |

### 5. 真实 Nano Banana → Tripo 8 款形态 32 项工程压力审计（`benchmarks/real_world_stress_suite.py`，v1.0.0）

通过 Nano Banana 生成 8 类差异化工业造型图并输入真实 Tripo 模型（`390k–502k` 三角面，涵盖硬表面工具、细长悬臂灯具、不对称渐变曲面、薄壳安全帽、双立柱机箱、深凹动物雕塑、分离双岛悬空构型与回转体玩具），对四大下游流水线展开全量高压验收（`ai-3d-to-cad benchmark --suite real-stress`），达成 **32/32 全通过**（Track A 8/8 闭合 STEP、**Track C 8/8 全数通过热床约束且 `deadlock_free=True` / `collision_free=True`**、Track D 8/8 有效 STEP 且立式器皿不侧翻/无双层嵌套壁）：

| 实测原型（原始面数） | Track A（`optimize` + STEP） | Track B（`print-opt` / Gyroid / 拓竹切片） | Track C（`assemble` + DFA + STEP） | Track D（`factory-dfm` + STEP + 图纸） | `v1.0.0` 关键升级/修复 |
| --- | --- | --- | --- | --- | --- |
| `01_cordless_ergo_drill`（`496k`） | `53.1s`，`hybrid`，`sym=True`，`pn_quad_nurbs`，`closed=True` | `15.8s`，`wt=True`，减重 **`-78.27%`** | **`14.2s`**，**`4` 件（`X=0` 蚌壳对开 + `3× D-pin`）**，**`fit=True`**，**`dl=True`**，`col=3.0e-15`，`3` 实体 STEP | `193.2s`，**`pull=+X`**，`3` 滑块，`28` 筋，`2K TPE=True`（碳灰实体渲染），`6` STEP | `X=0` 蚌壳对剖攻克闭环手柄 **`deadlock_free=True`**；QA 实显碳灰 2K 软胶 |
| `02_cantilever_gooseneck_lamp`（`483k`） | `61.6s`，`hybrid`，`sym=True`，`pn_quad_nurbs`，`closed=True` | **`11.4s`**，**`gyroid=True`**，`-41.93%` | `22.0s`，`7` 件（`6× D-pin`），`fit=True`，`dl=True`，`col=0.0`，`7` STEP (`OK`) | `54.7s`，`pull=+X`，**`sdf_cached` 保悬臂外形**，`9` 滑块，`28` 筋，`3` 柱，`2` STEP | 自动保住悬臂跨越外形（`organic_slider_mold_a_surface_preserved`） |
| `03_class_a_aroma_diffuser`（`390k`） | `47.6s`，`organic`，**`sym=False`（保双扩香孔+S 脊线）**，`NNI -11.0%`，`2,458` 面 $G^2$ SubD，`closed=True` | **`52.9s`**，**`gyroid=True`**，`-37.42%`，**拓竹 X1C 实切 OK** | **`10.1s`**，**`2` 件（腰线平分 + 360° `rabbet_lip`）**，`fit=True`，`dl=True`，**`col=0.0`**，`2` STEP | **`65.3s`**，**`pull=+Z` 立式**，**单壁 `2.2 mm`（`prehollowed_sealed` + 还原顶孔）**，`8` 滑块，`4` STEP | 根治双层俄罗斯套娃壳壁、消除顶部 `1.4 mm` 虚假热图并保住顶孔；中空器皿改 360° 子母止口 |
| `04_real_shared_helmet`（`501k`） | `65.7s`，`organic`，`sym=True`，`pn_quad_nurbs`，`closed=True` | `15.8s`，`wt=True`，减重 **`-88.32%`** | `29.5s`，`5` 件（**风镜拱分缝 + `4× D-pin`**），**`fit=True`**，**`dl=True`**，`5` STEP | `107.6s`，`pull=+Z`，`4` 滑块，`14` 筋，`4` 柱，**`2` 实体 STEP** | 竖直直纹风镜拱分缝（`dw/dZ=0` 零 T 口死锁）+ `4.6k` 面光滑 STEP |
| `05_real_docking_station`（`502k`） | `148.1s`，`hybrid`，`82.4%` 解析，**逐体解析+`1,206` BSpline `closed=True`**\* | `17.8s`，`wt=True`，减重 **`-79.59%`** | **`39.3s`**，`7` 件（`4× D-pin`），`fit=True`，**`dl=True`**，**`col=6.5e-14`**，`7` STEP (`OK`) | `254.6s`，`pull=+Z`，**双立柱完整保留**，`9` 滑块，`28` 筋，**`4` 实体 STEP** | 碎片回并严格差集与硬表面平口守卫（`col=0.0`）+ 多实体混合 B-Rep STEP |
| `06_real_jade_frog`（`495k`） | `78.2s`，`organic`，`sym=True`，`pn_quad_nurbs`，`closed=True` | **`24.4s`**，**`gyroid=True`**，`-63.03%` | `5.2s`，`1` 件，`fit=True`，`dl=True`，`col=0.0`，`1` STEP (`OK`) | **`153.2s`**，`pull=+Z`，**`sdf_cached` 原雕塑 A 面零方化**，`14` 滑块，`multi_bridge=True`，`2` STEP | 强倒扣玉蛙眼鼻四肢雕塑完整保真（不再 2.5D 方柱挤出），`22k` 丝滑审图 |
| `07_real_floating_baby`（`491k`） | `107.6s`，`hybrid`，**`sym=False`**，`closed=True`\* | `17.5s`，**保留 2 孤岛**，`wt=True`，`-39.94%` | `37.9s`，`3` 件（`1× D-pin`），`fit=True`，`dl=True`，`col=2.9e-15`，`3` STEP (`OK`) | `60.3s`，`pull=+Z`，`2` 滑块，`14` 筋，`1` 柱，`col=0.0`，`2` 实体 STEP | 完整保留分离双岛有机造型 & 多壳闭合 B-Rep STEP 导出 |
| `08_real_cat_tumbler`（`501k`） | `79.6s`，`organic`，**`sym=False`（保 90° 按键）**，`NNI -36.3%`，**`0.63%` 解析**，**`1,654` $G^2$ SubD**，`closed=True` | `166.7s`，**`gyroid=True`**，`-67.79%`，**拓竹 X1C 实切 OK** | `13.9s`，`2` 件（**沿 `Z=77.6 mm` 原生赤道槽劈分 + D-pin**），`fit=True`，`dl=True`，**`col=5.4e-15`**，`2` STEP | `128.1s`，**`pull=+Z` 立式**，`3` 滑块，`28` 筋，`4` STEP (`OK`) | 消除腰部疹点环带；SubD NURBS STEP 保住按键与赤道槽；沿原生槽缝无痕分件 |

*\*注：当模型解析基元面积占比 `< 85%` 时，`05_real_docking_station`（`82.41%`）与 `07_real_floating_baby`（`26.73%`）通过 `analytical_hybrid` 路径将逐体解析平面与光顺 NURBS 曲面缝合为全闭合多体 B-Rep STEP；解析占比 `>= 85%` 的硬表面 CAD 装配体仍保留精确解析 `plane`/`cylinder` 曲面。*

#### Wave-2 超密 Tripo 3.5（`H3.5`，`478 万–500 万`原始三角面）压力审计（`v1.1.0` —— 两轮累计 `16` 款真机 / `64/64` 轨全通过）

进一步对 8 款 `4.78M–5.00M` 面高亏格（`genus=8`）Tripo 3.5 `H3.5` 新建实测模型（`09..16`）施加全链路四轨高压验收，达成 **`32/32` 全通过**（Track A **8/8 `is_closed_solid=True` 且 `nni_reduction_pct >= 0`**、Track C **8/8 热床容纳/零死锁/零干涉且 `step_solids == parts_count`**、Track D **8/8 合法 STEP 且电子堆叠外凸 `0.0000 mm³`**）：

| 实测原型（原始面数） | Track A（`optimize` + STEP） | Track B（`print-opt` / 切片） | Track C（`assemble` + DFA + STEP） | Track D（`factory-dfm` + STEP + 图纸） | `v1.1.0` 关键升级/修复 |
| --- | --- | --- | --- | --- | --- |
| `09_over_ear_headphones`（`495 万`） | `298.7s`，`hybrid`，`sym=True`，`nni=-16.5%`，`closed=True` | `17.1s`，`wt=True`，减重 `-67.9%` | **`17.4s`**，**`2` 件（`X=0` 头梁跨拱劈分 + D-pin）**，`fit=True`，`dl=True`，`col=0.0`，**`2` STEP** | `251.7s`，**`pull=+Y`（`[0,1,0]`）**，`sdf_cached`，`12` 滑块，`28` 筋，`4` 柱，`2` STEP | 顶拱桥区采样（`0.93–0.95`）+ 扁平头戴 `±Y` 蚌壳开模 |
| `10_desktop_dac_controller`（`478 万`） | **`117.2s`**，`hard-surface`，`sym=False`，`nni=-26.9%`，**`2,231` $G^2$ SubD**，**`closed=True`** | `8.7s`，`fits=True`，`wt=True`，`-87.8%` | `19.0s`，`2` 件（`D-pin`），`fit=True`，`dl=True`，`col=0.0`，`2` STEP | `150.8s`，`pull=+Z`，`dual_cone`，`2` 滑块，`24` 筋，**`pkg_free=True`（外凸 `0.0 mm³`）**，`4` STEP | 斜坡多孔机身闭合 STEP + 三层正交双朝向 `polylabel` 18650 零穿透避让 |
| `11_finned_espresso_maker`（`488 万`） | **`126.0s`**，`hybrid`，`sym=True`，`nni=-24.6%`，`closed=True` | `37.9s`，`wt=True`，减重 `-89.4%` | **`78.9s`**，**`7` 件（`6× D-pin`）**，`fit=True`，`dl=True`，`col=5.7e-13`，**`7/7` STEP** | `203.4s`，`pull=+X`，`sdf_cached`，`18` 滑块，`28` 筋，`pkg_free=True`，`4` STEP | 无条件 `<3k` 面 VTK 代理闭合直通（`7/7` STEP）+ 局部凸枝防吞并拆分 |
| `12_hollow_ring_hair_dryer`（`489 万`） | `201.7s`，`hybrid`，`sym=True`，**`nni=-11.0%`**，`74.9%` 解析，`closed=True` | `8.3s`，`wt=True`，减重 `-72.6%` | `7.5s`，`2` 件（`D-pin`），`fit=True`，`dl=True`，`col=0.0`，`2` STEP | `95.6s`，`pull=+Z`，`dual_cone`，`9` 滑块，`22` 筋，`om=1p`，`pkg_free=True`，`5` STEP | 去噪中段 NNI 不恶化回退守卫 + 严控 `Step 2a` 非硬表面小面片过度拟合 |
| `13_handheld_gaming_console`（`500 万`） | **`303.1s`**，`hard-surface`，**`sym=False`（保 `-Y` 屏与非对称摇杆）**，`nni=-25.7%`，`closed=True`\*\* | `13.4s`，`wt=True`，减重 `-69.8%` | `87.2s`，`2` 件（`D-pin`），`fit=True`，`dl=True`，`col=1.0e-17`，`2` STEP | **`356.1s`**，**`pull=+Y` 蚌壳**，`dual_cone`，`6` 滑块，**`om=2` 两侧 TPE 握把**，`pkg_free=True`，`6` STEP | 薄板 `-Y` 正面朝向 + `p99.8` 尖峰保真、`±Y` 蚌壳、两侧 2K 包胶与外引清晰 `WALL` 标注 |
| `14_perforated_lattice_lamp`（`491 万`） | `174.3s`，`organic`，`sym=False`，**`nni=-7.4%`**，`closed=True`，`stable=True` | `13.8s`，`wt=True`，`-44.6%`（超 `180 mm` 床未切） | `65.8s`，`2` 件（`D-pin`），`fit=True`，`dl=True`，`col=0.0`，`2` STEP | **`191.6s`**，**`pull=+Z` 立式**，`sdf_cached`，`15` 滑块，`28` 筋，**`boss=0`（内缩分模域守卫）**，`2` STEP | 自由曲面边界 6 环羽化 + 多孔立式器皿 `+Z` 锁定 + 腐蚀多边形内螺柱防外漏 |
| `15_gooseneck_electric_kettle`（`492 万`） | `180.0s`，`hybrid`，`sym=False`，`nni=-8.4%`，`closed=True`，**`stable=True`** | `17.1s`，`wt=True`，减重 `-85.4%` | `86.2s`，`5` 件（`4× D-pin`），`fit=True`，`dl=True`，`col=1.7e-15`，`5` STEP | `151.5s`，`pull=+Z`，`sdf_cached`（`ΔZ=76.1 mm` 阻尼浪线），`12` 滑块，`28` 筋，`4` 柱，`2` STEP | 微斜圆环底座 Z 带宽容稳态校准（`stable=True`）+ 剪影分模浪线阻尼限幅 |
| `16_tws_charging_case_open`（`494 万`） | `117.9s`，`hybrid`，`sym=True`，`nni=-15.0%`，`closed=True`，`stable=True` | `14.5s`，`fits=True`，`wt=True`，`-65.5%`，**拓竹实切 OK** | **`9.9s`**，**`2` 件（水平腰线平分 + `D-pin`）**，`fit=True`，`dl=True`，`col=0.0`，**`2/2` STEP** | `54.5s`，`pull=+Z`，`dual_cone`，`11` 滑块，`12` 筋，**`4` 柱**，**`pkg_free=True`（外凸 `0.0 mm³`）**，`3` STEP | 可放床功能壳体水平对剖 + 双耳机仓底下方精准 `polylabel` 无穿透 PCB 堆叠 |

*\*\*注：`13_handheld_gaming_console` 底部带有弧形双握把凸起，物理自然静置微倾（`standing_stable=False`）符合手柄结构；`14_perforated_lattice_lamp` 高度 `185.0 mm` 超过拓竹 A1 mini 180 mm 成型高度（`exceeds_build_volume_requires_assembly_split`），经 Track C 一键一分为二后即可全件平铺打印。*

---

## 诚实工程边界（v1.1.0）

- **不包含 Moldflow 热流道仿真与结构 FEA**：浇口位置优化、熔接线热强度、冷却水路、翘曲预测及疲劳寿命仍需在开钢模前使用专业模流与有限元软件评审；开钢模前同样必须执行实物 T1 试模。
- **`factory-dfm` 面向单一合并外壳**：`assemble` 已完整支持 H3.5 原生多部件 GLB、接缝锁死协同去噪、局部衣领枝干拆分、U 形头梁顶拱劈分与可放床功能对剖、全局 3D 有机马鞍/拱罩曲面分件、原生赤道特征槽劈分、双侧闭环 `X=0` 蚌壳对开与 DBG 波次调度，但 `factory-dfm` 仍对单个闭合壳体（含预掏空开放腔体的单壁标准化与顶孔保真、多立柱底座、Genus≥1 内孔封口止口、多层宏观跨桥、内缩腐蚀多边形螺柱防外漏、零穿透曲面电子堆叠与可选 2K TPE/TPU/TPV 双色包胶垫片）执行上下双片模拆分；多件独立注塑件需逐件运行 `factory-dfm`。
- **强倒扣有机雕塑与 16 模型实测边界记录**：当有机雕塑存在大面积深倒扣（`undercut_pct >= 14%`、解析占比 `< 40%` 且直拔重构会导致 `> 3 mm` 变形，如 `02`/`03`/`06`/`14`/`15`）时，`factory-dfm` 自动启用 `organic_slider_mold_a_surface_preserved` 策略完整保留原始有机 A 面造型，并通过 `SDFVolumeCache` 内部抽壳后自动聚类输出 `side_slider` / `angled_lifter` 滑块斜顶数据供开模评审。在累计 **16 款真机原型（`64/64` 项全通过，涵盖 478 万–500 万面 Tripo H3.5 极限压测）** 中，**全部 16/16 模型 Track C 达成 `deadlock_free=True`、`collision_free=True` 与 `step_solids == parts_count`，Track D 达成 100% 电子堆叠外部零突出（`0.0000 mm³`）**，而超大尺寸模型（`01`/`02`/`04`/`05`/`09`/`11`/`12`/`13`/`14`/`15`）需经 Track C 自动拆件后方可纳入拓竹 A1 mini 180 mm 成型腔。
- **离线实机与云端边界**：`73/73` 回归测试全部在本地离线真机运行通过（包含 Blender 5.3 Cycles / Workbench 与 Bambu Studio X1C / `@BBL A1M` 实切）；云端 `generate` / `cloud-post` / `task` 使用 `--dry-run` 与本地 mock 验真，不消耗付费 Tripo API 积分。

---

## 单元测试与回归验证

```bash
python -u tests/test_tripo_v35_cli.py
python -u tests/test_tripo_v35_adaptation.py
python -u tests/test_pipeline_stages.py
python -u tests/test_print_and_assembly.py
python -u tests/test_factory_dfm.py
python -u tests/test_high_complexity_v07.py
python -u tests/test_organic_v08.py
python -u tests/test_real_stress_v09.py
python -u tests/test_real_stress_v11.py
python -m tests.test_product_split_v12
python -m tests.test_product_print_intent
python -m tests.test_product_dfm_flags
```

v1.1.0 基线包含 **73 项离线测试**（`7 + 14 + 9 + 6 + 9 + 6 + 6 + 11 + 5`）：Tripo v3 CLI 规则守卫与密钥脱敏、`tripo-task.json` SHA-256 指纹匹配与 7 天过期校验、`auto_size` 米→毫米缩放、多部件 GLB 精确 C++ 布尔并集与空气隙桥接销、局部衣领与 U 形头梁顶拱/小壳水平中缝/全局 3D 有机马鞍与风镜拱曲面拆分（`--seam-mode auto`）、360° 原生赤道槽直劈与中空器皿同心子母止口、`X=0` 闭环蚌壳拆分（16/16 零死锁）、`p99.8` 局部按键/扩香孔尾部非对称守护与薄板 `-Y` 正面朝向优选、非旋转体 `SURFACE_OF_REVOLUTION` 拒绝、微斜圆环底座稳定校准与 `<2800` 面 1:1 拓扑闭合解析 STEP、平底坐立器皿 `+Z` / 扁平机身 `±Y` 蚌壳开模与预掏空开放腔单壁 DFM 标准化、腐蚀分模多边形内螺柱防外漏与三层正交双向 `polylabel` 零穿透电子堆叠、闭环 4 件 DBG 防死锁装配排序、`Genus >= 1` 内孔止口与强倒扣雕塑 A 面保留（`organic_slider_mold_a_surface_preserved`）、`prune_trapped_internal_cavities` 封闭死腔封印、C++ VTK 模板实体体素化（`vtk_voxelize_solid`）、多立柱/多孤岛 DFM 完整保留与 `<3k` 面无条件 VTK STEP 代理直通、局部 Z 刀防砍伤悬臂灯罩、降跨度拆床与延迟构树碰撞检测、宏观亏格过滤与高大工具侧躺摆盘、中轴半径变壁与单连通 Gyroid TPMS 晶格、2K TPE/TPU/TPV 双色软胶包胶（两侧控制台翼垫与盲孔锚柱）、`2a-cyl` 圆柱孔子面恢复、Catmull-Clark $G^2/G^1$ SubD Bezier STEP 连续性审计与 NNI 防恶化去噪、Blender 5.3 四通道 PBR 与 `COLOR_0` 顶点色重烘焙、`.3mf` 四视图 `preview`、超密网格 `25k`/`40k` 代理加速、`T_full` 摆盘与细颈防断裂倾斜、`@BBL A1M` 切片与硬件相容性拦截、薄壁盲孔护栏、PCB 正交轴保真、非 Z 轴开模 `PackagingSpec` 同步旋转及外引不重叠 `"WALL t="` 工程下标。

---

## 开源协议

本项目基于 [MIT License](LICENSE) 开源。欢迎通过 [CONTRIBUTING.md](CONTRIBUTING.md) 提交 PR 或在 Issues 中交流，版本演进详情请见 [CHANGELOG.md](CHANGELOG.md)。
