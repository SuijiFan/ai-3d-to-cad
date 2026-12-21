# 命令、模块与外部工具

[返回首页](../README_CN.md) · [表面修复](SURFACE_REPAIR.md) · [AI 分件](AI_DESIGN.md) · [工厂评审](FACTORY_REVIEW.md)

下文各条命令独立使用。请先替换文件名、尺寸及任务编号。云端示例可能上传输入并产生费用。仅使用本地几何工具无需 Tripo 密钥。

## 底盖定位与角部试件

```sh
python -m benchmarks.cover_demo runs/cover
python -m tripo_prod.pattern_fit runs/cover/trial.csv --sites bottom_1 bottom_2 bottom_3 bottom_4 --travel-mm 0.6 --stops runs/cover/registered/stops.csv -o runs/fit.json
python -m benchmarks.joint_coupon runs/cover/registered runs/corner
```

依次生成模拟钻孔样例、复算固定转角下的整组平移量、截取五件角部试件。实测 CSV 的填写方法、退出码和 `benchmarks.register_cover` 钻孔重放命令见[工厂评审](FACTORY_REVIEW.md)。

## 可选外部软件与环境变量配置

系统会自动在 Windows、macOS、Linux 常见安装路径与 `PATH` 中探测 Blender 与 Bambu Studio。可通过环境变量指定程序路径。

| 环境变量 | 用途 | 默认行为 |
| --- | --- | --- |
| `TRIPO_API_KEY` | Tripo OpenAPI v3 密钥（`tsk_*`） | 仅在执行云端 `generate` / `cloud-post` / `task` 时于内存读取，请把密钥存放在项目之外 |
| `TRIPO_API_BASE` | 覆盖 Tripo API 地址 | `https://openapi.tripo3d.ai/v3` |
| `TRIPO_V35_CLI` | 覆盖 `tripo_v35.py` 路径 | 默认使用内置 `tripo_prod/tripo_v35.py` |
| `TRIPO_BLENDER_EXE` / `BLENDER_EXE` | 指定 Blender 可执行文件（4.2–5.3） | 自动扫描常用系统/Steam 安装目录与 `PATH` |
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
ai-3d-to-cad cloud-post convert --task-id TASK_ID --format 3MF --flatten-bottom --pivot-to-center-bottom -o print_ready.3mf --then preview
ai-3d-to-cad task download TASK_ID -o downloaded.glb --then optimize --then-preset tripo-h35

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
ai-3d-to-cad factory-dfm grip_housing.glb -o out/factory --material PC_ABS --wall-mm 2.4 --pull-axis z --parting-mode silhouette --overmold-grip --overmold-material TPE_65A --overmold-depth-mm 0.9

# 7. 运行内建基准测试集
ai-3d-to-cad benchmark --suite synthetic
ai-3d-to-cad benchmark --suite assembly
ai-3d-to-cad benchmark --suite factory
ai-3d-to-cad benchmark --suite high-complexity
ai-3d-to-cad benchmark --suite organic
ai-3d-to-cad benchmark --suite real-stress --input-dir path/to/tripo_inputs
```

### 按产品结构拆件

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
