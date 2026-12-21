# AI-3D-to-CAD · 网格修复、分件设计与制造工艺评审

[English](README.md) · [网格修复](docs/SURFACE_REPAIR.md) · [AI 分件与机构](docs/AI_DESIGN.md) · [工厂评审](docs/FACTORY_REVIEW.md) · [命令手册](docs/CLI_CN.md) · [下载 v1.4.0](https://github.com/SuijiFan/ai-3d-to-cad/releases/tag/v1.4.0)

[![CI](https://github.com/SuijiFan/ai-3d-to-cad/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/SuijiFan/ai-3d-to-cad/actions/workflows/ci.yml)
[![Version](https://img.shields.io/badge/release-v1.4.0-087f70)](https://github.com/SuijiFan/ai-3d-to-cad/releases/tag/v1.4.0)
[![Python](https://img.shields.io/badge/python-3.11%2B-286997)](pyproject.toml)
[![License](https://img.shields.io/badge/license-MIT-555)](LICENSE)

AI-3D-to-CAD 是一套本地 Python 工具，用于处理 Tripo、Meshy 等工具生成的三维网格。它能检查和修复网格，按用途拆分零件，验证连接、拆装和运动，并为 3D 打印、注塑和车削提供几何检查结果。已有 STEP 零件也可以直接做单件工艺评审。

使用者提供实际尺寸、材料、工艺、装配关系和验收条件。分件方案可以由程序根据几何特征推断，也可以由设计师或外部 AI 编写。本地程序执行几何操作，记录尺寸偏差、干涉位置和未通过的检查项。

**v1.4.0** 增加了[底盖孔组与止口联合定位](#底盖定位与拆卸验证)、名义尺寸与首件实测表、钻孔偏移重放和五件角部试件。该样例会生成控制器、零件和检查报告，无需下载原始产品模型。

## 功能与输出

| 任务 | 输入与处理 | 主要输出 |
| --- | --- | --- |
| 网格诊断与整体优化 | 读取 GLB、glTF、OBJ、STL 或 3MF，检查拓扑、连通体、噪声和对称性，按设定进行尺度校准、对齐、降噪和外形修整 | 诊断 JSON、`report.json` 和 `report.md`，按选项导出 GLB、STL、3MF 或 STEP 等 |
| 局部表面修复 | 指定视向、选区、保护区域和顶点移动上限，处理平面起伏、圆角过渡、局部翻折和穿刺，抽查薄壁 | 修复网格、改动范围、保护区对比和壁厚抽查记录 |
| 分件与连接 | 保留原有部件或按几何拆分，按产品类型规划连接件、插入方向与装配顺序 | 分件 STL、装配与爆炸视图、物料清单和装配说明，取决于所用命令 |
| 机构设计与验证 | 按计划构造孔槽、定位结构、转动或移动关节，检查禁入区、运动路径、拆卸顺序和指定载荷 | `design_plan.json`、`audit.json`、零件及运动预览 |
| 打印准备 | 结合设备和材料配置评估摆放方向、成形空间、抽壳和排液孔，可选调用 Bambu Studio 切片 | 打印姿态 STL、`print_report.json` 与可选切片结果 |
| CAD 与制造评审 | 拟合局部面板或回转带，检查单件 STEP 的脱模和旋转对称性，评估外壳分型、拔模及内部布置 | STEP 曲面或实体、工艺报告，以及特定流程的工程图、物料清单和检验表 |

**输出范围**　各工具可以单独使用。修复后的 STL 仍然是网格。通用 STEP 导出可能得到拟合曲面、面集合或带平面分片的近似体，需要检查封闭性和偏差。控制器示例按指定结构重建零件。项目无法从任意网格自动恢复原始 CAD 特征树、设计公差或完整制造图纸。

## 安装与示例

在已激活的 Python 3.11 或更高版本虚拟环境中运行。`design` 扩展包含设计计划校验和本地 MCP 服务所需的依赖。下面的公开样例安装后可离线运行，无需 Tripo 账号、Blender 或切片软件。

```sh
git clone https://github.com/SuijiFan/ai-3d-to-cad.git
cd ai-3d-to-cad
python -m pip install ".[design]"
python -m pip check
ai-3d-to-cad --version
```

也可以从[发行页](https://github.com/SuijiFan/ai-3d-to-cad/releases/tag/v1.4.0)下载 wheel，在下载目录运行 `python -m pip install "ai_3d_to_cad-1.4.0-py3-none-any.whl[design]"`。源码包另含测试、文档与基准清单。每次复跑请使用新的输出目录。

| 可独立运行的样例 | 命令 | 首先查看 |
| --- | --- | --- |
| [多视向修复](#表面修复与壁厚检查) | `python -m benchmarks.multiview_challenge --out runs/enclosure` | `runs/enclosure/report.json` |
| [机械臂与折叠机架](#分件计划与机构验证) | `python -m benchmarks.mechanism_suite runs/mechanisms` | `runs/mechanisms/suite.json` |
| [控制器底盖](#底盖定位与拆卸验证) | `python -m benchmarks.cover_demo runs/cover` | `runs/cover/registered/registration.json` |

## 处理自己的网格

先用 `diagnose` 核对输入，再选择需要的命令。以下各行分别读取原文件。将文件名替换为自己的路径，STL 示例假设原始尺寸使用毫米。

```sh
ai-3d-to-cad diagnose case.glb
ai-3d-to-cad optimize case.stl -o runs/clean --input-units mm --exports glb,stl --no-blender
ai-3d-to-cad split case.glb bracket.stl -o runs/parts
ai-3d-to-cad assemble case.glb -o runs/assembly --no-slice
ai-3d-to-cad print-opt case.glb -o runs/print --printer bambu_a1_mini --material PLA --no-slice
ai-3d-to-cad factory-dfm case.glb -o runs/dfm --product-type auto
```

- **尺度与外形。** 用已知尺寸核对单位和方向。`diagnose` 输出原始网格信息。`optimize` 结合预设调整形状，查看 `report.json` 中的偏差和导出记录。需要 STEP 时显式指定 `--exports glb,stl,step`。STEP 拟合以外形网格为依据，须另行核对制造网格中的抽壳和排液孔。
- **只拆分。** `split` 优先保留场景节点和独立实体，不添加接头。一体网格缺少明确分界时可能保持整件。对上面多视向样例的 `result/product.stl` 使用默认分件策略，结果为一件，报告记录 `single_solid`。查看批次的 `batch_report.json`、每个模型的 `split.json` 和 `assembled.glb`。指定 `--target-parts` 后，未达到件数会返回非零退出码。
- **带接头的装配。** `assemble` 生成零件、连接结构、`assembly_bom.json` 和 `assembly_guide.md`。核查碰撞、插入方向、装配顺序和设备空间。默认保留按产品功能规划的零件，`--split-intent print` 允许为适应热床追加切分。
- **打印与注塑。** `print-opt` 处理打印姿态和设备限制。`factory-dfm` 默认按外壳分析，`--product-type auto` 则按识别出的零件用途评估。查看 `factory_dfm_report.json` 中的 `analysis_scope`、`step_representation` 和 `step_volume_comparison`。工艺或树脂未确定时，锁模吨位可能留空。

## 表面修复与壁厚检查

![合成壳体上的通孔、盲槽、凸筋和凹槽，以及顶面与前面修复前后的误差图](docs/assets/multiview.png)

多视向样例在同一件 96 mm 合成壳体上修复两个面。[独立评测](benchmarks/multiview_challenge.py)读回 `result/product.stl`，按已知平面计算测区内的均方根位置误差，并逐面核对保护区。顶面由 26.15 降至 5.38 微米，前面由 26.15 降至 12.13 微米。图中灰色区域不参与误差计算。以上数值仅表示数字模型与参考面的偏差。

在自己的模型上使用[多视向计划](benchmarks/panel_plans/station_multiview.json)时，需更新源文件摘要 `source_sha256`、尺度、坐标、选区和禁改区域。多个视向修改同一三角形时程序拒绝整组修改。另有 `corner_scan`、`freeform_scan` 和 `contact_repair` 模块分别处理圆角选区、自由曲面选区和局部接触缺陷，具体输入见[表面修复文档](docs/SURFACE_REPAIR.md)。

```sh
python -m benchmarks.corner_challenge --out runs/bend
python -m tripo_prod.wall_scan runs/bend/result runs/walls --min-wall-mm 1.2
```

此例先生成带筋弯壳，检查圆弧、两侧过渡区和平面，再对通过审计的 STL 抽查壁厚。在 `runs/walls/wall.json` 中查看相向表面间的短弦和无效测线。1.2 mm 是样例阈值，抽样可能漏掉狭窄的薄区。

## 分件计划与机构验证

对于有功能约束的产品，`tripo-design` 接收单个封闭、法向一致的 STL 或自包含 GLB。先指定单位、正面和右侧方向，再检查视图与关键截面。以下两行使用多视向样例的输出，最后一行重放机构样例中已有的机械臂计划。

```sh
tripo-design inspect runs/enclosure/result/product.stl runs/inspection --units mm --front 0 0 1 --right 1 0 0 --tolerance-mm 0
tripo-design probe runs/inspection --xy 0 0 --xy -17 3
tripo-design run runs/mechanisms/robot-inspection runs/mechanisms/robot/design_plan.json runs/replay
```

1. **检查输入。** `inspect` 保存 `inspection.json`、`model.npz` 和 `views.png`。`probe` 从指定 XY 位置沿负 Z 方向查询表面交点。此例在 (0, 0) 处测得两个交点相距约 6 mm，在孔内 (−17, 3) 处没有交点。分件计划绑定检查后的工作网格 `mesh_sha256`，修复网格后应重新检查。
2. **编写计划。** 设计师或外部 AI 根据用途、工艺、载荷和保护区域，写明切面、接头、孔槽、关节轴、运动范围与拆卸顺序。仓库提供[示例计划](benchmarks/mechanism_suite.py)和[本地 MCP 服务](tripo_prod/design_mcp.py)。生成式模型由外部客户端提供，使用私有文件前应确认客户端的数据处理方式。
3. **执行与复核。** 本地程序按 JSON 计划执行布尔运算，检查实体、禁入区和运动路径，回读导出的 STL。通过时可查看 `parts/`、`assembled.glb`、`exploded.glb` 与 `audit.json`。失败时先查看 `stage` 和 `error`。`repair_plan` 可以在原约束内试验有限的修改方案。详见[设计与机构文档](docs/AI_DESIGN.md)。

| [机械臂 · 9 件](docs/assets/robot-motion.png) | [折叠机架 · 13 件](docs/assets/quad-motion.png) |
| --- | --- |
| ![夹爪沿计划路径移动](docs/assets/robot-motion.png) | ![抽出锁销后的四臂折叠过程](docs/assets/quad-motion.png) |

机械臂原始路径的四个姿态与夹具都相距 18 mm 以上，夹爪在第二段中点与夹具碰撞。增加一个腕关节路点后，零件 STL 和终点保持不变，修订路径的计算间隙下界为 0.1537 mm，达到样例要求的 0.15 mm。详见 `route_trial.json`。折叠机架仅验证撤出锁销、移除桨盘占位后的收纳动作。载荷检查使用计划指定的质量和能力参数，未涵盖结构疲劳、动力学或飞行试验。

## 底盖定位与拆卸验证

[![17 件控制器分解图与底盖止口、安装块的两种定位剖面对比](docs/assets/cover-fit.png)](docs/FACTORY_REVIEW.md)

[控制器样例](benchmarks/cover_demo.py)从合成曲面生成上壳、底盖、三个旋钮、四个安装块和八颗螺钉。将四个通孔和对应沉孔沿 X 同时偏移 +0.50 mm，固定转角，允许底盖在半径 0.60 mm 内平移。程序分别计算只考虑螺钉孔时的位置，以及同时考虑止口和安装块时的位置。

| 定位条件 | 底盖 X 位移 | 复核结果 |
| --- | --- | --- |
| 按孔心对齐 | −0.500 mm | 止口与第一个安装块横向干涉 0.050 mm，重叠体积 0.986 mm³ |
| 孔组与限位联合定位 | −0.275 mm | 最小联合余量 0.175 mm，撤去底钉后可向下退出 25 mm |

在 `runs/cover/registered/` 中，`registration.json` 记录两种位置、逐件干涉及下退检查。`checks.json` 记录 `assembly.step` 的回读结果，核对 17 个实体、136 对零件和 25 处预期接触。对于没有可行位置的试验，程序保留诊断报告，不导出装配 STEP。

```sh
python -m benchmarks.joint_coupon runs/cover/registered runs/corner
python -m tripo_prod.pattern_fit runs/cover/trial.csv --sites bottom_1 bottom_2 bottom_3 bottom_4 --travel-mm 0.6 --stops runs/cover/registered/stops.csv -o runs/fit.json
```

第一条截取一个角，只裁上壳和底盖，保留安装块及两颗螺钉。第二条用样例 CSV 复算整组平移量。实际首件须另填 `bottom_inspection.csv`，保留 `bottom_nominal.csv` 作名义尺寸对照。`benchmarks.register_cover` 适用于硬件和支承高度保持不变的钻孔试验。角部试件共五件，检查十对零件中的七处预期接触。切边会改变整体刚度，试件无法验证整壳翘曲与反复锁付。

## STEP 与工厂工艺评审

```sh
python -m tripo_prod.shop_review housing.step --axis 0 0 1 --draft-deg 1 -o pull.json
python -m tripo_prod.shop_review blank.step --axis 0 0 1 --origin-mm 0 0 0 -o turning.json
python -m benchmarks.service_panel controller.glb runs/service --width 165
python -m benchmarks.check_joint runs/service
```

- **已有单件 STEP。** 前两条分别检查一个有效实体在指定方向上的直抽遮挡与低拔模角区域，以及绕给定主轴旋转 90°、37° 后的差体积。命令成功表示完成计算，需查看 `result`。两次旋转检查无法覆盖夹持、刀具可达性与加工顺序。
- **局部曲面与实体。** `tripo_prod.skin_tool` 和 `tripo_prod.band_tool` 可针对指定面板或回转带生成局部 STEP 和校样。整体优化导出 STEP 后，应联合查看 `step_valid_raw`、`step_valid`、`is_closed_solid` 与 `roundtrip_p95_mm`，并复测关键接口。
- **专用控制器重建。** 后两条需要用户提供闭合、Y 向上、双斜面三旋钮的控制器 GLB。165 mm 是样例标定宽度。程序分开保存毛坯、成品、装配 STEP、DXF 图纸和首件表。脱模评审用毛坯，装配评审用成品。见[工厂评审指南](docs/FACTORY_REVIEW.md)。

## 升级须知

- 升到 v1.4 后，在新目录重跑 `benchmarks.service_panel`。保留 `bottom_nominal.csv` 作为名义尺寸，每件样品单独复制并填写 `bottom_inspection.csv`。
- 从 v1.2 升级时，先检查 `factory-dfm` 的评估范围。工艺或树脂不匹配时，物料清单的锁模吨位可能为空。射线计算失败会中止对应评估。
- `tripo-prod` 继续作为 `ai-3d-to-cad` 的别名。`tripo-v35` 负责可选的 Tripo 云端任务。
- `assemble` 现在默认使用 `--product-type auto`。如需沿用旧几何规划器，明确指定 `generic`。`factory-dfm` 仍默认按外壳分析，指定 `auto` 可逐件评估。
- `--split-intent production` 默认保留生产分件。选择 `print` 后可以按热床尺寸补切。复用旧任务前请重新核对接缝和件数。
- 分件设计与 MCP 需安装 `design` 扩展。此版本的设计工具使用 Manifold 3.x。升级后运行 `python -m pip check`。

## 验证范围与生产前复核

[持续集成和本地测试](CONTRIBUTING.md)覆盖合成曲面、分件规则、失败案例与 MCP 通信。其他本地数字试验见[网格修复](docs/SURFACE_REPAIR.md)和[机构设计](docs/AI_DESIGN.md)。[v1.1.0 归档](https://github.com/SuijiFan/ai-3d-to-cad/tree/1237f6df2042eccff6355c5d210ecba7079abaee)保留原 Tripo 压力测试表。私有源模型和制造文件不随发行包分发。

检查结果仅覆盖输入的几何、工艺假设与载荷条件。例如，底盖报告中的 `assembly_verified` 可以为真，同时 `ready_for_production` 仍为假。生产前仍需核对实测公差、材料收缩与翘曲、紧固扭矩、载荷和设备能力，并完成试装与首件验收。

[表面检查](docs/assets/surface_qa_comparison.png) · [装配](docs/assets/dfa_assembly_qa.png) · [注塑评估](docs/assets/factory_dfm_qa.png) · [工程图](docs/assets/jis_a3_drawing_preview.png) · [更新日志](CHANGELOG.md) · [MIT 许可](LICENSE)
