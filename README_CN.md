# AI 生成的 3D 模型，真能装起来、动起来吗？

[English](README.md) · [网格修复](docs/SURFACE_REPAIR.md) · [AI 分件与机构](docs/AI_DESIGN.md) · [工厂评审](docs/FACTORY_REVIEW.md) · [命令手册](docs/CLI_CN.md) · [下载 v1.4.0](https://github.com/SuijiFan/ai-3d-to-cad/releases/tag/v1.4.0)

[![CI](https://github.com/SuijiFan/ai-3d-to-cad/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/SuijiFan/ai-3d-to-cad/actions/workflows/ci.yml)
[![Version](https://img.shields.io/badge/release-v1.4.0-087f70)](https://github.com/SuijiFan/ai-3d-to-cad/releases/tag/v1.4.0)
[![Python](https://img.shields.io/badge/python-3.11%2B-286997)](pyproject.toml)
[![License](https://img.shields.io/badge/license-MIT-555)](LICENSE)

**AI-3D-to-CAD** 能修复 Tripo、Meshy 等工具生成的网格，按用途分件，再检查装配和运动。你可以[试装一台由 17 个零件组成的控制器](#在自己的电脑上复现)，也可以[找出机械臂在两个姿态之间的碰撞](#验证机构能否完成动作)。两个样例都能离线运行。

## 四个孔全对齐，底盖反而装不上

[![控制器分解图和两张局部剖面，分别展示按螺钉孔对齐时的碰撞，以及同时考虑止口与安装块后的间隙。](docs/assets/cover-fit.png)](docs/FACTORY_REVIEW.md)

在 **v1.4** 的公开样例中，底盖上四个通孔和对应的沉孔一起向右偏了 **0.50 mm**。把底盖向左挪回同样的距离，螺钉正好对中，底盖内侧的止口却撞上了安装块。给螺钉留一点偏心，反倒能装进去。

| 底盖沿 X 方向平移 | 实体检查结果 |
| --- | --- |
| −0.500 mm，优先对准孔心 | 止口与第一块安装块横向干涉 **0.050 mm**，重叠体积 0.986 mm³ |
| −0.275 mm，同时考虑孔、止口和安装块 | 最小联合余量 **0.175 mm**，拆除底部螺钉后可向下退出 25 mm |

[演示脚本](benchmarks/cover_demo.py)会生成一台控制器，固定转角，允许在半径 0.60 mm 内平移。导出后重新读取 STEP，核对 **17 个实体、136 对零件和 25 处预期接触**。这些数字只针对本次模拟钻孔偏差，实物公差和承载能力仍需另验。

## 在自己的电脑上复现

使用已激活的 Python 3.11 或更高版本虚拟环境。安装后，三个演示都能离线运行，无需账号、Blender 或切片软件。每次复跑请换一个新的输出目录。

```sh
git clone https://github.com/SuijiFan/ai-3d-to-cad.git
cd ai-3d-to-cad
python -m pip install ".[design]"
python -m benchmarks.cover_demo runs/cover
```

打开 `runs/cover/registered/registration.json`，对比 `holes_only_pose` 和 `constrained_pose`，再用 CAD 软件打开同目录下的 `assembly.step`。要先试装一个角，可以运行 `python -m benchmarks.joint_coupon runs/cover/registered runs/corner`。详见[工厂评审指南](docs/FACTORY_REVIEW.md)。

也可以从 [v1.4.0 发行页](https://github.com/SuijiFan/ai-3d-to-cad/releases/tag/v1.4.0) 下载 wheel，在下载目录运行 `python -m pip install "ai_3d_to_cad-1.4.0-py3-none-any.whl[design]"`。只跑底盖样例可省略 `[design]`。源码包另含测试与冻结的基准清单。

## 从修网格开始

![程序生成的壳体。橙色标出通孔、盲口、凸筋和凹槽，右侧对比修复前后同一测区的高度误差。](docs/assets/multiview.png)

**磨平起伏，保住孔槽。** 在这个 96 mm 的合成壳体上，顶面测区的均方根误差从 26.15 降至 **5.38 微米**，前面从 26.15 降至 **12.13 微米**。[独立评测](benchmarks/multiview_challenge.py)读回 STL，对照已知平面测量误差，并逐面核对保护区。图中灰色区域不计入误差。

```sh
python -m benchmarks.multiview_challenge --out runs/enclosure
```

查看 `runs/enclosure/report.json` 和 `runs/enclosure/result/product.stl`。如何重放修复、检查孔位，见[修复指南](docs/SURFACE_REPAIR.md)和[分步演示](docs/QUICKSTART.md)。

## 按任务选入口

| 目标 | 命令或模块 | 首先核对 |
| --- | --- | --- |
| 检查和修复原始网格 | `ai-3d-to-cad diagnose`、`optimize` | 尺度、连通体、拓扑、外形偏差 |
| 修复翻折与穿刺，定位薄壁 | `tripo_prod.contact_repair`、`tripo_prod.wall_scan` | 移点预算、保护区、相向短弦和无效测线 |
| 跨圆角或自由曲面修整 | `tripo_prod.corner_scan`、`tripo_prod.freeform_scan` | 候选区域、过渡处、内壁和安装面 |
| 保留孔槽和凸筋，修整多个方向的外壁 | `python -m tripo_prod.multiview_tool INPUT PLAN OUT` | `audit.json` 中各视向的误差、轮廓和保护区 |
| 重建连续面板或回转带 | `tripo_prod.skin_tool`、`tripo_prod.band_tool` | 局部 STEP 曲面、校样实体及回读误差 |
| 批量分件，暂不加接头 | `ai-3d-to-cad split` | `batch_report.json`、每件的 `split.json` 和 `assembled.glb` |
| 按功能设计零件与运动机构 | `tripo-design inspect`、`probe`、`run` | 计划、拆卸顺序、运动间隙和导出审计 |
| 装配、打印或注塑评估 | `assemble`、`print-opt`、`factory-dfm` | 零件清单、摆放尺寸、模具假设和工程图 |
| 评估单件 STEP 和可拆结构 | `tripo_prod.shop_review`、`benchmarks.service_panel` | 毛坯与成品、工艺假设、接触和拆卸路径 |
| 联合检查螺钉孔与止口 | `tripo_prod.pattern_fit`、`benchmarks.register_cover` | 共用位移、孔组余量、支承间隙、方向限位与拆卸路径 |

<details>
<summary>展开查看从修复到复核的流程</summary>

```mermaid
flowchart LR
    A[标定网格] --> B[检查与修复]
    B --> C[自动分件]
    B --> D[人工或 AI 提交设计计划]
    C --> E[核验零件与接口]
    D --> E
    E -->|记录失败原因| D
    E -->|几何通过| F[复查导出物并制作样件]
```

</details>

### 换成自己的模型

```bash
ai-3d-to-cad diagnose case.glb
ai-3d-to-cad split case.glb bracket.stl -o runs/parts
ai-3d-to-cad assemble case.glb -o runs/assembly --no-slice
ai-3d-to-cad factory-dfm case.glb -o runs/dfm --product-type auto
```

自动分件优先保留原生节点和独立实体。一体网格缺乏明确接缝时，程序可能保留整件。屏幕、紧固件和受力区需要按实际功能复核。指定 `--target-parts` 可以要求件数，未达到时命令返回非零退出码。

局部修复应先将[多向计划](benchmarks/panel_plans/station_multiview.json)中的文件散列、尺度、视向、选区与装配禁改框全部换成当前模型的数据。多个视向修改同一三角形时整组拒绝。修复计划与分件计划使用不同的散列及坐标系，得到新 STL 后先重新检查再做分件。

### 从网格修复到工厂评审

先用合成弯壳复测圆角两侧与过渡区，再对修复后的 STL 抽查壁厚。1.2 mm 仅是这个例子的筛查值。

```bash
python -m benchmarks.corner_challenge --out runs/bend
python -m tripo_prod.wall_scan runs/bend/result runs/walls --min-wall-mm 1.2
```

下面的命令各自使用你提供的模型。前两条分别评估独立 STEP 实体的直抽和同轴车削条件。第三条仅适用于闭合、Y 向上、双斜面三旋钮的控制器 GLB，示例标定宽度为 165 mm。

```bash
python -m tripo_prod.shop_review housing.step --axis 0 0 1 --draft-deg 1 -o pull.json
python -m tripo_prod.shop_review blank.step --axis 0 0 1 --origin-mm 0 0 0 -o turning.json
python -m benchmarks.service_panel controller.glb runs/service --width 165
python -m benchmarks.check_joint runs/service
```

[可拆方案](docs/FACTORY_REVIEW.md)用四个相同的安装块和八颗螺钉固定壳体。独立复核对比 17 件成品与装配 STEP，检查 136 对零件中的 25 处预期接触。先看 `audit.json` 和 `checks.json`，再向供应商确认实际公差、紧固强度和工艺条件。

### 验证机构能否完成动作

```sh
python -m benchmarks.mechanism_suite runs/mechanisms
```

| [机械臂 · 9 件](docs/assets/robot-motion.png) | [折叠机架 · 13 件](docs/assets/quad-motion.png) |
| --- | --- |
| ![机械臂沿四个姿态移动夹爪](docs/assets/robot-motion.png) | ![四臂从零度折叠至 68 度](docs/assets/quad-motion.png) |

机械臂的四个路点与夹具都相距 18 mm 以上，夹爪却在第二段中途发生碰撞。保持零件和终点不变，增加一个腕关节路点后，计算得到的间隙下界达到 0.1537 mm，超过设定的 0.15 mm。过程见 `route_trial.json`。折叠机架样例在抽出锁销、移除桨盘占位后验证收纳动作，未进行动力或飞行验证。

[本地 MCP 服务](tripo_prod/design_mcp.py)向外部 AI 客户端提供模型检查、计划执行和复核工具。先给出使用场景、工艺、关键接口、载荷和动作要求。使用私有模型前请核对所接客户端的数据传输设置。

## 升级须知

- 升到 v1.4 后，在新目录重跑 `benchmarks.service_panel`。保留 `bottom_nominal.csv` 作为名义尺寸，每件样品单独复制并填写 `bottom_inspection.csv`。
- 从 v1.2 升级时，先检查 `factory-dfm` 的评估范围。工艺或树脂不匹配时，物料清单的锁模吨位可能为空。射线计算失败会中止对应评估。
- `tripo-prod` 继续作为 `ai-3d-to-cad` 的别名。`tripo-v35` 负责可选的 Tripo 云端任务。
- `assemble` 现在默认使用 `--product-type auto`。如需沿用旧几何规划器，明确指定 `generic`。`factory-dfm` 仍默认按外壳分析，指定 `auto` 可逐件评估。
- `--split-intent production` 默认保留生产分件。选择 `print` 后可以按热床尺寸补切。复用旧任务前请重新核对接缝和件数。
- 分件设计与 MCP 需安装 `design` 扩展。此版本的设计工具使用 Manifold 3.x。升级后运行 `python -m pip check`。

## 如何看待验证结果

[持续集成和本地测试](CONTRIBUTING.md)覆盖合成曲面、分件规则、失败案例与 MCP 通信。更多本地实测见[网格修复](docs/SURFACE_REPAIR.md)和[机构设计](docs/AI_DESIGN.md)。[v1.1.0 归档](https://github.com/SuijiFan/ai-3d-to-cad/tree/1237f6df2042eccff6355c5d210ecba7079abaee)保留原 Tripo 压力测试表。私有源模型和制造文件不随发行包分发。

检查通过只覆盖输入的几何和工况。带特征的多向修复输出整件网格，STEP 路线另行验收曲面和实体。生产前仍需实物验证公差、材料、载荷和加工条件。

[表面检查](docs/assets/surface_qa_comparison.png) · [装配](docs/assets/dfa_assembly_qa.png) · [注塑评估](docs/assets/factory_dfm_qa.png) · [工程图](docs/assets/jis_a3_drawing_preview.png) · [更新日志](CHANGELOG.md) · [MIT 许可](LICENSE)
