# 用 AI 设计分件与装配

本地试验功能，独立于现有自动分件命令。使用者提供用途、目标尺度、工艺、设备及不可破坏的功能面。能读取图片、调用工具的 AI 负责设计，Python 工具负责测量、执行和否决。没有内置云端模型，也不会自动把文件上传到第三方。若在远程模型客户端中使用，先确认该客户端如何处理工具结果和图像。

## 从不合格的计划生成新版本

本地 MCP 的 `repair_plan` 与 `execute_plan` 共用检查目录和完整 `plan`。外部 AI 提交 `folder`、`plan`、新的 `out` 目录及 `policy`。每轮从原始检查网格重新执行。失败记录包含 `id`、`parent`、修改内容、失败类别、错误和文件摘要。用 `accepted` 定位第一个通过数字审查的版本，再单独切片。返回空值时，区分达到次数上限与没有可继续的候选。

例如允许前后壳平接粘合时，可提交以下策略。已有计划必须定义相应零件、保护区域与打印机。

```json
{"attempts":6, "allow_bonding":["front","rear"]}
```

实际打印姿态超出平台才搜索局部 X 方向的一至两条接缝。先选较少的接缝，然后平衡段长。网格间距至少 1 mm，平台两端各预留 4 mm，排除屏幕、按键、定位柱、转轴与禁占区域。每个接缝数量只试预选最优的一组。分段后重新验证实体、材料守恒、回读和打印姿态。胶层、定位与强度需另行测试。未授权粘接的件不会自动分段。

下例只适用于示例翻盖的装配坐标，完整两种方案见 `benchmarks/repair_products.py`。同一组修改是一次整体试验，失败可退回父版本换用另一组。

```json
{
  "attempts": 4,
  "proposals": [{
    "name": "dish", "when": "loads", "reason": "测试减轻盖板后能否保留中心测量点",
    "features": [{
      "op":"feature","mode":"cut","part":"guard",
      "geometry":{"kind":"cylinder","start_mm":[35,0,45],"end_mm":[35,0,47.9],"radius_mm":24}
    }]
  }]
}
```

触发条件可用 `assembly`、`removal`、`protected`、`pivot`、`motion`、`support`、`packing`、`loads`、`gauge`。只允许在已有零件上增加或切去局部盒体、圆柱，插入位置在定位、按键和轴孔操作之前。不能改载荷、材料、关节动作、保护区、尺寸门槛和验收公差。按广度优先搜索，重复计划不重算，同一提议每条分支只用一次，含原方案最多 16 次。切换思路时外部 AI 可根据失败原因重新提交受限的提议。没有内置远程模型，也不自动执行 AI 提供的代码。

七舵机底座和前后双弧的自动改型另由 `benchmarks/iris_repair.py` 与 `benchmarks/skate_repair.py` 实现。两者使用相应机构特有的变量、装配检查和工况，不能直接应用到任意新网格。`python -m benchmarks.repair_suite benchmark_out/repair` 复核已有的四组结果，依赖本地 `benchmark_out/design_v2` 与 `benchmark_out/repair` 下的检查、改型、切片和有限元记录。全新检出请先运行下文的[公开机构样例](#复现复杂任务)。

## 在选型前核对驱动和机构

用 MCP 的 `get_drive_catalog` 读取来源、单位和工况，再向 `review_drive` 提交以下参数。目录须有对应计划、通过的数字审计和装配坐标下的 STL。普通 `DesignPlan` 用于已验收的机构，`ServoAssembly` 用于将打印转轴换成真实舵机的专用装配版本。后者由 `benchmarks/servo_robot.py` 从 Iris 重建，不作为 `execute_plan` 的输入。

```json
{
  "folder": "robot",
  "duty": {
    "mode": "servo", "sku": "XL330-M288-T", "voltage_v": 5,
    "duration_s": 1.2, "friction_nm": 0.006, "speed_fraction": 0.5,
    "factor": 1.5, "density_g_cm3": 1.24, "bus_limit_a": 12, "auxiliary_a": 0.4,
    "masses": [{"part":"body","point_mm":[0,-14,16],"mass_g":35}]
  }
}
```

- 上面的简例只加观察头。实际工况还要补全螺钉、线束等点质量。坐标均为装配零位的绝对毫米。驱动工况独立指定质量，不自动合并原方案的支撑或静载假设。同一件不能重复计入。
- 舵机工况限同一基座、独立直驱铰链、一次从静止到静止的摆线运动。以回读的实体求质心及转动惯量，含随动固定件，重量作用沿 −Z。扭矩按重力矩上界、惯性和摩擦相加再乘系数。速度用空载转速乘指定比例，电源按各轴同时堵转计。返回的 `min_screen_duration_s` 只反解这组约束，空值表示单独调慢无法满足。未装舵机的原型会标记 `servo_mount_in_model=false`。
- 四旋翼工况参见 `benchmarks.engineering_suite.frame_duty`。四个随行桨盘须沿外周依次命名，默认对角同旋向、桨轴朝 +Z、静态反扭矩与升力之比相同。以含锁销的零位和全部点质量求重心。电机与桨自动计重。仅在 7.4 V 的 EX1103 KV11000 配 2023R 实测区间做线性插值。无正推力平衡解、超曲线、超单路或总线预算会单独报告。
- 对普通 FDM 候选可把同一 `duty` 填入 `compare_designs` 的 `brief.drive`。需要共用有效的关节、载荷和占位命名。驱动失败将先于成本排名被淘汰。`screen_passed` 仅代表用例内的计算结果，不代表采购件装配通过。通用比较器只计算计划内的包络，专用样例另核验实装包络和前臂位移。
- 安装 `.[design,fea]` 后可运行 `benchmarks.skate_elasticity`。单元求解在 `tripo_prod/elasticity.py`，Skate 的固定面、受力区和刚度判据仅适用于其前臂。换零件必须重新定义边界条件，核实收敛、力矩平衡和材料试验数据。示例 `benchmarks/engineering_suite.py` 可复核本地的 STL、离线板件、硬件与有限元记录。

## 让 AI 提出备选形态并筛选

在支持 MCP prompts 的客户端调用 `explore_forms`，把用途写入 `use_case`。设计助手先固定共同载荷、动作、坐标、尺寸、工艺和验收要求，再提出不同的结构。判断各方案最可能失败的动作，独立生成和核验计划。该提示词由客户端的 AI 执行。本地服务没有内置云端生成模型。需要新造型时由设计端提供原始几何，服务不会代为上传文件。

每个候选用 `inspect_model` 和 `execute_plan` 得到独立的验收目录。对合格 FDM 版本，在同一 Python 环境用 `python -m tripo_prod.design_slice REVISION REVISION/offline_slice` 生成离线切片。再调用 MCP 工具 `compare_designs`。传入两个到 24 个目录组成的 `folders` 对象和统一的 `brief`。可从 `benchmarks/selection_suite.py` 获取九个实际例子。

```json
{
  "folders": {"layout_a": "manta", "layout_b": "swift", "layout_c": "skate"},
  "brief": {
    "printer": "bambu_x1c", "material": "PLA", "clearance_mm": 0.15,
    "home_max_mm": [315,225,33], "target_max_mm": [70,175,100],
    "reserved": {"active": "path", "count": 4, "radius_mm": 28.5, "depth_mm": 4.2},
    "min_locks": 2, "material_per_kg": 80, "machine_per_hour": 5,
    "objective": "cost"
  }
}
```

- 审核本地计划、网格、锁销、切片哈希与 3MF 内部估计，回算外廓。要求机型与材料一致，合格候选层高、壁圈数、填充率须相同。证据缺失或不一致的方案不能入选。只使用自己信任的本地产物，哈希校验不提供第三方身份认证。
- 两个尺寸约束固定 XYZ，不自动旋转。占位约束以数量和尺寸下限判断。可选 `reserved.center_strip_mm` 为零位绕 X=0 的纵向无桨盘净带，不保证无实体侵入。占位位置、支承用途及传感器方向仍需设计者核对。
- 若传入 `support`，按同一负载模型重新计算静态支撑。这里选择的点质量坐标必须适用于每个候选。`short_joints` 取 0 到 3，非零时最多 12 个旋转关节。遍历不超过指定数量的所有关节组合，各自向零位退回 `shortfall_deg` 度。仅复测终点支撑，偏差路径要另交新计划。
- 淘汰未达标者后，`frontier` 保留在成本、终点包围盒体积及可选的最差支撑余量上未被其他方案全面超越的选项。`objective` 可选 `cost`、`target_volume` 或有支撑试验时的 `support_margin`。同分优先低成本，再比体积和支撑余量。成本仅含耗材用量乘单价和预计时长乘机时费，两项使用同一币种。若均失败则 `recommended` 为空。

## 在新形态上做分件

先说明哪一块外形在变化前后分别承担什么任务。为每个稳定状态和中间动作写可被否决的要求。给机器人指定落地接触、视线和附加载荷，给折翼指定锁销退出、桨盘扫掠空间与收纳内尺寸。不要把停在某个角度等同于已经有保持该角度的结构。

- 周向排列可用 `extract.rotate_z_deg` 和 `feature.geometry.rotate_z_deg`（长方体）。在局部 XYZ 下给出 min、max 和间隙，再绕工作原点的 +Z 按右手规则旋转整个工具。角度默认零，圆柱仍直接给世界坐标端点。转轴、退件方向、保护区也在世界零位给出。见 `benchmarks/lotus_robot.py` 的非正交切割。
- `mechanism.workspace` 是工作坐标系内固定的 min_mm、max_mm 两个三维点。所有随行零件和全程占位必须从内侧出发。固定件先查边界，活动件与封闭边壁一起做连续间隙检查。工作空间从解锁之后开始，不包含抽销、拿起、放下或人手的运动。需要与零件一起移动的占位圆柱设为 `active="path"`，以外接 64 边形保守近似。
- `mechanism.target_box_mm` 给出终点可用的 XYZ 内尺寸。允许整体平移，不允许额外旋转。尺寸含随行占位，排除卸下的锁销、固定环境及仅零位或终点启用的检查空间。超尺寸时在最后一段的 179 个等距内点中选择三轴最小剩余量最大的可行点，写入 `packing.suggested_waypoint`。找不到时为 null，不能推断任意路径都无解。替换最后一个路点后须单独复跑 `execute_plan`，既有功能量规仍需满足。
- `mechanism.support` 适用于 +Z 朝上、关节固定的终点。按 `density_g_cm3` 和附着在各件的 `masses` 计算投影，要求到接触凸包各边的最小有向距离至少为 `min_margin_mm`。取距最低点 0.01 mm 内的网格顶点，少于三个非共线点时拒绝。点载荷、实心密度与余量门槛均由设计者指定。这是刚体静态初筛，不能证明摩擦、锁止强度、地面不平或瞬态抗倾覆。

例如配合原有的 joints 和 waypoints，以下字段可放入 mechanism。参数仅为本轮桌面观察模型的假定工况。

```json
{
  "workspace": {"min_mm": [-138, -138, -115], "max_mm": [138, 138, 60]},
  "target_box_mm": [235, 235, 150],
  "support": {
    "density_g_cm3": 1.2,
    "min_margin_mm": 40,
    "masses": [{"part": "body", "point_mm": [0, -14, 16], "mass_g": 35}]
  }
}
```

运行 `python -m benchmarks.form_suite benchmark_out/fresh_forms` 从三份新建一体网格重做四瓣、六瓣和整翼折叠试验。包括只改变单片开角、工作空间不足及收纳超高后的修订。可选 `--slice` 调本机切片。真实 AI 网格须单独观察、定标并重写计划，不能复用样件的哈希与坐标。

## 在其他项目使用

在本仓库根目录使用 Python 3.11 或更高版本。当前验证环境为 Python 3.13、manifold3d 3.5.4、trimesh 5.2.0、VTK 9.6.2、Pydantic 2.13.4、MCP 2.2.0。

```powershell
python -m pip install -e ".[design]"
python -m tripo_prod.design_mcp D:/models/review
```

第二行是 stdio 服务启动命令。让 MCP 客户端启动它，工作目录指向仓库，最后一个参数换成已存在的模型工作目录。Python 可执行文件选装有以上依赖的环境。仅使用该目录内的相对路径，每次检查、剖切或执行使用新的输出子目录。不在服务内提供脚本执行或打印机发送接口。

### 给设计助手的工作说明

> 先确认用途、标尺、可用设备、装配与维护要求。列出实测值和假设。调用 inspect_model 和 view_image 检查前后方向及尺度。发现方向不对时换目录重新检查。用 probe 在每个功能区取多点，用 render_section 检查内外表面。先说明哪些部位要成为独立件、哪些保留整体、哪些功能件需要重新构造。读取 get_plan_schema，引用本次 mesh_sha256，给每个保护区指定归属。用 execute_plan 在新目录里运行。检查回读、干涉、运动、退件顺序和工艺结果，并通过 view_image 查看 views.png 和 section.png。失败时定位到相应操作，保留正确的约束，最小化修订并复跑。遇到设备超限，先评估摆放和制作分段，保持装配结构不变。报告数字证据、未解决的风险以及还缺哪些实测值。

### 无 MCP 时的等价调用

```powershell
python -m tripo_prod.design_studio inspect input.stl inspection --units mm --front 0 0 1 --right 1 0 0
python -m tripo_prod.design_studio probe inspection --xy 0 0 --xy 4 5
python -m tripo_prod.design_studio run inspection design_plan.json rev01
python -m tripo_prod.design_slice rev01 rev01/offline_slice
```

按素材指定单位与方向，示例坐标仅用于演示。最后一行只用于通过检查的 FDM 方案，需要本机 Bambu Studio 与对应设备及材料配置。每件独立切一盘，读取 3MF 的机型、耗材、对象、盘外标志、层数和警告。普通支撑由悬垂估计触发。无法据此推断支撑可无损拆除。切片不发送到设备。

## 多关节机构与运动验证

在常规的 `DesignPlan` 中增加可选的 `mechanism`。现有 MCP 服务直接暴露扩展后的 `get_plan_schema`。工具接口无须按产品类别重写。

1. AI 先读多视图和剖面，在工作网格的世界零位定义保护区。用 `extract` 拆出已有表面，再用 `feature` 的 `cut`、`add`、`new` 建孔、补支座、制作滑轨或独立零件。工具形状支持轴对齐长方体与任意轴圆柱。
2. `pivot` 在两件上开同轴孔并生成独立带头销。起点应在第一承孔段之前，销头位于起点上游。指定孔周最小余壁、最小承孔长度与单边间隙。引擎回读 STL 复查各耳片及销头止挡，验证抽销方向与沿途余件。销头只在一个方向止挡，反向防脱、轴承材料、磨损需另行设计。
3. `mechanism.joints` 为一棵有根树。每个子件只能有一个父件。旋转关节要与实体转销共轴。移动关节填写 `guide_play_mm`，在零位和限位上沿四个横向扰动，检查导向件确实能限制横移。它不验证抗扭刚度。带 `lock_test_deg` 的第二根销是释放前的锁销，必须先拔出，引擎会用指定角度检查留销时是否阻挡。锁销不计入解锁后的运动质量或动画。
4. 关节轴和原点均以零位的世界坐标定义。每个 `waypoints` 项列全活动关节值，旋转用度、平移用毫米。引擎从零位出发，在每段内同步线性插值。每个相对运动零件对按区间中点实测距离和点位移上界评估，必要时继续对半细分。保守下界不足且用尽预算时拒绝通过。固定在同一刚体上的零件只查初始干涉。普通拆卸路径仍按步长抽样。
5. `envelopes` 是随指定件运动的占用圆柱，可在零位、全程或终点生效。用它声明旋转扫掠区或检修空间。常驻障碍物可填入 `keepouts`。终点距离用 `gauges` 复测。不要通过删除真实障碍物、缩小保护区或修改目标来获取通过。
6. `loads` 按均质实心密度和外加点质量累积下游力矩，重力向量单位为 m/s²。转轴容量用 N·m，移动轴用 N。常规静载按每步最多 2° 或 2 mm 取样，输出峰值、最差姿态和乘以设定系数后的余量。密度和容量由计划提供，缺失载荷工况时只做几何验证。此项不能代替结构应力、惯性、疲劳、摩擦、支承稳定性、夹持力或飞行试验。
7. 使用 `execute_plan` 检查。成功时 `view_image(name="motion.png")` 返回运动图，`motion.glb` 含可播放的真实父子关节动画。失败时查看 `motion.failures`、`loads.failures` 或 `envelopes` 中的具体零件对与姿态。调整方案后换目录重跑。动画是路径预览，播放速度不代表实际驱动速度。

### 复现复杂任务

```powershell
python -m benchmarks.mechanism_suite benchmark_out/my_mechanisms
```

命令从两个一体实体生成机械臂和折叠机架，执行正反例及保留夹具的绕障复试。添加 `--dac-inspection benchmark_out/mechanisms/交付/dac-inspection` 可用本机样件复现真实机身翻盖。添加 `--slice` 需要本机 Bambu Studio，将对两个 FDM 方案逐件离线切片。命令的输出目录须是新路径。完整设计计划示例可读 `benchmarks/mechanism_suite.py` 和 `benchmarks/real_mechanism.py`。

## 计划与工程边界

- 接受单个闭合、有向、无预存独立内壳的 STL 或自包含 GLB。多实体先分离，破损模型先修复。输入几何按指定单位转换，默认简化容差 0.03 mm，可设为 0。简化后的微屑、体积变化与双向变换记录在 `inspection.json`。保护和测量基准为检查后的工作网格。
- 局部原点在包围盒中心，X 向右，Y 向上，Z 朝观察者，距离单位为毫米。探针沿 −Z，返回所有命中。保护区是对齐局部坐标轴的长方体，检查其中原有材料是否保留在指定件上。区域选择仍需设计者确认。不要用同一组坐标套不同的网格。
- 初始零件叫 `body`。基础操作包括内部圆角腔 `pocket`、向内抽壳 `hollow`、沿 Z 分壳 `parting`、圆角区域取件 `extract`、配对定位柱和套筒 `locators`、带止退边的单轴按键 `button`。先做壳体和局部特征，再做定位，最后做按键和转轴。数字定位配合不保证实际夹紧。
- `keepouts` 可代表内部元件。将其名称写进 `removals` 表示随拆卸顺序退出的占位体。普通拆卸路径按最多 1 mm 步长采样，终点必须清出余件包围盒。按键另算运动包络，占位盒退出时另算端点凸包。不能据此证明任意旋转或柔性装配。
- `parts/` 采用同一装配坐标，`print/` 是独立打印姿态。FDM 可通过 `print_sections` 指定沿局部 X 的平接粘接分段，不自动削小壳体。分段依次按 X 递增编号。变换、保护区、有效接触面积及定位检查见 `audit.json`。胶层、强度和定位工装需实测。GLB 用米，展示颜色只用于区分零件。
- `passed` 仅指计划内数字检查通过。`ready_for_production` 保持为假。注塑仅沿 ±Z 采样表面遮挡和低拔模角，`tooling` 中提供部分问题位置，不能作为模具放行。拒绝的计划不发布候选几何。
- 本机实例入口为 `benchmark_out/design_v2/交付/分件核验报告.md`。真实素材和导出文件保留在本地，仓库测试 `tests/test_design_studio.py` 和 `tests/test_design_mcp.py` 含独立、可生成的测试模型及最小计划。
