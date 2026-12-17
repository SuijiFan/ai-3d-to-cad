# Tripo 表面修复与重建

## 从 GitHub 检出后快速验证

在仓库根目录安装后执行以下命令。前三组测试在本地生成解析曲面，读取随代码提交的冻结清单。第四组在本地生成带夹层的机械壳体。无需账号、原始 GLB 或切片软件。请保留脚本的 LF 行尾，以便校验文件散列。

```powershell
python -m pip install -e ".[design]"
python -m benchmarks.panel_challenge
python -m benchmarks.band_challenge
python -m benchmarks.feature_challenge
python -m benchmarks.multiview_challenge
python -m unittest tests.test_multiview_tool tests.test_multiview_challenge
python -m unittest tests.test_feature_challenge tests.test_feature_tool tests.test_feature_proof
```

原始模型、制造文件和交互复核页留在本地。下文中以 `benchmark_out` 开头的模型路径指向项目归档。换用自己的文件时，先按下文设置标定尺寸、轴向、范围和散列。上面的 `design` 依赖用于 AI 分件工具及校样切片测试。

## 一次修复多个方向的外壁

适用于闭合 GLB 或 STL 上能从各自正面看到的独立外壁。设计者或 AI 给出选区与装配禁改区，程序从同一份源网格计算每处位移，最后合并并回读整件 STL。若两个选区要修改同一三角形，或一处修改另一处的保护面，整组拒绝。需要联合重建的转角、贯穿多层的切缝和整件参数化 STEP 不在此命令的能力范围内。

公开样例 `python -m benchmarks.multiview_challenge` 在 `benchmark_out/multiview/challenge/<时间>/` 写入 `source.stl`、`plan.json`、`result/` 和 `report.json`。顶面有贯通孔、套筒和弯曲凸筋，前面有盲口和曲线槽。独立评测读取导出的三角面，要求保护区和外域坐标逐面不变，两个预设平缓区相对已知平面的三维 RMS 误差各下降至少 50%。测试还故意移动盲口底面 0.02 mm，验证外观误差和拓扑不变时也能发现改动。

本地归档的三方向扩展坞可用以下命令复跑。换用自己的文件时，复制 [计划样例](../benchmarks/panel_plans/station_multiview.json) 并重新标定全部坐标，或参考上面自动生成的双向计划。输出目录必须尚不存在。

```powershell
python -m tripo_prod.multiview_tool benchmark_out/real_stress_v09/tripo_inputs/05_real_docking_station.glb benchmarks/panel_plans/station_multiview.json runs/station
```

- `source_sha256` 绑定原文件。用 `(Get-FileHash -Algorithm SHA256 source.glb).Hash.ToLower()` 取值。`size_mm` 为包围盒最长边的真实长度。所有位置先按源文件轴向把包围盒中心归零，再等比标定到毫米。`max_move_mm` 限制位移和错位采样的可见深度变化。
- 每个 `panels` 项单独指定外向 `normal`、横向 `u_axis`、中心 `center_mm`、宽高 `width_mm` 与 `height_mm`。高度方向为外法线叉乘横向。选框短边至少 12 mm。先从整件外侧取第一交点，再锁定距中心平面超过短边四分之一的区域。空射线仅作临时滤波补值，保留实际孔洞。
- 可选 `protected_boxes_mm` 在所有视向生效。每项为源坐标下的 `[[xmin,ymin,zmin],[xmax,ymax,zmax]]`。三角形包围盒与禁改框相交就固定三个顶点，可能额外保留邻面。示例给底部台阶留出装配余量。未命中任何三角形包围盒时拒绝执行。
- 各视向独立识别陡变、闭合凹槽和筋纹。深槽附近缩小滤波范围。回读后检查保护顶点、投影方向、拓扑，另错开半个网格复测轮廓、锁定区深度和可见区波纹。每个方向的 `core_fraction` 是实际参与 1.2 mm 尺度波纹比较的网格占比，不能将局部结果外推至整个模型。
- 成功输出 `product.stl`、`audit.json` 和 `view_*.npz`。GLB 输出轴为 `(x,-z,y)`，STL 轴向保持不变。几何检查未通过时只留审计报告。采样可能漏掉亚网格细节，装配面应显式保护。结果保留 `ready_for_production=false`，壁厚、自交、配合、承载及实物试制仍需另验。

## 保留弯曲纹路、孔槽和台阶

已有本地归档时，打开 `benchmark_out/feature/自动特征保护复核.html` 旋转查看三个实测件。橙色为算法锁定的投影，绿色为平滑复测区，灰色含边缘和过渡带。点击任一展开图可转到相应位置。整机 STL 保留网格拓扑。带槽或凸筋的整圈仅交付网格。

### 复跑与换件

以下示例需要三份对应的本地 GLB。使用空的样本目录复跑，保留 `benchmark_out/feature/regions.json`。若目录已有成品，请在新检出的副本中执行。仅做网格优化时可只运行对应的 `feature_tool` 命令，并指定新的输出路径。

```powershell
$src = "benchmark_out/real_stress_v09/tripo_inputs"
python -m tripo_prod.feature_tool "$src/03_class_a_aroma_diffuser.glb" benchmarks/band_plans/diffuser.json benchmark_out/feature/diffuser
python -m tripo_prod.feature_tool "$src/08_real_cat_tumbler.glb" benchmarks/band_plans/channel.json benchmark_out/feature/cat
python -m tripo_prod.feature_tool "$src/04_real_shared_helmet.glb" benchmarks/band_plans/helmet.json benchmark_out/feature/helmet
python -m tripo_prod.feature_proof benchmark_out/feature/diffuser
python -m tripo_prod.feature_proof benchmark_out/feature/cat
python -m benchmarks.slice_rebuild benchmark_out/feature/diffuser/proof
python -m benchmarks.slice_rebuild benchmark_out/feature/cat/proof
python -m benchmarks.feature_verify
python -m benchmarks.feature_review
```

- 新模型复用下节的整圈计划格式，设原件散列、尺寸、轴和高度范围。使用新目录。选区应能从轴外沿径向连续观察，当前算法不识别功能意图。局部的深凹陷允许保留，投影缺失或可修改处层面不明会被拒绝。不要对细小配合面未经确认直接放行。
- 在指定范围内沿圆周展开首交半径。以 0.8、1.5、2.4 mm 的高斯尺度区分连续纹路与普通波动，结合邻近支持从强响应跟踪到弱分支。角向周期延拓，深凹边界内的封闭区域一起锁定。在陡变处限制宽核响应，避免虚假平行筋。保留 2.4 mm 的投影缓冲区，附近窄核过渡，远处宽核平滑。长度基于中位半径估算，非曲面测地距离。支持的展开采样间距为 0.04–0.75 mm。
- 射线击中的保护面及其顶点、投影落在保护区的点、跨界面均锁定。导出回读检查二进制 STL 坐标、拓扑、活动面投影、最大位移和起伏。保护区按原件同等 float32 精度逐坐标比对。任一环带失败整组不出模型。每带的 `field_01.npz` 等文件中，`theta,z,locked` 在源采样网格，`before,after,core` 在半格偏移的复测网格。
- 校样导出限单圈、轴线对齐输出 Z 且居中的单体，切平两端，检查实体方向、平盖及所有完全位于两切面间的三角面。香薰机原内壁保留。不倒翁校样另加半径 29 mm 的中心通孔，整机未开孔。校样切片命令依赖本机 Bambu Studio。最后两个命令只针对归档样本和固定目录，分别独立抽查实件、生成本次离线页面。

### 结果怎么读

在错开半格的网格上，选距保护区至少 4.5 mm、距上下界至少 6 mm 的位置复测，以同一掩码计算前后短波残差 RMS。全圈数字含有意保留的结构。以下比例按展开采样点数计算，不代表真实曲面面积或加工粗糙度。

| 原始 GLB | 保护占比 | 复测占比 | 复测区 RMS（μm） | 整圈 RMS（μm） | 最大顶点位移 |
|---|---:|---:|---:|---:|---:|
| 香薰机 | 38.0% | 38.6% | 4.58 → 1.76 | 26.09 → 25.93 | 0.0379 mm |
| 不倒翁 | 31.1% | 29.7% | 5.37 → 1.41 | 220.11 → 220.08 | 0.0393 mm 以内 |
| 头盔 | 0.4% | 80.5% | 8.10 → 1.24 | 8.74 → 4.22 | 0.0774 mm |

独立测区在导出前从原始网格冻结。27 个剖面找到 121 个强凸峰，周围 5,497 面无变化。不倒翁前侧凹槽及两道台阶的 7,005、2,271、1,713 面均无变化。观察展开图后又追查一条弱分支，这一追加测区不属于预冻结验证。605 个面中初版移动 384 面，更新后移动 0 面。四项冻结解析试验另有合成真值，覆盖无特征对照、跨缝凸筋、分叉槽、深盲孔。未对未知细纹、结构强度、全局自交和实体制造作出验收结论。

## 多片外壳与特征保留

在 `benchmark_out/band/曲面与接缝复核.html` 可离线旋转实测模型、切换选区、检查校样、下载对应 STL 与 STEP。整机显示网格经过减面，指标来自原分辨率导出件。下面两条路线都从原始 GLB 或 STL 开始。先由设计者或 AI 指定用途、物理标定、可修改范围及位移上限。当前示例未获取工程图或实物真值。

```powershell
$src = "benchmark_out/real_stress_v09/tripo_inputs"
python -m tripo_prod.band_tool "$src/04_real_shared_helmet.glb" benchmarks/band_plans/helmet.json runs/helmet
python -m tripo_prod.band_tool "$src/08_real_cat_tumbler.glb" benchmarks/band_plans/cat.json runs/cat
python -m tripo_prod.skin_group "$src/08_real_cat_tumbler.glb" benchmarks/panel_plans/ridge_group.json runs/ridge
python -m benchmarks.slice_rebuild runs/helmet
python -m benchmarks.slice_rebuild runs/cat
python -m benchmarks.band_challenge
python -m benchmarks.band_verify
```

每次构建用新目录。最后两条命令复测归档样本并写报告。切片需要本机 Bambu Studio 和项目打印配置，只处理通过核验的 `parts` 内校样。用 `python -m unittest tests.test_band_challenge tests.test_band_step tests.test_band_proof tests.test_band_tool tests.test_skin_group` 复跑新增测试。完整回归中的 Blender 预览需要无花括号的临时路径。

### 如何换模型

1. 用 `Get-FileHash -Algorithm SHA256` 取原文件散列，小写填入 `source_sha256`。按最大外形尺寸设置 `size_mm`。坐标均以输入包围盒中心为原点，采用输入轴向，单位 mm。GLB 交付整机和配准曲面按 (X, −Z, Y) 转为 Z 朝上，STL 保持原轴。
2. **整圈外壳**适合每一高度沿径向可见且连续的外壁。复制 `benchmarks/band_plans/cat.json`，以 `center_mm` 为轴上一点，`normal` 为正轴向，`u_axis` 为零角方向，按右手方向绕轴。把允许修改的轴向高度区间按从小到大列入 `bands_mm`，单位距离相对于轴上一点。区间之间必须留间隔。示例的 [−41, −16]、[4, 41] 排除中间 20 mm 的槽和台阶。头盔的 [−20, 46] 保留整个顶部。导出时同一计划的所有环带联合写入一份整机 STL。
3. **局部平行投影**适合面对操作者的多个小区域。复制 `benchmarks/panel_plans/ridge_group.json`，共用外法向和 U 方向，V 为两者的叉乘方向，逐区指定中心、宽和高。各区域投影不能相交。该路线保留区间原有网格，独立输出各块局部曲面。与整圈方案分别从原件运行，不要把两份整机叠加。
4. 按功能要求设置 `max_move_mm`。样例的 0.35 mm 只用于外观试验。若选区跨越孔口、折回、筋条或窄槽，先缩小或重划范围。不要扩大预算来强行通过。任一选区不合格，整组不发布模型。输入散列不符时在建目录前拒绝。

### 复测结果与限制

| 真实样本 | 测区 | 短波起伏 RMS（μm） | 最大顶点位移 mm | 环形校样离线切片 |
|---|---|---|---|---|
| 头盔 225 mm | 侧壁整圈 | 8.02 → 0.57 | 0.2490 | 330 层 |
| 不倒翁 108 mm | 下圈 | 5.41 → 1.81 | 0.0637 | 125 层 |
| 同一不倒翁 | 上圈 | 5.78 → 1.90 | 0.0461 | 185 层 |
| 同一不倒翁另一方案 | 正面四个独立区域 | 分别下降 67.9%、62.8%、67.3%、85.6% | 0.0326 以下 | 仅输出局部单面 |
| 香薰机 155 mm | 弯曲凸纹所在整圈 | 超出位移预算，拒绝 | — | — |
| 不倒翁 108 mm | 跨越圆槽的整圈 | 深度跳变，拒绝 | — | — |

- 每圈先用径向首交点采样。在笛卡尔坐标下拟合周期双三次样条，沿角度和轴向分别用两种宽度留出连续条带，比较较差一组的误差。联合求解后才把同一周期控制网转换成四张夹持样条面。回读 `band_01/band.step`，核对一个开口曲面壳、四条真实共享边、控制点、结点及沿每条边的位置、法向和一二阶导数。将阶次与参数区间固定后检查 C²。容限见各组 audit.json。该结果仅针对 STEP 内部接缝。
- `product.stl` 是保留原拓扑的整机。投影狭长面先校正，再向重建曲面移动，轴端各 12% 混合过渡。逐顶点检查二进制 STL，锁住跨界面。在错开半格的网格上用高斯短波残差 RMS 复测内区，另检每缝两侧约 3.5 mm 带。以环向周期边界过滤。短波起伏下降不等同于制造精度、粗糙度或实物外观通过。
- `band_01/proof.step` 是对应环带单独制作的校样实体，放在局部 Z 轴上。内壁按比例缩小，最小采样半径处的径向厚度目标为 2.4 mm，非等法向壁厚。只验证了实体回读、网格拓扑、体积及离线切片。无整机参数化、全局自交、载荷、防护或实物验收结论。
- `benchmarks/band_verify.py` 独立按原 GLB 的轴向、坐标和三角形顺序核对保护区，坐标统一舍入为 float32。头盔顶部 65,464 面、不倒翁环带方案中部 116,489 面均未移动。保护范围由本次实测选定，不能从网格单独推断装饰和结构意图。

## 通用网格流程

从原始 GLB 开始，使用已知的实物尺寸标定模型。对已经出现凹坑、折痕或按钮变形的旧输出重新降噪，无法找回被覆盖的原始形状。保留原文件、名义尺寸、朝向和输出文件的散列。

在仓库根目录运行。以下示例的 165 mm 是控制器样例的名义最大尺寸，换模型时需按产品定义标定。输出目录请用新的路径。

```python
from tripo_prod.config import OptimizationConfig
from tripo_prod.pipeline import optimize_tripo_model

result = optimize_tripo_model(
    "controller.glb", "runs/controller",
    OptimizationConfig(target_max_dim_mm=165, exports=("stl",), use_blender=False),
)
print(result.report["stage4_primitives"]["surface_guard"])
```

- 预处理对极小、正体积、疑似包埋的部件执行实体差集。只有成功算出空集才据此清理。保留原生分件模式与负向空腔不走这条合并分支。另有一类减面时新脱落的微型四面体，只有在焊接后的原件为单连通体、碎片只有四个面且跨度不足主体最大跨度的 0.2% 时才据此删除。
- 筛掉相对于特征半径偏差过大或法向不匹配的二次曲面。全局对齐使局部拟合误差上升超过 15% 时恢复原拟合。锁定自由曲面过渡、平滑接缝和同一平面片内的锐边，用实距控制过渡。多个独立壳体的运动包围盒重叠时保守回退，可能放弃有效优化。
- 对同一组原本平滑的邻边检查法向变化，检查三角面翻转和拟合残差。某片失败就恢复整片并复查共享边。参数中的 2% 半径、15° 法向差、过渡长度为包围盒对角线的 2% 等数值是算法启发式，均非加工公差。
- `unsupported_quadrics` 为改判自由曲面的数量，`rejected_snaps` 为撤销约束的面片数，`reverted_projections` 为回退投影数。GlobFit 数值记录候选动作。保留降噪网格可能是合理结果。仍需检查窄缝、同壳自交、细节保真和最小壁厚。
- 第 3、4 阶段的法向角度统计均使用全量工作面。跨不同面数比较法向角时要同时查看配准后的截面，不能用该数值推断实体粗糙度。分件之前检查导出的制造 STL，二次简化时需重测关键区。

## 需要实体时

先识别结构类型与用途，决定哪些外形来自网格，哪些配合尺寸需要补充设计。以下为两种有明确适用范围的重建方法，使用 Y 向上的输入 GLB。不会自动将它们套入其他造型。

```powershell
python -m benchmarks.rebuild_dac controller.glb runs/panel --width 165
python -m benchmarks.rebuild_revolve runs/diffuser --source diffuser.glb --height 155
python -m benchmarks.slice_rebuild runs/panel
python -m benchmarks.slice_rebuild runs/diffuser
```

**三旋钮控制器** 要求正向的单个闭合实体、有斜面与后肩、三个圆形平顶控制件。脚本从网格拟合面、边界和旋钮。用 `--parameters runs/panel/parameters.json` 可从参数另建版本。内腔、螺柱、搭接唇、轴孔和间隙是新增设计。外形偏差按原件至重建组件单向采样。总体 P95 小于 0.5 mm、P99 小于 1 mm 且各旋钮 P95 小于 1 mm 是本例外形筛查条件。刻意修改形状超限时仍输出几何和未通过的记录。

**带孔曲面薄壳** 要求有平底开口且从内腔采样中心能看到各孔和内外表皮。内外壁分别拟合为周期双三次样条，再重建孔。检查双向表面偏差、拓扑及 STEP 实体。壁距采样在开孔、切底前完成，不能代替孔缘最薄位置的测量。

**离线切片** 依赖 Bambu Studio、本地 X1 Carbon 0.4 mm 喷嘴及 PLA 配置。先校验 `audit.json` 与各 STL，再逐件定向、切片、检查盘内对象和非空 G-code。保留装配坐标的 `parts/`、打印坐标的 `print/` 以及切片记录，不向打印机发任务。需要根据真实器件重新复核孔轴、安装面、走线、支撑去除、装配公差及材料变形。

## 整片外壳重建与控制点编辑

适用范围为能沿同一方向投影的连续外壁。先由设计者或 AI 指定选区、尺度、基准方向和最大允许位移。不要跨越功能槽、台阶、孔口、刻字或刻意保留的分模线。程序不自动判定外观意图。三维实体仍沿用原有壳体或组件拓扑，STEP 对应整机选区以及由选区派生的单独校样实体。

### 复跑

在项目根目录执行。每次重建使用新目录。头盔示例的薄片接触面不足，以下用平底块打样。

```powershell
python -m tripo_prod.skin_tool benchmark_out/real_stress_v09/tripo_inputs/04_real_shared_helmet.glb benchmarks/panel_plans/helmet.json runs/helmet
python -m tripo_prod.panel_proof runs/helmet runs/helmet/proof
python -m benchmarks.slice_rebuild runs/helmet/proof
python -m benchmarks.panel_challenge
```

示例在 `benchmarks/panel_plans/` 下。另有 kettle、station、cat 三个可通过区域，及 diffuser、ridge 两个预期拒绝区域。尺寸为本次样件假设。

|计划|原 GLB 文件名前缀|整机最大边 mm|选区宽高 mm|位移上限 mm|复核结论|
|---|---|---:|---|---:|---|
|helmet|04_real_shared_helmet|225|134 × 102|0.35|顶部按连续光顺外壳处理，环形起伏被减弱。平底块打样|
|kettle|15_gooseneck_electric_kettle|222|60 × 100|0.35|平底块打样|
|station|05_real_docking_station|152|52 × 24|0.25|保留原三件，薄片切片通过|
|cat|08_real_cat_tumbler|108|46 × 30|0.25|底部薄片切片通过|
|diffuser|03_class_a_aroma_diffuser|155|72 × 68|0.35|拟合偏差超出允许位移|
|ridge|08_real_cat_tumbler|108|50 × 54|0.35|投影中存在陡变|

新模型将 `source_sha256` 设为原件的 SHA-256 小写值。`size_mm` 为整机标定最大边。将原件包围盒中心平移至原点后等比标定，保留原件坐标轴。用这个坐标系填写 `center_mm`、朝外的 `normal` 和宽方向 `u_axis`。高方向由法向叉乘宽方向得到。`width_mm`、`height_mm` 指投影矩形。`max_move_mm` 同时约束拟合采样误差、顶点移动和回读测区高度变化。`thickness_mm` 用于独立试片。GLB 输出时将 Y 向上转为 Z 向上。

### 文件与验证边界

- `product.stl` 是整机。对原始网格焊点、移除焊接退化面后，在选定测区采集第一交点。对多个控制网密度做整条带留出测试，选择预测误差较小的双三次样条。跨界三角面不动，在距边界 12% 的带内逐渐过渡。原有的极细长反折面允许在投影面内小幅移动顶点，修正量计入总位移。超过面积或位移预算就拒绝。每一片被修改的三角面都要求在导出的 STL 中投影正向。原先的细长面若法向变化超过 90°，另行计数。网格方向检查不能覆盖所有三维自交与最薄壁厚。
- `panel.step` 是拟合的单张曲面。整机在边缘过渡到原件，故两者在过渡带内不完全一致。`controls.json` 保存世界坐标控制点、两个节点序列、基准外法向与厚度。打开 `benchmark_out/panel/曲面复核与编辑.html` 可选择内部控制点，沿基准法向移动，导出 JSON。在项目根目录运行 `python -m tripo_prod.panel_step helmet_controls.json runs/edited_helmet`。新目录包含编辑后的单面 STEP 和封边薄片。此操作不会覆盖或重新生成整机、平底块和切片。示例编辑结果见各例 `edit_test/` 及汇总 `editing.json`。
- `coupon.step` 和 `parts/coupon.stl` 是沿基准法向平移 2.4 mm 后封边的样件，各点沿曲面法向的厚度可能更小。station 与 cat 可直接对重建目录运行 `benchmarks.slice_rebuild`。若未找到稳定接触方向，使用 `panel_proof` 另建平底校样块，复核上表面后切片。试片和校样块不代表整机可打印、可装配或具备防护性能。
- `fields.npz` 是在相对拟合网格错开半格的位置复测的高度场。对同一测区高度 z 计算 z − (4 Gσ(z) − G2σ(z)) / 3，其中 G 是高斯平滑。σ 取 1.5 mm 和短边的 1/24 两者较小值。剔除距边界不足 6σ 的部分后计算 RMS，作为短波起伏指标。另报外圈第一行的最大高度变化。该指标也会响应真实纹理，不能直接当作成品粗糙度。
- 四个解析受损面、四个无损面、两个受保护特征组成事先固定的十个测试。检查 `benchmark_out/panel/challenge/report.md` 了解阈值和残差。真实 GLB 没有原设计真值。生产前仍需按图纸确认细节、核验公差和实物。

## 不减面的外壳局部修复

适用于原始 Tripo 网格上有足够周围表面支撑的孤立凸点、凹坑。扫描器只提名，设计者或 AI 按产品用途选定测区和允许改动。程序不调用云端模型。输入优先用原 GLB 或 STL，不要把选区套到经降噪、减面或重新标定的文件。以下命令在仓库根目录执行，输出目录需是新路径。

```powershell
python -m tripo_prod.patch_tool benchmark_out/real_stress_v11/tripo_inputs/12_hollow_ring_hair_dryer.glb runs/dryer_scan --size 235 --radius 2.32
python -m tripo_prod.patch_tool benchmark_out/real_stress_v11/tripo_inputs/12_hollow_ring_hair_dryer.glb runs/dryer_fixed --plan benchmark_out/fair/dryer/repair/plan.json
python -m benchmarks.slice_rebuild runs/dryer_fixed
```

1. 指定 `--size` 为最大边长，`--radius` 为单个疑似损伤的测区半径，单位 mm。扫描在稀疏采样点上查找局部二次曲面的异常，回到原三角面核对边界、连续槽、尖棱与峰值。查看 `review.json` 的 `candidates`，排除按钮、凸字、装饰纹和开口。未找到候选不说明外形合格。
2. 保留文件中的 `source_sha256` 和 `size_mm`。将选中项的 `center_mm`、`normal`、`radius_mm` 复制到 `patches` 数组的对象，补充 `max_move_mm` 作为这一区域的位移上限。坐标为原文件轴向、包围盒中心为原点，法向朝外。亦可从外部给定自选区域。以 `--plan` 传入。多个区域的拟合环带不能重叠。全组均通过才输出 STL。
3. 焊接重合顶点，去掉焊接后重复顶点形成的退化面。要求输入为闭合体。只用与当前表面连通的外圈拟合三次曲面，必要时比较弯折线、沟槽或凸筋剖面。默认外圈从 1 到 1.8 倍半径，采样过少或方位不足才在 2 倍以内补样。两组交错扇区分别估计系数并检查预测分歧。检查真实开边、折叠、潜在邻层干涉、翻面和位移预算。空间包围盒检查可能误拒，也无法证明任意曲面无自交。连续特征延伸只在有限的合成几何上验证，无法判定一个孤立凸点的设计意图。
4. `parts/repaired.stl` 跟随输入几何，GLB 转为 Z 向上。文件不含纹理或可编辑 CAD 曲面。回读比较体数、闭合性、顶点数、面数和欧拉特征数。文件仍为外观复核样件，未检查普遍的最小壁厚、结构强度和装配公差。

实际交付见 `benchmark_out/fair/曲面修复与截面.html`。吹风机最大边 235 mm、头盔 225 mm，是样件标定假设。以原件独立环带拟合的参考面为准，不能推断真实零件的尺寸误差。头盔仅作外观样件，未验证任何防护性能。

```powershell
python -m unittest discover -s tests -p "test_patch*.py"
python -m benchmarks.patch_verify
python -m benchmarks.patch_holdout
```

后两条命令复测归档样本并更新对应报告，建议在解压副本运行。`patch_verify` 逐面比较 STL 和原 GLB，排除 STL 浮点舍入，生成 201 × 201 的高度场与指标。`patch_holdout` 从已归档的第 1 阶段网格注入已知位置的凸起或凹坑，两个参与改进的回归组各 6/6，独立新位置组 4/6。电钻新位置的两个案例均因环带预测不一致被拒绝，保留原形。该命令会如实返回非零退出码。独立位置测试不衡量扫描器的检出率。

## 按用途重建孔口

在已有的带孔薄壳流程中，设计者或 AI 可以给每个孔指定处理方式与最低直壁长度。示例 `benchmarks/diffuser_ports.json` 绑定原始 GLB 的 SHA-256、标定高度、孔序号和估算直径。其他模型先不带计划重建，核对 `audit.json` 中的孔轴、中心与直径，再根据实际用途编写计划。无计划时仅记录测量值，未列入计划的孔没有局部验收结论。孔位置和尺寸由网格估算，计划中的直径只用于核对孔位，无法用它修改刀具直径。

```powershell
python -m benchmarks.rebuild_revolve runs/ports --port-plan benchmarks/diffuser_ports.json
python -m benchmarks.port_holdout runs/check --candidate runs/ports
python -m benchmarks.slice_rebuild runs/ports
```

示例默认读取 `benchmark_out/real_stress_v09/tripo_inputs/03_class_a_aroma_diffuser.glb`。独立复测只用于这个样件，以 `benchmark_out/resurface/revolve` 为固定基准。必须在同一坐标系比较。换件时不要套用该基准。切片工具读取通过验收的 STL，按散列核对文件，未通过的重建仅留作诊断。

- `keep` 原样保留直孔。`contour` 沿孔轴采集原始凹陷并局部调整外壳样条控制点，保持内壁、孔轴和刀具直径。`roundover` 只处理 Z=0 平底上的竖直向下孔，按原件剖面分别拟合内外圆角。
- 局部球半径为孔半径加 4 mm。双向 P95 均须满足 `max_p95_mm`。分别计算 180 个方位在孔半径外 0.025 mm 的 STL 公共轴向区间，以及 STEP 回读件两条圆柱裁剪边界间的公共直壁长度。取较短者核对 `min_land_mm`。避免把圆角计入直壁，也避免沿用三角化后的包围盒余量。候选不改善或超限就撤回，最终导出件重测全部已声明孔。
- 本例按通气用途假设小孔需 1 mm 连续直壁，底孔与大孔分别为 2 mm、0.75 mm。将小孔改为 3 mm 并保持局部 P95 上限 0.5 mm 的反例中，全局检查通过，局部失败，切片入口拒绝。可用 `benchmark_out/localfit/negative/port_plan.json` 重跑。这个结果只说明本次候选无法同时满足要求。
- `benchmark_out/localfit/局部重建复核.html` 叠加实际 STL 截面，数据来自独立的固定测区复测。独立复测使用另一套采样、测区及通止规，数值与选择候选时的结果略有不同。采样不保证处处合格，连续直壁不代表承载或密封，下一步要用指定配件、公差和实物复核。

## 跨模型外观复核

```powershell
python -m benchmarks.rebuild_dac benchmark_out/real_stress_v11/tripo_inputs/10_desktop_dac_controller.glb runs/dac_check --review-existing benchmark_out/resurface/dac
python -m benchmarks.exterior_holdout
```

控制器重建现在也检查六向可见外表面。在 0.25 mm 网格上比较第一交点，再对发生深度跳变或轮廓变化的点测量至另一侧三角面的距离。超过 1 mm 且同视图连通投影面积至少 2 mm² 的未声明变化会拦截结果。螺孔和旋钮座仅按实际改动区域、深度与视向解释，原始记录保留。多个视向的面积不可相加。手电钻、环形吹风机和耳机盒测试使用归档制造网格注入可见缺陷，写入 `benchmark_out/localfit/holdout/report.json`。遮挡处、内部和低于网格步距的变化可能漏检。

## 复测

```powershell
python -m benchmarks.surface_regression
python -m benchmarks.surface_forensics --new-root benchmark_out/resurface/mesh
```

这两条命令依赖本地归档的原始 GLB、v11 前后制造记录、design_v2 与旧拆件，以及旧版代码提交。旧网格和新版网格分别从同一原始文件及标定参数得到。检查导出实体、连通体数、欧拉特征数、外形尺寸和法向角。控制器和掌机还会按 0.2 mm 步距在固定坐标采样，扣除最佳拟合平面，核验旋钮高度和边框台阶。报告中的微米是数字网格几何量，不能外推到实际打印。
