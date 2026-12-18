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

## 从整件网格查找自由曲面

适用于两侧没有明显直壁、可以从局部切平面外侧完整看到的曲面。输入为原始轴向的 GLB 或 STL。按最长边标定毫米尺寸，包围盒中心归零。原始文件留在本机，扫描不需要访问网络。以下命令在本地源码根目录执行，每次选择新的输出目录。

### 从可重复生成的鞍面开始

```powershell
python -m benchmarks.freeform_challenge --out runs/saddle
python -m tripo_prod.freeform_scan runs/saddle/source.stl runs/saddle-scan --size-mm 74.68123626708984 --max-move-mm 0.15 --min-wall-mm 2.3 --protected-box -16.873875 -5.043810 -2.210962 -12.873875 -1.043810 0.789038
python -m tripo_prod.freeform_tool runs/saddle/source.stl runs/saddle-scan/plan_01.json runs/saddle-replay
python -m unittest tests.test_freeform_challenge tests.test_freeform_tool tests.test_collinear
```

第一条命令生成带窄槽的倾斜薄壳，用已知选区对照无噪坐标。第二条命令重新查找选区，只传标定、预算、最小射线间距和安装禁改框。读 `review.json` 及候选计划后，可由设计者或 AI 确认并执行。自动选区和已知选区的范围会有差异。第三条命令只在复核通过后写出 `product.stl`。

### 自动提案与整件验收

- 搜索从不同方向的外侧支撑点、主轴首交点开始。局部法向和切向由原始网格估计。沿两轴扩展可见、斜率适中的矩形，排除离外部支撑面过深的起点，保留相对最佳平面的 RMS 偏差至少 0.08 mm 的区域。这里的偏差描述形状弯曲程度。计划按投影面积排序，排序不能判定使用意图。
- 默认仅写 `plan_01.json` 等和 `review.json`。计划绑定源文件散列，`center_mm` 为窗口中心，`normal` 为向外的观察方向，`u_axis` 为横轴，纵轴取法向与横轴的叉积。宽高单位为毫米，手工窗口每边至少 12 mm。禁改框按原始坐标系居中标定后的最小 XYZ、最大 XYZ 填写，可重复指定。
- 指定 `--repair N` 直接执行排名前 N 个窗口。多区计划的 `patches` 只存各窗口的方向、中心、宽高。尺寸标定、位移上限、间距下限、禁改框和拓扑选项在顶层共享。各区从同一原件计算。若出现修改面重叠、改到另一处保护面或任一窗口回读失败，整组不留 STL。输出在 `result/` 下。
- 使用局部三次拟合保留弯曲趋势，按两个尺度的残差、坡度和原始顶点与采样网格的差异识别细节。锁住翻折、投影过窄的面及其邻接面。复核修改面质心在原件与导出件上的可见性，检查材料第二交点、深度、平滑后的整体漂移及四象限波纹。波纹用错位网格计算，每个象限都须改善。看 `audit.json` 中的 `motion`、`review` 和对应的 `.npz`，多区时在 `patches` 下逐项读取。

### 额外的拓扑处理

下面两种变更都要显式启用，可能发生在光顺窗口之外。已知装配面应先指定禁改框。

| 选项 | 范围与记录 |
| --- | --- |
| `--retriangulate-collinear` | 只允许原始高精度下严格共线、长边邻面唯一且方向相反的情形。若新对角线冲突或涉及被锁顶点则拒绝。局部两面重新连接，顶点不移动。查 `retriangulated` 中前后索引。启用时回读仍有零面积面则拒绝。 |
| `--orient-isolated` | 只允许闭合网格中三条边都与相邻面方向冲突的孤立面翻转顶点顺序。若冲突无法全部由这些面解释，拒绝。查 `reoriented_faces`。 |

本机实测使用以下原件，命令中的 0.15 mm 为本次试验预算，未设置生产壁厚下限。

```powershell
python -m tripo_prod.freeform_scan benchmark_out/real_stress_v11/tripo_inputs/16_tws_charging_case_open.glb runs/case --size-mm 72 --max-move-mm 0.15 --retriangulate-collinear --repair 2
python -m tripo_prod.freeform_scan benchmark_out/real_stress_v09/tripo_inputs/04_real_shared_helmet.glb runs/crown --size-mm 225 --max-move-mm 0.15 --repair 1
python -m tripo_prod.freeform_scan benchmark_out/real_stress_v09/tripo_inputs/06_real_jade_frog.glb runs/frog --size-mm 180 --max-move-mm 0.15 --orient-isolated --repair 1
```

**边界**　`passed` 仅描述本次启用的数字检查。仅从单一方向可见的高度场无法恢复被遮挡的曲面。保护原有翻折时也会保留其缺陷。第二交点间距只覆盖受编辑影响的采样射线，可能穿到实心件的对侧外壁。自由曲面命令默认不检查全件自交。所有报告保持 `ready_for_production=false`。

**导出精度**　另行复查自交时，应分别保存原始网格、居中标定后按 STL 单精度取整的未修复基线、回读的导出网格。上述头盔只做光顺时，无公共顶点的三角面相交对数依次为 5、6、6。多出的一对源于单精度转换。6 对均未涉及光顺改动面。头盔仅供几何复核，不能据此用于防护。

## 整件自交检查与孤立翻折修复

输入为闭合的 GLB 或 STL。大网格建议在同一 Python 环境中安装可选的 `numba` 加速包围盒遍历。缺少该包时沿用同一判据，纯 Python 在大件上会慢很多。以下命令均从项目根目录运行，输出目录须为新路径。

```powershell
python -m tripo_prod.contact_repair benchmark_out/real_stress_v09/tripo_inputs/04_real_shared_helmet.glb runs/helmet-check --size-mm 225
python -m tripo_prod.contact_repair benchmark_out/real_stress_v09/tripo_inputs/05_real_docking_station.glb runs/station-unfold --size-mm 230 --contact-budget-mm 0.10
python -m tripo_prod.freeform_scan benchmark_out/real_stress_v09/tripo_inputs/04_real_shared_helmet.glb runs/helmet-combined --size-mm 225 --max-move-mm 0.15 --contact-budget-mm 0.10 --repair 1
python -m unittest tests.test_contact_scan tests.test_contact_repair
```

- 独立命令默认预算 0。首条示例预期以非零状态退出，写入 `self_intersection:24`，无 STL。无接触时导出并回读检查。自由曲面命令显式传 `--contact-budget-mm 0` 才启用严格拒绝，正值不得超过 `--max-move-mm`。只生成计划时不会修复或验收。
- 检查居中标定后的单精度网格及回读 STL。若启用共线重连或朝向修正，先做这些步骤。扫描排除只在共边、共点相接的合法邻面，保留越过公共部分的相交及零间隙接触。先用包围盒和有余量的定向判断排除分离对，余下的按二进制坐标通分，用整数分离轴复核。面序号从 0 开始。
- 允许正预算时，按共享顶点归并相交区域。仅修复一环中单个反向细长面，其法向须与三条边的邻面都相反，高与最长边之比不超过 0.10。把对顶点移至长边正确一侧，目标高度取原高度的四分之一。接近棱边时用顶点周围健康面的单位法向等权估计方向。按单精度核验邻面转角不超过 20°、面积比在 0.20 至 2 之间、反面转正且位移不超限。这些是筛选条件，不代表制造公差。多片穿刺、跨壁碰撞和退化面可能直接拒绝。
- 修复可发生在光顺区之外，也可能改动内侧。用 `--protected-box` 声明不可动的接口或内壁。自交修复与光顺禁止改动同一三角面。不能消除全部接触、超预算或影响禁改区时，保留失败审计，撤回整个 STL。通过时 `audit.json` 中的 `contacts` 记录相交面序号、修复顶点及其前后坐标、面法向和面积变化。
- 联合验收分别比较未修复网格、自交修正后的参考网格和导出件。第一阶段约束窗口内前后射线交点位移和变动处的投影间距，查 `motion.contact_rays`。第二阶段检查光顺没有额外移动背面，并检验四区波纹。联合命令中的 `.npz` 以自交修正后的参考表面作为 `before`，另存 `source`、`source_back` 和 `baseline_back`。若原内壁必须完全不动，应指定禁改区并另核对原件。射线采样无法覆盖全件最短壁厚。零自交不能证明实体配合、强度或生产可行性。

### 改善翻折处的细长三角形

正位移预算下可额外加 `--improve-folds`。默认关闭。旧修复有时能清除自交，但仍在长边旁留下近乎共线的三角形。这个选项允许在同一预算内多移动一点，必要时调整局部连接。若需要保留原三角面连接，请沿用默认模式。

```powershell
python -m tripo_prod.contact_repair benchmark_out/real_stress_v09/tripo_inputs/05_real_docking_station.glb runs/station-quality --size-mm 230 --contact-budget-mm 0.10 --improve-folds
python -m unittest tests.test_local_repair
```

1. 先验证原修复，再沿同一方向采样至多 32 个更高的位置。每次都按单精度重算。只有一环内最小内角和最低三角形质量同时提高、健康面最大转角比原修复增加不超过 0.5° 时才接受。单面质量取 `4√3 × 面积 / 三边平方和`，等边三角形为 1。原来的法向、面积、禁改区及位移检查仍然生效。
2. 单独处理翻折时，若长边另一侧有唯一邻面，可在四边形内尝试替换对角线。投影对角线须在内部相交。沿局部法向，两种剖分在交点处的高度差是整个四边形上的最大值。它须不超过 0.001 mm，且与该点位移之和不超过预算。两个新面的法向相对原健康邻面均不得偏转超过 0.5°。保留边界、顶点和面数，检查新边不重复、最差质量和角度继续提高，导出后复核闭壳、拓扑和全件自交。
3. 查看 `contacts.edits` 中的 `baseline_min_angle_deg`、`min_angle_deg` 和 `min_quality`。有 `flip` 时，`affected_faces` 仍记录原始顶点扇面，需把 `flip.faces` 中的另一张面也计入更改区。`flip.before` 和 `flip.after` 是原始网格顶点索引，`height_error_mm` 是换边附加偏差。面积比和原扇区转角均在换边前计算。联合光顺或同时修复穿刺时仅做移点优化，保留原连接。联合计划在顶层使用 `improve_folds: true`。

### 三面翻折和零厚度附着物

当同一接触区包含多张反向面，整片的平均法向可能混入锐边另一侧的法向。`--improve-folds` 在单片模型不适用时，另查由三个面围成的顶点。要求有向边界是三角形，中心投影越过其中一条边，两张正向面都与该边外邻面相交。允许精确共面的额外重叠。一个区域可有多个独立中心，但须解释全部接触对。未满足时拒绝，避免把跨壁穿刺当作表面翻折。

固定外圈，先试三角形内心，限制面积扩张。短边使某面面积比低于 0.20 时，按原投影面积的绝对值重新分配。单精度回读前检查面积比 0.20 至 2、最小内角 5°、法向、位移和禁改区。审计模型为 `three_face_fold`。原来的重叠面也可能有较大的内角，纠正朝向后最小内角未必增加。

独立命令可选 `--repair-topology`。先处理附在四重边上的平面四面体或完全重合且绕序相反的两张面。只有自由点为该附着物独占、未命中禁改区、距保留边不超过位移预算时才允许删除。再按原始精度处理共线三角面，保留连接边界，锁定重连顶点和附着边。之后重新检查闭合体和全件自交。删除面号按导入时消除重复点折叠后的顺序记录。共线换边和接触面号按清理后的面序记录。不要仅以 `contacts.before_pairs` 代表未清理原始文件的相交数。

```powershell
python -m tripo_prod.contact_repair benchmark_out/real_stress_v11/tripo_inputs/15_gooseneck_electric_kettle.glb runs/kettle --size-mm 195 --contact-budget-mm 0.1 --improve-folds
python -m tripo_prod.contact_repair benchmark_out/real_stress_v11/tripo_inputs/09_over_ear_headphones.glb runs/headphones --size-mm 195 --contact-budget-mm 0.1 --improve-folds --repair-topology
```

### 按打印工艺查薄壁、只加厚选中的一侧

`wall_scan` 和 `wall_repair` 读取包含 `audit.json` 及 `product.stl` 的目录，按 SHA-256 核对实际输入。所有面号从 0 开始，使用导出 STL 坐标系和毫米单位。以下示例使用项目 X1C 0.4 mm 配置中的 1.2 mm 作为筛查值。面号、选区、方向、允许的外观变化和工艺阈值都应随零件核对。每条命令的输出目录须为新目录。

```powershell
python -m tripo_prod.wall_scan runs/kettle runs/kettle-screen --min-wall-mm 1.2 --dense-box-mm -110 -12 45 -84 12 80
python -m tripo_prod.wall_repair runs/kettle runs/kettle-outer --face 42195 --center-mm -92.7 .05 59.1 --radius-mm 3.5 --blend-mm 1.8 --offset-mm .20 --min-wall-mm 1.2
python -m tripo_prod.wall_scan runs/kettle-outer runs/kettle-recheck --min-wall-mm 1.2 --dense-box-mm -110 -12 45 -84 12 80
python -m unittest tests.test_fold_rebuild tests.test_wall_repair
```

1. 扫描使用 VTK 全分辨率索引，按面积抽样 30,000 点。改动面与可选加密框相交的面取并集，每面另测 7 点。向内追踪首个交点，记录无效射线、斜交或共点短弦、相向短弦。相向要求法向点积不大于 −0.8 且无公共顶点。`wall.json` 保存计数和最短的至多 100 个相向样本。无效或发现相向短弦时命令返回非零。示例两次加密扫描均预期发现风险。未抽到风险不能证明整件合格。
2. 确认允许移动的是哪一侧。指定种子面的外法向作为位移方向，独立检查面心是否存在偏薄对壁。只移动同侧连通片，沿网格到锁定边界的距离和球形选区半径平滑衰减，保留原修复计划的禁改区。新偏移量是另一次显式设计变更，独立于翻折修复的位移预算。
3. 回读后核对同一对壁的面心弦长。核验范围为选中片上至少一个原顶点位于核心半径内的改动面，面号见 `wall.core_faces`。检查反向面投影覆盖，按包围球筛掉不可能过近的三角面对，其余用分离方向验证完整三角面间距。不能证明达到要求时不出件。过渡带和整件仍须复扫。局部增厚不保证流道、公差、承载、密封或可制造性。此示例保留壶口另一侧的薄边疑点。

在六个本地原始网格上，完成拓扑清理后检出 54 对自交，修复并导出后复测为零。25 处三面扇中有 23 处最小角下降，最低为 5.266°。自交清零并不保证三角形质量、壁厚或工艺合格。原件、制造件与本地复测记录不随软件发行。

### 单个尖点引起的多面穿刺

当围绕同一个顶点的整圈三角面穿过另一片表面时，可指定正的 `--puncture-gap-mm` 和 `--contact-budget-mm`。前者是修复后改动面与无公共顶点面的局部最小距离，后者限制顶点位移。省略前者时保持原有的孤立翻折处理。两项参数也可交给 `freeform_scan`，须在整件计划顶层声明，并按原规则另选光顺窗口。

```powershell
python -m tripo_prod.contact_repair benchmark_out/puncture/tripo/station_injected.stl runs/puncture --size-mm 230 --contact-budget-mm 0.05 --puncture-gap-mm 0.02
python -m unittest tests.test_puncture
```

第一条命令需要本地受控输入，它在先前修复的扩展坞副本上人为加入两处穿刺。试验数值单位为毫米，不能直接用作工艺要求。测试可独立运行，无需该样件。

1. 依据相交面与顶点的连接关系找出唯一尖点。允许多个独立壳体共存，但尖点所在的一圈面和被穿过的面必须沿共边路径连通。拒绝用移动尖点消除两个零件的装配干涉。
2. 用固定环上顶点相对于目标面的带符号距离确定退让方向。多片近共面的目标同时约束退让量，给单精度舍入留余量。目标面保持原位。局部方向含糊、禁改区相交、超过预算或原面转角与面积比不合格时撤回。
3. 回读整件 STL，排查包括共点邻面在内的自交。对每片改动面，先用目标面距离和包围盒排除远处候选，再比较不共享顶点的三角面对，计入两条边内部的最近点。第三片表面过近也拒绝。即使自交已归零，局部最小距离不足也不保留输出。

查看 `audit.json` 中的 `contacts.edits`。穿刺条目给出 `vertex`、`affected_faces`、`target_faces`、`penetration_mm`、`move_mm` 与回读的 `min_gap_mm`。`side` 是按目标面朝向判定的退让侧。对于方向正确的闭壳，`outside` 指向外部空隙，`inside` 指向材料内部。该值没有测量整件壁厚。没有穿刺的区域不会自动加厚。多尖点互穿、严重塌陷及缺失的原设计尺寸仍需单独处理。

### 从相邻网格估计穿刺前的形状

仅当缺陷可解释为沿目标面法向移动了一个顶点时，才启用 `--reconstruct-punctures`。它固定横向位置，仅估计沿法向的高度。原始设计图、参考 STL 和零件功能都不参与求解。原有模式仍按最小间距退让。

```powershell
python -m tripo_prod.contact_repair benchmark_out/puncture/tripo/station_injected.stl runs/shape --size-mm 230 --contact-budget-mm 0.60 --puncture-gap-mm 0.02 --reconstruct-punctures
python -m unittest tests.test_puncture_reconstruction
```

示例的 0.60 mm 是为上述两处人为穿刺单独设置的位移上限。实际尺寸、公差与禁改区需按零件指定。必须同时给出正预算和正间距。可在 `freeform_scan` 使用同名开关，或在联合计划顶层写入 `"reconstruct_punctures": true`，预算仍不得超过整件的 `max_move_mm`。

1. 用相连的两圈固定顶点拟合二次曲面，并与内圈平面比较。直线折痕、窄筋和槽另用分段平面拟合。两个模型对周围网格解释相近但尖点预测冲突时，返回 `ambiguous_reconstruction_crease`。
2. 只允许 9 至 64 个支撑点，内圈至少 4 点。排除被穿过的面、背向面和同时参加光顺的支撑点。限制矩阵条件数、残差和固定剖面下逐点剔除产生的截距变化。后二者任一超过相对最小退让新增位移的 20% 时，返回 `uncertain_reconstruction_gain`。这些阈值是筛选经验值。
3. 显式重建允许受损面法向最多转动 60°，普通穿刺退让仍为 20°。要求原面和新面沿壁法向投影方向一致，新面法向两两点积的最小值至少为 0.70 且不低于原值。继续核验面积比、位移、禁改区、拓扑、全件相交和局部实际间距。重建失败只留审计记录，不截断位移或退回普通退让。

成功时 `contacts.edits[].reconstruction` 记录拟合类型、支撑顶点、尺度、内圈平面和二次预测值、残差、逐点敏感度及超出最小退让的位移，长度均以毫米计。单点高度估计无法还原横向滑移、缺失的多面区域或未被网格采样的细节。通过检查仍需复核设计尺寸及工艺。本地复测见 `benchmark_out/reconstruction/复测记录.md`。

### 相邻多点穿刺的联合重建

对同一闭壳上穿过近似平面对壁的一小片连续凹陷，额外指定正的 `--cluster-wall-mm`。它和 `--reconstruct-punctures`、正间距、正预算一起使用。省略该参数时沿用单点行为。以下命令读取本地试验副本，原形只用于独立评分。

```powershell
python -m tripo_prod.contact_repair benchmark_out/cluster/real/damaged.stl runs/cluster --size-mm 230 --contact-budget-mm 0.60 --puncture-gap-mm 0.02 --reconstruct-punctures --cluster-wall-mm 0.10
python -m unittest tests.test_puncture_cluster
```

1. 将相交轮廓两侧按顶点连接关系分开。先查找相邻穿透点，以免把对壁的公共顶点当成损伤点。收回已完全越过对壁的三角面，并检查轮廓内相邻一层、未出现在相交清单里的顶点。跨独立壳体、穿透点不连续或无法确定对壁的情况不做联合重建。
2. 候选范围是 2 至 8 个相邻顶点，周围两圈需要 12 至 96 个固定顶点。保持横向位置，先拟合二次曲面，再按下节规则检查棱槽。检查拟合残差和逐点剔除后的预测变化。二次曲面的最大残差偏大时，另要求内圈平面对所有预测点给出一致的高度。按整片检查法向分散程度，再记录各点的转角和面积比。共享面统计时按面号去重。
3. 在单精度目标坐标上，从每个恢复点沿对壁平均法向求与有限目标三角面的交点。回读后再测改动区域到所有不共顶点三角面的最小距离，须同时满足间距和局部壁厚下限。这一判据会保守拒绝同侧网格间距过小的样件。任何一点超预算、触及禁改区或复核失败都撤回整件。

`freeform_scan` 支持相同参数，联合计划在顶层声明 `cluster_wall_mm`。多点区域按它与 `min_wall_mm` 中的较大值验收，单点穿刺沿用原规则。自动扫描仍需找到合适的光顺窗口，也可用显式计划指定窗口。审计中 `wall_ray_mm` 是本点对壁射线长度，`min_gap_mm` 是该组面共同的最小非共点距离。两者不能推断整件壁厚。

上述尺寸是数字试验设置。未能可靠延伸的棱槽、多层塌陷、横向滑移及功能配合面仍需另行处理。示例和复核范围见 `benchmark_out/cluster/复测记录.md`。

### 多点棱线、沟槽与凸筋延续

沿用多点重建参数。下面以本地 V 形槽样件为例，尺寸取自该件输入清单。换件时按实物尺寸和工艺要求重新指定参数。

```powershell
python -m tripo_prod.contact_repair benchmark_out/cluster/holdout/source/m03.stl runs/groove --size-mm 10.991117477416992 --contact-budget-mm 0.60 --puncture-gap-mm 0.02 --reconstruct-punctures --cluster-wall-mm 0.10
```

以受损点中心到第一圈顶点的平面距离中位数为 R。沿同侧网格扩展到第四圈，排除损伤点和朝向不符的面。若扩展超过 256 点或接触对壁顶点，跳过扩展拟合，仅执行原两圈检查。

1. 两圈二次拟合均方根误差超过 0.002 R，且外侧至少有 20 个分布稳定的样点时，尝试弯曲或不对称的折线截面、斜交棱槽和带斜坡的台阶。仅用外侧样点确定形状，预测未参与拟合的第一圈。最大误差不得超过 0.008 R。
2. 固定截面形状，用全部健康点重估背景和幅度。均方根误差须同时不超过 0.003 R 和原两圈误差的 40%。重估和固定截面下逐点剔除引起的预测变化不得超过 0.006 R。相近候选对缺失点的高度分歧超过 0.008 R 时，以 `ambiguous_cluster_profile` 拒绝。
3. 扩展有效时，即使内圈平坦，也会检查外侧的孤立低点或高点。没有可靠截面且扩展二次拟合的最大绝对残差超过 0.01 R 与绝对残差中位数六倍中的较大值时，以 `undersampled_cluster_profile` 拒绝。其余情况仍需通过位移、面质量、壁厚和回读检查。

在 `audit.json` 的 `contacts.edits[].reconstruction` 查看 `model`。二次曲面记为 `cluster_quadratic`，其余候选记为 `cluster_fold`、`cluster_crossing` 或 `cluster_step`，另记录原二次误差、截面拟合误差、留出圈最大误差和候选高度差。模型名称仅描述拟合方式，不能据此认定零件功能。

**完全丢失的窄槽可能被补平。** 若所有能区分窄槽和平面的采样点都已损坏，单份 STL 无法恢复设计意图。按已有图纸或原件标出 `--protected-box xmin ymin zmin xmax ymax zmax` 禁改区，单独核对配合面。数字试验与反例见本地 `benchmark_out/features/复测记录.md`。

### 用图纸截面约束多点重建

若有独立的带尺寸图纸或测量截面，可让 AI 读取明确标注，整理为 `--section-plan`。这条路径不调用在线模型。没有尺寸、基准、方向或登记精度时，保留禁改区供人工复核。方向、凸凹和尺寸都不能根据受损面上的明暗猜测。

本地试件命令如下。例中 0.60 mm 是本次要保证截面形状的轴向长度，恰好与位移预算同值，两者独立。

```powershell
python -m tripo_prod.contact_repair benchmark_out/features/sparse/ambiguity/invisible_injured.stl runs/registered --size-mm '15.395496368408203' --contact-budget-mm 0.60 --puncture-gap-mm 0.02 --reconstruct-punctures --cluster-wall-mm 0.10 --section-plan benchmark_out/sections/replay/plans/invisible.json --section-length-mm 0.60
python -m unittest tests.test_section_guide
```

从源文件包围盒中心建立坐标原点，等比缩放至最大边长 `size_mm`。PowerShell 传入长小数时保留上面的引号，避免自动舍入导致尺寸与计划不一致。使用输入坐标系，单位 mm。GLB 导出时的转轴另见 `rotation_to_output`。计划文件示例如下。

```json
{
  "source_sha256": "e1db8c8c3acc30c4c3900554bacd416553e71c32e1999a45d8d63604ca66f5ee",
  "size_mm": 15.395496368408203,
  "sections": [{
    "id": "A-A",
    "center_mm": [0.0616249461, -0.0377008201, 0.0539627888],
    "normal": [0.6704813446, -0.4263148789, 0.6072152753],
    "u_axis": [0.7046655436, 0.1098072364, -0.7009913284],
    "section_mm": [[-0.1833927669, 0], [0, -0.068], [0.1833927669, 0]],
    "registration_mm": 0.002
  }]
}
```

- `center_mm` 是未开槽、未加筋时的基准面中心。给出从近似平面对壁指向待修外表面的单位向量 `normal`，以及横跨槽宽的正交单位向量 `u_axis`。特征沿两者的叉积方向延伸。
- `section_mm` 的每一项为横向有符号距离和相对基准面的高度，负值是槽，正值是筋。横向严格递增、跨过零点，首尾高度均为零。折点间线性插值。每个穿刺簇需要一条唯一匹配的截面，不能共用或遗漏。只接受已配准的局部直线特征，沿长度方向截面相同。
- `registration_mm` 表示坐标登记误差估计。程序将其乘以 1 加截面最大绝对斜率，检查位置不确定性对高度的影响。源摘要、尺寸、字段和轴向必须有效。原样点与标注矛盾、证据不足、禁改区相交或验收失败均停止本次出件。完全消失的特征无法通过受损网格验证图纸语义，即使源摘要匹配也可能用错版次。

**仅指定截面计划**时保留原三角面连接关系。算法先扣除图纸截面，核对基准高度，再约束二次曲面通过图纸基准点，使用留出圈和逐点剔除检查稳定性。`contacts.edits[].reconstruction.stl_section` 只查受损扇面覆盖的中心切线。`covered=false` 表示不能完整量到截面。即便恢复点精确，三角面之间仍可能把槽口拉宽。联合光顺计划可内嵌顶层 `section_plan`，自动扫描也接受 `--section-plan`。

**同时指定正的 `--section-length-mm`** 时，仅支持单簇、独立修复。按图纸全宽和给定长度建立居中矩形，在折点布置棱线并重新划分三角面。范围为原受损扇面和与矩形相交或距离不超过局部壁厚、间距下限较大值的同侧支撑面。这可能替换范围内的完好顶点。超出可用邻域或遇到禁改区时拒绝。程序回读 STL，检查范围外坐标与面序、闭壳、朝向、自交、新顶点对有限对壁的射线及换面至外部非共点面的净距。中间结果保存在审计的 `sampled_contacts`。以 `rebuilt_section` 核对最终 STL。

按每段截面裁剪回读三角面，计入舍入后进入矩形的过渡面边角。`strip_error_bound_mm` 针对拟合基面加标注截面，连同登记影响需通过 0.01 mm 数字检查。它不能约束未知原始曲面误差，也不能证明矩形外过渡段、槽的端部或实物加工满足公差。独立原形对照和反例见本地 `benchmark_out/sections/复测记录.md`。

### 从完好一侧恢复镜像特征

仅在确认零件两侧的这处结构应当对称时，显式启用 `--mirror-punctures`。程序从同一模型中寻找三维镜像平面，读取另一侧实际三角面，只移动受损点。使用与上节相同的多点穿刺条件，不与 `--section-plan`、截面换面同时使用。默认关闭，可在联合光顺的顶层计划中设置 `mirror_punctures: true`，`freeform_scan` 也接受此开关。

本地受控试件 B05 的复现命令如下。换模型时需重新给出真实尺寸、位移上限、间距和壁厚。

```powershell
python -m tripo_prod.contact_repair benchmark_out/mirror/holdout/source/b05.stl runs/mirror --size-mm '30.778011322021484' --contact-budget-mm 0.60 --puncture-gap-mm 0.02 --reconstruct-punctures --cluster-wall-mm 0.10 --mirror-punctures
python -m unittest tests.test_mirror_repair
```

1. 从面积加权的三角面中心和顶点两组主方向分别起步，迭代匹配反射点。用距离较小的 75% 点对估计平面，匹配点的中点应落在平面上，连线应平行于法向。最多抽取 8192 个顶点校验，在距平面超过 0.012 mm 的两侧分别要求至少 70% 的样点能在对侧找到距离不超过 0.012 mm 的顶点。
2. 受损点和第一圈必须在同一侧。沿局部法向投影到另一侧的有限三角面，检查健康两圈高度及对壁偏差，均不得超过 0.012 mm。多条候选镜像平面预测相差超过 0.008 mm 时拒绝。采样不同时用三角形内插恢复高度。只有近邻唯一匹配、周围点误差不超过 0.00001 mm 且受损扇面的连接关系一致时，才允许根据对应点修正不超过 0.012 mm 的横向偏移。
3. 保留禁改区、位移、局部壁厚、朝向、自交和联合光顺的固定点检查。回读 STL 后叠合两侧投影三角面，检查受损区及周围两圈是否被完整覆盖，逐片比较高度，最大差值不得超过 0.025 mm。只要一处失败，整件不出 STL，不自动切换到光顺补面。
4. 查看 `audit.json` 中的 `contacts.edits[].reconstruction`。平面方程为 `plane_normal · x = plane_offset_mm`，使用居中缩放后的输入坐标。`paired_fraction` 记录两侧配对比例中较低值，`donor_vertices` 为空表示用三角面插值，`fan_max_error_mm` 和 `collar_facet_max_mm` 分别记录恢复区和健康区的最大镜像高度差。

镜像一致性不能证明设计上应该对称。若单侧原有不同的按钮、卡扣或走线槽，且差异只存在于已损坏的点上，程序无法从剩余网格辨认。此时用禁改区和独立图纸复核。两侧大范围重新采样、粗糙或存在多个局部叠层时可能拒绝。以上门槛用于数字几何复核，不代表设备加工能力。本地结果见 `benchmark_out/mirror/复测记录.md`。

### 整体不对称时用指定的局部镜面

已知两处局部结构应当互为镜像时，使用 `--local-mirror-plane NX NY NZ D`。在外接框居中、按最长边缩放的输入坐标系中，单位法向与镜面上任一点的内积等于 D，单位为 mm。GLB 使用转为打印方向之前的坐标。法向长度与 1 的差须不超过 0.000001。镜面需来自独立的设计依据。示例参数只适用于本地盲测 B06。

```powershell
python -m tripo_prod.contact_repair benchmark_out/local/holdout/source/b06.stl runs/local-b06 --size-mm 47.722744941711426 --contact-budget-mm 0.60 --puncture-gap-mm 0.02 --reconstruct-punctures --cluster-wall-mm 0.10 --local-mirror-plane -0.8610641812130178 0.19701262613360127 -0.4687798000937082 3.6341558164897765
```

该选项与自动镜像、截面计划互斥。`freeform_scan` 接受同样的参数，联合计划在顶层声明 `local_mirror_plane` 四元数组。省去全局配对要求，损伤及周围两圈必须都在镜面同侧，对侧参考面和对壁必须来自同一连通体。逐点和连续三角面检查沿用上一节。成功记录 `cluster_local_mirror`、参考面及对壁索引，不产生全局配对比例。没有匹配穿刺或局部证据不符时拒绝出件。若另有独立的单片翻折，可同时启用 `--improve-folds`。无法检验已全部丢失的单侧特征，仍须标注禁改区。本地原始件与盲测的对照见 `benchmark_out/local/复测记录.md`。

## 跨圆角修复与内壁检查

适合一条近似直轴的外凸圆角和两侧相切外壁。常规多视向工具适用于互不争用三角面的选区。直接把两个面板截到切线，可能让平面指标改善而整段弧面没有变化。跨圆角工具沿第一侧壁、第一切点、弧面、第二切点、第二侧壁连续展开，分别验收五个区域。

### 从整件 GLB 或 STL 自动找圆角

在本地源码根目录运行。只需要提供原始网格、标定后的最长边和允许的位移。选择全新的输出目录。以下示例先生成可复现的倾斜薄壳，再仅用 STL 进行搜索。尺寸和公差来自这个样件，换模型后要按实际用途设置。

```powershell
python -m benchmarks.corner_scan_challenge --out runs/oblique
python -m tripo_prod.corner_scan runs/oblique/source.stl runs/proposals --size-mm 77.75128173828125 --max-move-mm 0.15 --min-wall-mm 2.5
python -m tripo_prod.corner_tool runs/oblique/source.stl runs/proposals/plan_01.json runs/reviewed
python -m unittest tests.test_corner_scan tests.test_corner_scan_challenge
```

默认只写 `review.json` 和带原文件 SHA-256 的独立计划 `plan_01.json` 等。可以交给设计者或 AI 复核中心、方向、尺寸和禁改区，再运行 `corner_tool`。也可在扫描命令上指定 `--repair N`，将预检通过的前 N 处一起送验。需要多个选区时另存 `group.json`。验收通过只输出一份整件 `result/product.stl`。候选不足、选区冲突或任一复核失败会返回非零退出码，禁止自动减小数量、换选区或放开背面改动。

```powershell
python -m tripo_prod.corner_scan benchmark_out/real_stress_v09/tripo_inputs/05_real_docking_station.glb runs/auto-station --size-mm 152 --max-move-mm 0.15 --repair 2
python -m tripo_prod.corner_scan benchmark_out/real_stress_v11/tripo_inputs/10_desktop_dac_controller.glb runs/auto-dac --size-mm 165 --max-move-mm 0.15 --repair 1
python -m tripo_prod.corner_scan benchmark_out/real_stress_v11/tripo_inputs/13_handheld_gaming_console.glb runs/auto-console --size-mm 235 --max-move-mm 0.15 --remove-flat-tetrahedra --repair 1
```

- 按三角面面积以固定种子采样，选取最多 20 个有支撑的平面。沿平面交线每 1 mm 从外部向角平分线投射，估计圆角半径。在两壁、切点及圆弧内部交叉测量。四分之一转角处另与相同退距的直倒角比较。候选按参考弧面面积排序，面积不能代表缺陷程度或功能优先级。
- 只自动搜索夹角 45° 至 135°、半径至少 2 mm、弧长至少 3.2 mm、两侧各有至少 8 mm 直壁支撑且连续通过至少 17 个轴向站位的区域。全分辨率预检会滤掉保护区占据测窗的候选，原因保留在 `excluded` 中。导出后仍独立回读五区。没有候选表示证据不足，不能推断模型没有缺陷。
- `--protected-box xmin ymin zmin xmax ymax zmax` 可重复使用，按包围盒居中的原始轴向填写毫米坐标。已知装配面、卡扣和浅纹需显式保护。为防止贯穿的窄槽或凸筋被当作参考截面扣掉，拟合前还会查找相距约 0.35 mm 的两侧均有至少 0.06 mm 落差的局部极值，锁定附近 0.8 mm 范围。更浅的图案和低于采样分辨率的细节仍可能漏检。
- `--remove-flat-tetrahedra` 默认关闭，对应计划顶层 `remove_flat_tetrahedra`。只允许剔除沿一条边附着、另有两个独占顶点且共面的四面体残片。禁改区内、具有体积、超过距保留边的位移预算或归属不清时拒绝。固定保留边，按原面序重新检查闭合体。报告的 `removed_flat_tetra_faces` 从已排除重复顶点折叠面的序列按 0 编号，`max_removed_distance_mm` 为被删点到保留边的最大距离。此选项无法补洞或判断哪些实体应拆分。
- 计划中的最低壁厚须按工艺指定。上面三个实际模型只做几何复核，未设生产壁厚下限。它们的本地输入不随源码提供。

### 用带凸筋的 2 mm 薄壳复跑

从 v1.3.0 起，可在源码根目录执行以下命令。复跑时使用新的输出目录。

```powershell
python -m benchmarks.corner_challenge --out runs/bend
python -m tripo_prod.corner_tool runs/bend/source.stl runs/bend/plan.json runs/bend-replay
python -m unittest tests.test_corner_challenge tests.test_corner_tool
```

`runs/bend/report.json` 按独立于算法的测区和已知无噪几何验收。五个测区的三维位置均方根误差必须各下降至少 45%。内壁、边界、凸筋核心和安装禁改框关联的受检三角面按 STL 精度逐面比较。评测保留测区中的未移动点，包括禁改框内的点。将内壁局部移动 0.02 mm，即使外壁五项分数和拓扑都没变，评测仍须拒绝。

### 换用标定后的模型

已测配置包括[扩展坞上沿](../benchmarks/panel_plans/station_corner.json)、[控制器斜面](../benchmarks/panel_plans/dac_corner.json)和[同一控制器的斜轴圆角](../benchmarks/panel_plans/dac_oblique_corner.json)。原始 GLB 仅保存在本地归档。请先核对尺度与选区，换模型时重测并更换整个计划。

```powershell
python -m tripo_prod.corner_tool benchmark_out/real_stress_v09/tripo_inputs/05_real_docking_station.glb benchmarks/panel_plans/station_corner.json runs/station-corner
python -m tripo_prod.corner_tool benchmark_out/real_stress_v11/tripo_inputs/10_desktop_dac_controller.glb benchmarks/panel_plans/dac_corner.json runs/dac-front
python -m tripo_prod.corner_tool benchmark_out/real_stress_v11/tripo_inputs/10_desktop_dac_controller.glb benchmarks/panel_plans/dac_oblique_corner.json runs/dac-back
```

| 字段 | 几何约定 |
| --- | --- |
| `source_sha256`、`size_mm` | 文件散列和包围盒最长边。沿输入文件坐标轴，将包围盒中心归零并等比标定到毫米。 |
| `center_mm`、`axis` | 参考圆角的轴段中点与轴向，中心放在曲率中心线上。 |
| `normal`、`angle_deg` | 第一侧壁外法向，投影到垂直于轴的平面并归一化。按右手规则绕轴转过给定正角，角度小于 180°。例如轴为 +X，初始法向 +Z，转 90° 后为 −Y。 |
| `radius_mm`、`length_mm` | 参考半径和沿轴选区长度。轴长至少 12 mm，弧长至少 3 mm。实测截面作为参考保留，允许轻微非圆形。 |
| `before_mm`、`after_mm` | 第一、第二切点向两侧直壁延伸的长度，各至少 3 mm。需要为滤波过渡和五区复测留足空间。 |
| `max_move_mm` | 位移预算，须为正值且小于参考半径的 45%。同时检查顶点空间位移和可见深度变化。 |
| `protected_boxes_mm` | 可选，格式同下文多视向计划，适合螺钉座、装配面或禁止修改的区域。 |
| `min_wall_mm` | 可选，指定编辑相关采样射线第一交点至下一交点的最小允许距离。省略时仍检查回程交点存在、距离为正和背面深度稳定。 |

### 在一份整件中合并多个圆角

使用[双圆角计划](../benchmarks/panel_plans/dac_corners.json)可以一次处理同一份原件的正面圆角和斜轴圆角。

```powershell
python -m tripo_prod.corner_tool benchmark_out/real_stress_v11/tripo_inputs/10_desktop_dac_controller.glb benchmarks/panel_plans/dac_corners.json runs/dac-pair
```

将每处的轴、法向、圆心、半径、角度和长度写进 `corners` 数组。文件散列、标定尺寸、位移预算、最低壁厚和禁改框在顶层统一指定。所有圆角都从同一原件拟合，合并后回读同一份 STL。两处修改同一个三角面、触及另一处保护面或任一测区验收失败，整组都不输出 STL。

默认要求材料出口保持原位。若向内测量会从另一个也要修复的外表面穿出，先确认两处确实都是允许改动的外壁。仅在恰好两个选区时，才可在顶层显式设置 `"allow_opposite_edits": true`。程序逐面检查回读顺序，并对出口变化超过 0.00001 mm 的受检射线核对修改前后的入口与出口归属。入口必须属于本选区，出口必须属于另一选区。出口位移和两交点间距变化分别受 `max_move_mm` 限制，最低间距检查仍生效。未知背面发生变化仍会被拒绝。此选项不适用于需要保持静止的壳体内壁。

### 读取报告

- `result/product.stl` 为整件，GLB 的输出轴为 `(x,-z,y)`。直接运行 `corner_tool` 时，输出直接位于指定目录。几何验收失败仅留下 `audit.json`，散列不符在建目录前终止。
- `corner.npz` 保存前后高度场、展开弧长 `s`、轴向位置 `z`、保护区、复测区及编辑相关射线间距。第一切点定义为 `s=0`，第二切点为参考半径乘以弧度。采样从模型外部开始。对贯穿大部分长度的深槽，优先从没有陡变的轴向位置估计参考截面，避免在槽两端产生假纹。
- `audit.json` 的 `review.regions` 在错开半格的网格上使用同一原始参考截面，比较 1.2 mm 尺度的局部波纹。各区至少 32 个有效点且每区波纹都要减小。另查轮廓、拓扑、三角面朝向、保护坐标和下一交点深度。它与合成件相对真值的位置误差是不同指标。
- 多圆角结果依次保存为 `corner_01.npz`、`corner_02.npz` 等。查阅 `audit.json` 的 `corners` 数组中每项的 `review`。其中 `paired_exit_changes` 统计被允许的出口变化条数，`max_exit_change_mm` 和 `max_interval_change_mm` 分别记录受检射线最大出口位移和最大间距变化。
- `min_ray_wall_after_mm` 只描述编辑相关采样射线的材料穿越长度。实心模型可能量到另一侧外壁，斜射也可能高估最薄处。需要另做全件最短壁厚、自交和实物配合检查。该工具不推断装配功能，不适用于内凹角、多重遮挡、尖角或轴线不断变化的过渡。结果保留 `ready_for_production=false`。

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
