# 从 Tripo 网格到工厂评审

[English](FACTORY_REVIEW_EN.md) · [中文首页](../README_CN.md) · [快速验证](QUICKSTART.md)

把工艺落实到零件和工序。模具应检查脱模时的形状，机加工应区分工序间毛坯和成品，装配检查使用成品。先确定功能、维修要求、批量、材料牌号及关键接口，缺失项保留为待确认。以下命令适用于 v1.4.0，所有距离按毫米。检查结果仅供工艺评审，开模与量产仍需单独批准。

## 任意单实体 STEP

对每个独立零件选择一条待验证的加工假设。输入一个有效的正体积实体，装配件须先拆开。坐标均使用该 STEP 的全局坐标。输出为新文件，已有文件不会被覆盖。

```sh
python -m tripo_prod.shop_review housing.step --axis 0 0 1 --draft-deg 1 -o pull.json
python -m tripo_prod.shop_review blank.step --axis 0 0 1 --origin-mm 0 0 0 -o turning.json
```

- 直抽检查沿给定轴双向求实体边界交点，多段实体间隔以实体分类器复核。实例坐标等于测线起点加带符号的轴向距离乘单位方向。棱边、相切和不一致交点不计入有效测线。每面最多取 64 条候选测线。低拔模角面积按面片权重估计，大曲面最多检查 512 个法向。测线数量依赖采样，不能当作缺陷面积或合格率。
- 当全部面为平面且全部边为直线时，另将全部三角面投影到垂直于开模轴的平面。投影面积和的一半减去并集面积为重复覆盖的面积，三段材料计两次额外覆盖。结果受建模精度影响，不检查分型、封胶、顶出及收缩。
- 同轴车削检查将零件绕指定主轴旋转 90° 和 37°，各做两次实体差并累加体积。任一差值超过 0.00001 mm³ 就提示该名义形状缺乏绕轴对称性。零差值只覆盖两个角度，仍需核查刀具、装夹、材料和机床能力。
- 文件记录输入哈希和工艺假设。成功退出表示完成计算。请检查 `result` 中的遮挡、低角度、跳过测线或旋转差体积。工艺未定的零件不应继承其他零件的材料、锁模力或公差。

## 双斜面三旋钮控制器

```sh
python -m benchmarks.shop_panel controller.glb out/controller --width 165
```

该示例针对闭合、Y 向上、两片平面顶盖和三个圆旋钮的模型，宽度由使用者标定。输出目录必须是新目录。自动拟合受限于这类形态，旋钮图纸有固定图幅限制。试用其他形态时可将工程重建后的单件 STEP 交给上述通用检查。

- `A_screws` 保留螺柱与可拆底盖。`B_bonded` 取消螺柱和通孔、改为连续止口，翻转内侧斜度并将三组外壁斜度下限设为 1.1°。后者只用于比较，尚未选择粘接剂或验证接头。两者均采用 1° 几何筛查值，须按实际材料、表面和供应商能力修订。
- `assembly.step` 为五件装配。`finished` 是成品，`stock` 是二次加工前的候选实体。`removal` 是用于几何差集的理想去料体，可能伸出零件。不得按零件采购或作为数控刀路。底盖没有另设二次加工毛坯。三只旋钮共用根目录的 `dials.dxf` 评审图。
- `audit.json` 记录源数据标定、十对干涉、旋转包络、抽出路径采样及每个零件的测量。每次从 STEP 回读毛坯和去料体，按 `replay.order` 顺序扣除，检查实际余料和缺料。理想去料通过不代表真实加工可行。`exterior.json` 的六视图及偏差统计用于比较造型，不能代替生产公差。
- `BOM.csv` 只列每台五个外形件。`inspection.csv` 是首件检验草表，公差、装配基准及量测方式均待确认。径向示例按孔径和柄径的极限差折半，再扣除合成偏心和单边表面处理总占用。未覆盖轴向尺寸链或实际编码器。
- `factory-dfm` 保留对网格的早期评审。查阅 `analysis_scope`、`step_representation`、`step_volume_comparison`，区分几何参考、假设注塑和匹配材料的注塑估计。`step_valid` 不能证明 STEP 忠实于设计。近似网格转出的平面化 STEP 即使拓扑有效，也应逐特征对照源件。

提交开模评审前还需冻结产品规格、订货批量、实际料号、装配接口、功能与外观验收标准。供应商需复核毛坯和成品版本、材料收缩与变形、模具和二次装夹方案。试模、首件尺寸、装配及功能验证均须单独记录。

## C 方案 · 需要拆修的控制器

```sh
python -m benchmarks.service_panel controller.glb out/service_c --width 165
python -m benchmarks.check_joint out/service_c
```

第一条命令从原始 GLB 重新拟合参数，采用 B 的直抽毛坯与连续止口，不涂胶。在四角布置同规格的阶梯连接块，左右件绕 Z 轴转 180° 复用。侧孔沿侧壁法向，底孔沿 Z 轴，两轴沿 Y 错开 6 mm。每个位置各需一颗侧螺钉和一颗底螺钉。采购候选 [NBK SSH-M3-8](https://www.nbk1560.com/en/products/specialscrew/nedzicom/miniaturescrew/SSH/SSH-M3/SSH-M3-8/) 以 3 mm 公称大径和简化头部进行几何验证。螺纹圆柱不可直接作为钻削直径。

适用范围仍是双斜面三旋钮、两侧壁同斜度的外壳。程序从标定后的宽深、板厚和拔模斜度计算安装位置。若止口、内部空间、图幅、拔模或装配约束失败，停止该候选。支持的图幅与间隙是本案例的限制。换用不同螺钉、连接块、孔径、板厚或内部布局时必须复核相应尺寸、工艺和负载。

- `assembly.step` 和 `finished/` 是 17 实体总装及逐件导出。`validation/` 是五件外形复核的中间数据，不用于工厂发图。`BOM.csv` 中用量只涵盖本机械样件。
- `lug.dxf`、`mounts.dxf`、`dials.dxf` 分别提供连接块、八组安装孔和旋钮图。孔位表 `axes.csv` 用装配坐标，沉孔深度沿向内的单位方向计量。角块首个位置的工序从已铣方的毛坯起算，螺纹去料体仅供比较名义模型。
- 第二条命令可单独检查 STEP。按位置配对后做双向差、四角件互换性、全部 136 对相交与 25 处预期接触检查。已有记录与复测不同即报错。用 `audit.json` 查看开模几何、组合公差假设、装配空间及造型偏差。
- `check_slide` 针对平面边界实体的固定方向平移，从运动前方面连续拉伸扫过体。对底盖和连接块采用覆盖成品的毛坯，允许相切，体积干涉时拒绝。螺钉和工具使用圆柱包络。装配时按拆卸的逆序，需要夹具保持四块底面与壳口共面。实物螺纹、夹紧力、塑料承压、基准误差、循环拆装、手柄和线束空间均需单独验证。

## 角部试件与整组孔位复核

没有控制器模型时，先用下列命令复现首页的 X 偏移样例。它会生成控制器、偏孔记录和联合定位结果，再从已复核的装配中截取一个角。

```sh
python -m benchmarks.cover_demo runs/cover
python -m benchmarks.joint_coupon runs/cover/registered runs/corner
```

在 `runs/cover/registered/registration.json` 中，`holes_only_pose.pairs.lug_1.overlap_mm3` 约为 0.986。`constrained.shift_mm` 约为 [−0.275, 0]，`constrained.joint_margin_mm` 约为 0.175，`assembly_verified` 为真。`runs/cover/trial.csv` 是模拟数据。

使用自己的控制器时，请先在新目录运行前面的 `service_panel`，再运行下面两条命令。

```sh
python -m benchmarks.joint_coupon out/service_c out/corner
python -m tripo_prod.pattern_fit out/service_c/bottom_nominal.csv --sites bottom_1 bottom_2 bottom_3 bottom_4 --travel-mm 0 -o out/nominal.json
```

试件从第一角已校验的成品 STEP 截取，只裁上壳和底盖。安装块和两颗螺钉保留原件与坐标。检查 `out/corner/checks.json` 中的源文件摘要、切面位置、五件回读差体积以及十对零件中的七处预期接触。切边改变整壳刚度，适合局部试装，无法代替整件翘曲与锁付试验。

**首件实测**　保留 `bottom_nominal.csv` 作设计对照，复制空白的 `bottom_inspection.csv` 按样件编号填写，使用实测表路径再次执行第二条命令。所有值按 mm，保持 UTF-8 和原表头。每个要求的孔位应恰好出现一次。其他带平行轴圆柱沉孔的刚性板件可沿用同一格式，更换 `--sites` 的完整清单。

| 字段 | 量测约定 |
|---|---|
| `site` | 图纸孔号，示例 B1 对应 `bottom_1` |
| `screw_x_mm, screw_y_mm` | 固定件上的螺钉轴心，用攻丝孔轴定位 |
| `bore_x_mm, bore_y_mm, counter_x_mm, counter_y_mm` | 移动件的通孔和沉孔分别取轴心。先按同一夹具基准配准两件，禁止逐孔重置原点 |
| `bore_d_mm, counter_d_mm, shank_d_mm, head_d_mm` | 成品通孔、沉孔、螺杆外包络、螺钉头直径 |
| `gap_mm` | 底盖按壳口落座时，安装块底面 Z 减对应底盖支承面 Z。负值为干涉，正值为悬空。四块同高仍要查绝对高度 |

在固定转角下，求一组所有孔共用的底盖 XY 位移，最大化螺杆余隙、头部余隙及头部覆盖通孔的最小径向宽度。通孔和沉孔允许不同心。每项可行位移都是一个圆盘，按余量二分求圆盘公共交集。各孔单独能装或两两能装，都不足以推断整组能装。

- `--travel-mm` 是夹具及止口允许的平移半径，未证实时先用 0。可用 `--reserve-mm` 留统一的径向余量，用 `--max-gap-mm` 指定允许的正向悬空间隙，两者默认 0。间隙获准仍不代表贴合，负间隙不接受。未自动估计测量不确定度。
- `fit_at_datum` 检查原位，`fit_with_translation` 检查允许范围内的最佳位置。逐孔数值对应 `shift_mm`，`min_margin_mm` 已扣预留值，须大于数值阈值 1e-8 mm。退出码 0 表示指定条件下通过，1 表示不通过且已保存诊断，2 表示输入或文件错误。失败时的位移仅用于查因。输出路径必须是新文件。
- 假设各沉孔独立且互不重叠、螺钉头杆同轴、各轴平行于 Z、测点高度在平移范围内不变。若底盖移动，须另查止口、壳体、装配路径并重新测量贴合。此检查未验证倾斜轴、承压、螺纹、翘曲或疲劳，不得直接放行生产。

### 同时考虑止口与角块

圆形夹具行程不能代表壳体边界。可给 `pattern_fit` 加 `--stops stops.csv`。表头为 `name,nx,ny,clearance_mm`，每行对应一个独立限位，名称唯一。向量指向使净空减小的方向，程序将其归一化。净空是原位沿该方向还能移动的距离，须在 XY 平面计量。例如正 X 壁、右上斜角和负 X 方向台阶可分别写为

```csv
name,nx,ny,clearance_mm
right,1,0,0.4
corner,1,1,0.4
lug,-1,0,0.8
```

示例只列三个方向。使用时须提交全部实际限位。每个方向的余量等于原位净空减单位向量与平移量的点积。`--travel-mm` 仍限制夹具总行程。`--reserve-mm` 仅从孔组径向余量扣除。程序同时求解圆盘与半平面的交集，最大化孔组及各限位的共同最小余量。报告中 `min_margin_mm` 为孔组余量，`stop_slack_mm` 为逐向余量，`joint_margin_mm` 取两者最小值。通过还要求各支承面满足高度条件。

以下是与首页不同的对角偏移试验。对 C 版可从上壳、底盖毛坯 STEP 及原参数重建的角块毛坯自动取限位，并重放钻孔。例如将 `bottom_nominal.csv` 复制为 `out/trial.csv`，将每行 `bore_x_mm`、`counter_x_mm`、`bore_y_mm` 和 `counter_y_mm` 各减去 0.34，模拟同一次钻孔装夹偏移。

```sh
python -m benchmarks.register_cover out/service_c out/trial.csv out/registered --travel-mm 0.5
python -m tripo_prod.pattern_fit out/trial.csv --sites bottom_1 bottom_2 bottom_3 bottom_4 --travel-mm 0.5 --stops out/registered/stops.csv -o out/replay.json
```

- `register_cover` 使用完整的 `service_panel` 输出。只改变底盖通孔和沉孔的 XY 及直径，保留名义沉孔深度、螺钉与支承面。更换螺钉、移动角块或改变高度时，单独用 `pattern_fit` 复算，并更新对应 CAD。不能直接拿旧几何证明新零件可装。
- `tripo_prod.lip_stops.lip_stops(upper, base, lugs)` 适用于水平壳口、直线边和平面组成的单凸多边形开口与凸多边形止口。分别取内外壁，裁剪至止口高度带，按平面法向的 XY 投影计算顶点净空。固定角块与移动内圈的方向相反。`shell_N`、`lug_N` 按方向编号，角块项取同方向最紧者。曲面、复杂筋位及多开口需要另行建模。
- `registration.json` 对比只考虑孔组的解与加入限位的解，并列出底盖与另外 16 件的实体核查。共同余量不超过轮廓提取的数值阈值 1e-6 mm、实体验证失败或去掉底钉后的 25 mm 下退受阻，均不能作为装配通过。成功时再读回 `assembly.step` 与 `finished/`，核对 17 件及 136 对关系，查 `assembly_verified` 和 `checks.json`。输出属于补偿模拟，须另查外露接缝、真实夹具、表面处理及装配试验。
