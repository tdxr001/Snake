# Snake：flipper-snake 复刻笔记

复刻 [flipper-snake](https://meca-snake.github.io/flipper-snake/)（源码仓库 [MECA-SNAKE/flipper-snake](https://github.com/MECA-SNAKE/flipper-snake)）的蛇形机器人。
这里记录**已经定下来的改动、尺寸和理由**，以及生成这些零件的脚本，方便以后照着重做。

> **版权说明**：`3D-print/` 根目录下的 `*.stl` 是原作者的文件，原仓库**没有声明许可证**，默认版权归原作者。
> `modified_*`、`star_horn`、`wheels_fixed` 是在原版基础上改出来的。本仓库只用于个人复刻。
> 如果要把仓库设成公开，建议先删掉原版 STL 和改版零件，或者先征得原作者同意。

---

## 1. 我的硬件（和原版的区别）

| 项目 | 原版 | 我的 | 备注 |
|---|---|---|---|
| 舵机 | DS6225MG ×12 | **TBSK20**，270°，25T 金属花键 | 机身更高 → 叉子上臂抬高 5 mm（见 3.1） |
| 打印机 / 材料 | – | **Bambu X1C / PLA**，0.4 喷嘴 | |
| 关节轴承 | MR128 | **MR128（8×12×3.5）×12** | 孔和凸台尺寸按实测改了（见 3.2） |

**DS6225MG 参数**（Racerstar）：
- 最大 300°；800–2200 µs 对应 180°，500–2500 µs 对应 320°
- 40.5×20.2×40 mm，25.3 kg·cm
- 原版代码的脉宽是 800–2000 µs，在 DS6225MG 上约 154°

**TBSK20 的脉宽范围还没查到**，要实测（见 TODO）。假设它是 500–2500 µs = 270°，那同样 800–2000 µs 转出的角度只比原版多约 5%，步态参数基本不用改。

### 打印设置（X1C，已定）

- 层高 0.2，0.4 喷嘴
- X-Y 孔补偿 / 轮廓补偿 = 0
- 墙生成器 **classic**（星形盘测试用的是 arachne）
- 象脚补偿 0.15
- 摆放方向：`main_piece_first.3mf` 是正放；`main_piece_横板.3mf` 是侧放（轴承孔轴线变成水平）
- **轴承孔的松紧和摆放方向有关**：零件要和配合测试件用同一种方向打
- **主体零件侧放打**：STL 直接导入是竖着的，上臂下面 50 mm 全要支撑。按 30° 支撑角估算，main_piece 竖放约 90 cm³ 支撑、315 层，侧放约 21 cm³、185 层；同样设置下切片估计约 6 小时 vs 2 小时。
  用 `侧放/` 里的文件，或在旧项目里右键零件 → 替换为 STL。

---

## 2. 最终打印清单

| 文件 | 数量 | 说明 |
|---|---|---|
| `3D-print/modified_+5mm_bearing_disc/main_piece_+5mm_bearing_disc.stl` | 8 | 身体节：上臂 +5 mm + 轴承孔 Ø12.1/凸台 Ø8.0 + 星形孔中间扩成 Ø21（配金属圆盘，见 3.3.1）+ 走线孔加高到 7.3（见 3.3.2） |
| `3D-print/modified_+5mm_bearing_disc/piece_battery_+5mm_bearing_disc.stl` | 3 | 电池节：同上 |
| `3D-print/modified_+5mm_bearing_disc/head_piece_+5mm_bearing_disc.stl` | 1 | 头节：同上（头节没有凸台） |
| （同上三个的侧放版）`modified_+5mm_bearing_disc/侧放/*_侧放.stl` | – | 已经转成侧放，直接导入就是躺着的（见第 1 节打印方向） |
| `3D-print/Snake_Head.stl` | 1 | 原版 |
| `3D-print/head_fixation.stl` | 1 | 原版 |
| `3D-print/disc_adapter/圆盘星形舵盘_高{4,6,8}_M3x{6,8,10}.stl` | 12 | 配 Ø20 金属圆盘 ×12；按实测深度 d 选一档（见 3.3.1），**先打 1 个试装** |
| 轮子（见 3.4） | 26 | 原文写 28 个 = 14 根轴 ×2；**尾节 STL 原仓库里没有**，所以实际是 13 根轴、26 个轮 |
| `3D-print/wheel_axis.stl`（Ø2.6×37） | 13 | 轮轴，也可以换同直径的钢棒 |

- `3D-print/modified_+5mm/` 是只抬高、没改轴承孔的**中间版本，不要打**，留着做对比。
- 不用金属圆盘、直接用打印花键舵盘的话：主体零件换成 `modified_+5mm_bearing/` 里的三个，舵盘换成 `star_horn/star_horn_25T_{1,2,3}.stl`（先每档各打 1 个试装，选好档再打 12 个）。

---

## 3. 已经定下来的改动

### 3.1 叉子上臂抬高 5 mm（`tools/stretch_fork.py`）

- 原版的舵机耳朵架在 Z 32.5，上臂在 Z 45–53；TBSK20 机身更高，放不进去。
- 做法：在 Z = 33.5 处横切，把切面以上的顶点整体上移 5 mm，上臂变成 Z 50–58。
- 切面处只有竖直墙，所以墙被拉长 5 mm，其它特征一点不变：上臂厚度 8 mm、星形孔、轴承孔、凸台、舵机座。
- 三个零件（main / battery / head）都用默认参数（5 mm，Z 33.5）。

### 3.2 轴承孔和凸台（`tools/fix_bearing_fit.py`）——按测试件实测选定

原版两处都是"零间隙"，还用了少边数的多边形，打出来轴承塞不进：

| | 原版 | **改后** | 测试件档位 |
|---|---|---|---|
| 轴承孔（装 MR128 外圈） | Ø12.0 的 36 边形（边中点只有 Ø11.95），深 3.44 | **Ø12.1 正圆（128 边）**，深 3.44 不变 | **2 个点** |
| 凸台（插 MR128 内圈） | Ø8.0 的 30 边形，高 3.5 | **Ø8.0 正圆（128 边）**，高 3.5 不变 | **1 个点** |

- 位置：main / battery 的轴承孔在 (10, 95)，凸台在 (10, 10)；head_piece 的轴承孔在 (10, 87)，没有凸台。
- 轴承孔下面的 Ø9 通孔不变。孔深 3.44、轴承厚 3.5，所以轴承会凸出 0.06 mm（和原版一样）。
- 已核对：改动只在孔和凸台那一小块（Z −3.5…0）；外形尺寸不变；网格封闭。
- 测试件：`3D-print/bearing_fit_test/轴承配合测试_{平放,侧放}.stl`（`tools/make_bearing_fit_test.py`）。孔有 Ø12.0–12.4 五档，凸台有 Ø8.0–7.6 五档，用小圆点数标档位（1 点 = 原版尺寸）。

### 3.3 星形舵盘（`tools/make_star_horn.py`）

原版的星形孔是给原装舵盘用的。这里做一个 25T 花键的星形舵盘，直接插进上臂的星形孔：
- **星形**：6 个角，尖端半径 16.484，谷底半径 8.236，深 8，单边留 0.20 间隙。
  - 星形中心相对转轴偏了 (−0.355, +0.200) mm，原设计就是这样，舵盘照做。所以只有一个方向插得进去（顶面三角记号指向叉臂圆头）。
- **花键**：25T，平均半径有三档：1 = 3.017、2 = 3.067、3 = 3.117；齿高半幅 0.147；孔深 4.1。
- 其它：总高 7.5，M3 过孔 Ø3.3，顶部沉头 Ø6.4×1.4。
- 能不能打清楚：25T 齿距只有 0.77 mm、齿高 0.294。用 0.4 喷嘴估算能保留约 89% 齿高，0.2 喷嘴约 100%（见 `star_horn/花键齿形_打印还原度.png`）。
#### 3.3.1 金属圆盘方案（已选用）：星形孔中间扩圆 + 配套星形舵盘

脚本：`tools/widen_star_pocket.py`（改叉子）、`tools/make_disc_adapter.py`（星形舵盘）。
传力路线：金属花键 → 金属圆盘 → 4 颗 M3 → 打印的星形舵盘 → 叉子。打印件不再直接咬花键。

**买的圆盘**（店家图纸）：
- 铝合金，盘径 Ø20，盘片厚 2，总高 4.5（朝舵机那面是 Ø9、高 2.5 的花键轮毂）
- 25T 花键；中心有 M3 螺丝孔
- 4 个 M3 螺纹孔，对孔中心距 14（在 Ø14 圆上，每 90° 一个）

**叉子的改法**（`modified_+5mm_bearing_disc/`）：
- 原星形孔最窄处只有 Ø16.5，Ø20 圆盘过不去。
- 新孔 = 原星形孔 ∪ 以转轴为圆心的 **Ø21 圆**：只去掉星形"谷"里挡住圆盘的那一点材料，6 个星形角不动，整体还是星形。
- 圆盘到孔壁单边留 0.5 mm，可以从上面直接穿过星形孔装到舵机上，**叉子不用再加高**。
- 底子用的是 `modified_+5mm_bearing`：轴承孔 Ø12.1（2 点）、凸台 Ø8.0（1 点）不变。
- 已核对：三个零件只有上臂（Z 50–58）、转轴 10.6 mm 以内有变化，其它高度的截面完全一样。
  - piece_battery 上臂上面的电池盖板（Z 70–73）没碰。

**星形舵盘**（`disc_adapter/圆盘星形舵盘_高*.stl`）：
- 形状 = 新孔单边缩 0.20，中间 Ø20.6 的实心圆整块盖住圆盘，6 个角插在孔的 6 个角里传扭矩。
- 圆盘 **4 个孔全用**：M3 过孔 Ø3.4，孔边到外壁 ≥ 1.6 mm。
  - 孔在 45°/135°/225°/315°，避开 piece_battery 电池盖板那一侧，螺丝刀好伸进去。
- 中心 Ø6.5 通孔：放圆盘中心螺丝的头，螺丝刀也从这里伸进去拧。
- 底边 0.4 阶梯倒角（抵消象脚）；顶面三角记号指向叉臂圆头。
- 星形孔中心相对转轴偏了 (−0.355, +0.200)（原设计如此），舵盘照做，只有一个方向放得进去。
- 圆盘 4 孔对称 × 25 齿，装的时候能按 3.6° 一档转到和舵盘对上，舵机中位误差最多 ±1.8°，用代码微调。
- 受力：25 kg·cm 由 4 颗 M3 分担，每颗受剪约 90 N，远低于极限。
- 已核对：舵盘每个截面都在新孔里（间隙 0.2），圆盘在新孔里间隙 0.5；三档舵盘放在上臂 Z 46–58 的各种位置都不和三个零件干涉。

**高度要实测**：圆盘落到花键上以后在上臂里的高度，取决于舵机，模型里算不出来。
- 先打 1 个新叉子，套好后把圆盘从上面放进去压到花键上，用卡尺量**上臂顶面 → 圆盘顶面**的深度 **d**。
- 选**不超过 d 的最高一档**（d < 4 就用高 4，顶面会高出一点）：

| 档 | 舵盘高 | 螺丝 |
|---|---|---|
| 高 4 | 4 | M3×6 |
| 高 6 | 6 | M3×8 |
| 高 8 | 8 | M3×10 |

- 螺丝长度 = 舵盘高 + 盘片 2，螺尾刚好和盘片底面平齐。
- d 在两档之间也没关系：舵盘顶面低于上臂顶面一点，星形照样插在孔里。

**装配顺序**：
1. 舵机装进座子，叉子照常套好。
2. 圆盘（轮毂朝下）从上面穿过星形孔，压到舵机花键上，拧中心螺丝。
3. 星形舵盘从上面放进星形孔，贴在圆盘上。
4. 拧 4 颗 M3。

#### 3.3.2 走线孔加高到 7.3（`tools/enlarge_cable_window.py`）

- 每节中间下面（叉子竖墙底下、两个轮罩正上方）有两个沿蛇身方向的方孔，舵机线从这里穿过去。
- 这是整条走线通道最窄的地方：原来左孔 7.9 宽 × 7.03 高，右孔 8.0 宽 × 6.88 高；通道其它地方都有 13 mm 以上。
- 孔底是轮罩，只有 0.9 mm 厚，不能往下挖；孔顶是叉子竖墙，从 Z 18 一直实心到 Z 50。所以只把孔顶往上抬：
  - 左孔 z 10.91~18.21，右孔 z 11.07~18.37，**两个孔都是 7.3 高**，宽度、位置、孔底都不变。
  - main_piece / piece_battery 的孔在 y 48~60，head_piece 在 y 42~52。
- 孔口外面原来还有两处比新孔顶低，只抬孔顶的话线出孔口时实际只有 7.14 / 6.99：
  - main_piece / piece_battery 舵机那头（y 41.34~48）紧贴一堵 14 mm 厚的横墙，墙底在 z 18.06。在孔宽左右各多 1 mm 的范围里，墙底也抬到和孔顶一样高（削掉 0.15 / 0.31 mm）。
  - 另一头（y 60，head 是 y 52）右边那根梁比孔口多伸出 0.05 mm，梁底也在 18.06。在右孔宽 ±1 mm 里削掉。这么薄本来也打不出来，但量的时候会量到它。
- 已核对：
  - 两个孔从一头到另一头最窄处都是 7.300（原来 7.031 / 6.875）。
  - 孔宽 ±1 mm、孔底到新孔顶这个范围以外，截面完全一样；零件封闭。
- 在切片软件里量：
  - 点孔口的竖棱就是 7.3（每条棱是一整段）。也可以选孔底面和孔顶面量距离。
  - head_piece 舵机那头（y 42）的竖棱只有 2.7 / 2.9，那是原来的形状：墙在 z 15.5 以下还往外延伸。要量就量另一头。
- 只改了 `modified_+5mm_bearing_disc/` 这一版（现在要打的版本）。

### 3.4 轮子（`tools/make_wheel.py`、`tools/make_oring_wheel.py`）

**原版的问题**：`wheels.stl` 的轴孔 Ø4.0，可是轴只有 Ø2.6（零件上的轴孔是 Ø3.0）。
- 受压后轮子被顶起：轴孔里抬 0.2 mm，再加上 (轴孔 − 2.6)/2。轮子本来只比底面多伸出约 0.6 mm，这样一抬就碰不到地，变成肚皮拖地。
- 仿真速度只有 21 mm/周期（见 3.5）。

**轮槽空间**：
- 轮槽约 8 mm 宽，在 x ≈ −3…5 和 16…24。
- 上面有罩子（z ≈ 10），外径最大能放约 Ø17。
- 零件上的轴孔：Ø3.0，在 y 58.28、z −1.72（head_piece 在 y −47.72 和 50.28）。

**已做的轮子**（都是宽 7、轴孔 Ø3.0，平放打印不用支撑）：

| 文件 | 外径 | 说明 |
|---|---|---|
| `wheels_fixed/wheel_D7.8_bore3.0.stl` | Ø7.77 | 原版外形，只改轴孔 |
| `wheels_fixed/wheel_D9_bore3.0.stl` | Ø9 | 外形整体放大 |
| `wheels_fixed/wheel_oring_6x2_OD10.4.stl` | 套圈后 ≈ Ø10.4 | **首选**：配 O 型圈当轮胎 |
| `wheels_fixed/3种轮子测试.stl` | – | 原版 / Ø7.77 / Ø9 各 2 个，一盘试打 |

**O 型圈轮（首选）**：
- O 型圈规格：**内径 6 × 线径 2**（很多店写成"外径 10 × 2"）。
- 轮子尺寸：凹槽底 Ø6.6（圈被撑大 10%，抱得紧）；凹槽深 1.1、宽 2.3、底角倒角 0.5；轮缘 Ø8.8，倒角 0.3；两侧 45° 锥面。
- 套上后：线径约 1.91，总外径约 **Ø10.41**，胎面比轮缘高 0.81；受压后离地间隙约 1.43 mm。
- 示意图：`wheels_fixed/O型圈轮子说明.png`。

**结论**：
- O 型圈轮最快：718 mm/周期，最大关节力矩约 2.6 kg·cm。
- 不想加胎就用 PLA Ø9：522 mm/周期，约 1.8 kg·cm。
- 原版轮子（Ø4 孔）基本走不动。
- **以上都是仿真，还没实测。**

### 3.5 轮径仿真（`tools/sim_wheel_size.py`）

**模型**：
- 准静态：每一时刻合力、合力矩为 0。
- 13 节，12 个关节，节距 85 mm。
- 14 根轮轴，每根承重相同；身体节的轴在前关节后 48.28，头节两根在 36.72 / 134.72。
- 轮子摩擦是椭圆各向异性库仑摩擦（最大耗散）。每一步用凸牛顿法求耗散最小值。
- 滚动方向：μ_f = 0.3·1.3/R + δ/R（轴孔摩擦 + 滚动阻力）；侧向：μ_t。
  - PLA：μ_t 0.3，δ 0.05
  - 橡胶：μ_t 0.8，δ 0.15
- 肚皮拖地的比例 = P(地面起伏 > 离地间隙)，σ = 0.4 mm。
- 步态：φ_j = 30°·sin(2πt − j·30°)。

**结果**（mm/周期，看相对趋势，不是绝对速度）：

| 外径 | 7.77 | 8.5 | 9 | 10 | 12 | 16 |
|---|---|---|---|---|---|---|
| PLA 轮（Ø3 孔） | 252 | 459 | 522 | 573 | 626 | 681 |
| 橡胶胎 | 549 | – | 699 | 715 | 727 | 738 |

- 原版 `wheels.stl`（Ø4 孔）：**21**。
- O 型圈 Ø10.4：**718**；同尺寸 PLA：586。
- O 型圈侧向摩擦 μ_t 取 0.4 / 0.6 / 0.8 / 1.0 时，速度为 610 / 690 / 718 / 730。
- 规律：比 Ø10 更大，好处就很小了。最关键的是**轴孔不能松**，以及**侧向要抓地**。
- 数据：`data/sim_wheel_size.json`，轮槽间隙扫描在 `data/wheel_slot_sweep.json`。图：`wheels_fixed/轮子大小仿真.png`。

### 3.6 草地（只做了分析，没做零件）

- 只在最前面加一个电机不够：大约 2 N 牵引力，需要 8–17 N。
- **推荐**：在外侧加 Ø40–50 的薄圆盘大轮，Ø3 钢轴。关节弯到约 60° 以内不打架，离地约 20 mm。
- 备选：每节一个 N20 减速电机 + TB6612 驱动，或者改履带。

---

## 4. TODO（还没定 / 没验证）

- [ ] **实测 TBSK20 脉宽范围**：给 500 / 1500 / 2500 µs，量转角，再决定代码里的脉宽映射。
- [ ] 打 `3种轮子测试.stl` 和 O 型圈轮，在地上实测。
- [ ] 用改好的整件验证轴承配合（目前只在测试件上试过）。
- [ ] 尾节 STL 原仓库缺失，需要自己画或找原作者要。
- [ ] **金属圆盘方案**：先打 1 个新叉子 + 1 个星形舵盘，试圆盘能不能穿过星形孔、孔位对不对；量深度 d 选舵盘档位。
- [ ] （可选）草地外置大轮。

---

## 5. 脚本用法

依赖：Python 3 + `numpy trimesh shapely manifold3d scipy matplotlib`（`stretch_fork.py` 只要 numpy）。

```powershell
pip install numpy trimesh shapely manifold3d scipy matplotlib
```

按顺序重新生成全部零件（已核对：和仓库里的文件一致）：

```powershell
# 1) 上臂抬高 5 mm（三个零件都一样）
python tools/stretch_fork.py 3D-print/main_piece.stl 3D-print/modified_+5mm/main_piece_+5mm.stl
# 2) 换成实测合适的轴承孔 Ø12.1 / 凸台 Ø8.0
python tools/fix_bearing_fit.py 3D-print/modified_+5mm/main_piece_+5mm.stl 3D-print/modified_+5mm_bearing/main_piece_+5mm_bearing.stl 12.1 8.0
# 星形舵盘（三档花键，星形单边间隙 0.20）
python tools/make_star_horn.py 3D-print/main_piece.stl 3D-print/star_horn 0.20
# 3) 星形孔中间扩成 Ø21，配金属圆盘（三个零件都一样）
python tools/widen_star_pocket.py 3D-print/modified_+5mm_bearing/main_piece_+5mm_bearing.stl 3D-print/modified_+5mm_bearing_disc/main_piece_+5mm_bearing_disc.stl 21
# 4) 走线孔加高到 7.3（原地改）
python tools/enlarge_cable_window.py 3D-print/modified_+5mm_bearing_disc/main_piece_+5mm_bearing_disc.stl 3D-print/modified_+5mm_bearing_disc/main_piece_+5mm_bearing_disc.stl 7.3
# 5) 转成侧放
python tools/lay_on_side.py 3D-print/modified_+5mm_bearing_disc/main_piece_+5mm_bearing_disc.stl 3D-print/modified_+5mm_bearing_disc/侧放/main_piece_+5mm_bearing_disc_侧放.stl
# 配金属圆盘的星形舵盘（默认出 高 4/6/8 三档，星形单边间隙 0.20）
python tools/make_disc_adapter.py 3D-print/main_piece.stl 3D-print/disc_adapter
# 轮子
python tools/make_wheel.py 3D-print/wheels_fixed/wheel_D9_bore3.0.stl 9 3.0
python tools/make_oring_wheel.py 3D-print/wheels_fixed/wheel_oring_6x2_OD10.4.stl 6 2.0 6.6
python tools/make_wheel_test_plate.py
# 轴承配合测试件
python tools/make_bearing_fit_test.py 3D-print/bearing_fit_test
# 仿真和图
python tools/sim_wheel_size.py data/sim_wheel_size.json
python tools/plot_sim.py data/sim_wheel_size.json 3D-print/wheels_fixed/轮子大小仿真.png
python tools/plot_oring.py 3D-print/wheels_fixed/O型圈轮子说明.png
python tools/plot_disc_adapter.py 3D-print/modified_+5mm_bearing_disc/main_piece_+5mm_bearing_disc.stl 3D-print/main_piece.stl 3D-print/disc_adapter/预览图_圆盘星形舵盘.png
```

| 脚本 | 作用 |
|---|---|
| `stretch_fork.py` | 叉子上臂整体抬高 |
| `fix_bearing_fit.py` | 自动找到轴承孔和凸台，换成指定直径的正圆 |
| `make_bearing_fit_test.py` | 轴承孔 / 凸台五档配合测试件 |
| `make_star_horn.py` | 25T 星形舵盘（三档花键） |
| `widen_star_pocket.py` | 星形孔中间扩圆，让金属圆盘穿过去 |
| `enlarge_cable_window.py` | 走线孔加高（抬孔顶 + 孔口外低的地方，再把棱上多余的点合并） |
| `lay_on_side.py` | 转成侧放，直接导入就是躺着的 |
| `make_disc_adapter.py` | 配金属圆盘的星形舵盘（三档高度） |
| `make_wheel.py` | 原版外形的小轮，可改外径和轴孔 |
| `make_oring_wheel.py` | 配 O 型圈的加深凹槽轮 |
| `make_wheel_test_plate.py` | 三种轮子各 2 个拼成一盘 |
| `sim_wheel_size.py` | 轮径和摩擦对爬行速度的影响（仿真） |
| `plot_sim.py` / `plot_oring.py` / `plot_disc_adapter.py` | 画上面几张图 |
