"""画供电仿真图（数据来自 sim_power.py）。
用法：python tools/plot_power.py data/sim_power.json 输出.png
"""
import json
import math
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402
from matplotlib.patches import Rectangle  # noqa: E402

res = json.load(open(sys.argv[1], encoding="utf-8"))
out = sys.argv[2]
plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]
plt.rcParams["axes.unicode_minus"] = False
INK, INK2, GRID, SURF = "#191919", "#666666", "#e4e3df", "#ffffff"
BLUE, ORANGE = "#257de0", "#f47230"                       # 参考色板第 1、2 槽（前三槽两两都过色弱检查）
GOOD, WARN, CRIT = "#0aac23", "#fbb315", "#dc3c3d"        # 状态色，配图标和文字用

P = res["params"]
T = res["topologies"]
names = list(T.keys())
surf_hi = list(P["surfaces"].keys())[-1]
K_CRAWL = f"爬行 {surf_hi} 周期{res['fastest_period_s']:g}s"
K_CONC = f"伸缩前进(concertina) {surf_hi}"
K_EXT = "爬行 极端参数（App 能调到的最坏）"
STALL_COLS = (1, 2, 4)                                     # 热图里画的堵转个数（脚注的压降范围也按这几列）
cols = [
    (K_CRAWL, "蜿蜒爬行\n高摩擦·最快"),
    (K_EXT, "步态参数\n最极端"),
    (K_CONC, "伸缩前进\n高摩擦"),
    ("堵转 1 个", "堵转\n1 个"),
    ("堵转 2 个", "堵转\n2 个"),
    ("堵转 4 个", "堵转\n4 个"),
    ("上电 依次(间隔0.4s)", "上电\n依次启动"),
    ("步态突然开始", "步态\n突然开始"),
    ("上电 12个同时", "上电\n12个同时"),
]
V_OK, V_LOW = 5.0, 4.5
V_LOGIC = P["logic"]["vin_min"]


def status(v):
    if v >= V_OK:
        return GOOD, "√"
    if v >= V_LOW:
        return WARN, "!"
    return CRIT, "×"


fig = plt.figure(figsize=(16, 11.4), dpi=130, facecolor=SURF)
gs = fig.add_gridspec(2, 4, height_ratios=[1.42, 1], hspace=0.15, wspace=0.34,
                      left=0.055, right=0.985, top=0.93, bottom=0.075)

# ---------------- 上：表格热图（板上 V+ 排最低电压）
ax = fig.add_subplot(gs[0, :])
ax.set_facecolor(SURF)
nr, nc = len(names), len(cols)
x0 = 3.3                                                   # 左边留给方案名
rec = res["recommended"]["name"]
for i, tn in enumerate(names):
    y = nr - 1 - i
    is_rec = tn == rec
    ax.text(x0 - 0.12, y + 0.46, ("【推荐】" if is_rec else "") + tn, ha="right", va="center", fontsize=10,
            color=INK, fontweight="bold" if is_rec else "normal")
    if is_rec:
        ax.add_patch(Rectangle((x0 - 0.05, y - 0.04), nc + 0.06, 1.0, facecolor="none", edgecolor=INK,
                               lw=1.4))
    for j, (key, _) in enumerate(cols):
        typ = T[tn]["typ"][key]["v_rail_min"]
        hi = T[tn]["high"][key]["v_rail_min"]
        col, icon = status(min(typ, hi))
        ax.add_patch(Rectangle((x0 + j, y), 0.96, 0.92, facecolor=col, alpha=0.28, lw=0))
        ax.text(x0 + j + 0.48, y + 0.58, f"{icon} {typ:.2f}", ha="center", va="center", fontsize=10.5,
                color=INK, fontweight="bold")
        ax.text(x0 + j + 0.48, y + 0.24, f"最坏 {hi:.2f}", ha="center", va="center", fontsize=8, color=INK2)
for j, (_, lab) in enumerate(cols):
    ax.text(x0 + j + 0.48, nr + 0.08, lab, ha="center", va="bottom", fontsize=9.5, color=INK)
ax.set_xlim(0, x0 + nc + 0.02)
ax.set_ylim(-1.6, nr + 1.0)
ax.axis("off")
ax.set_title("PCA9685 板上 V+ 排的最低电压（V）（TBSK20 标称 5–8.4 V）；颜色和图标按两组参数里较差的一组判",
             loc="left", fontsize=12.5, color=INK, pad=2)
legend = [(GOOD, "√", f"≥ {V_OK:g} V：舵机在标称范围内"),
          (WARN, "!", f"{V_LOW:g}–{V_OK:g} V：能动，低于标称"),
          (CRIT, "×", f"< {V_LOW:g} V：舵机抖、NodeMCU 可能重启")]
for k, (c, ic, txt) in enumerate(legend):
    xx = x0 + k * 2.75
    ax.add_patch(Rectangle((xx, -0.62), 0.3, 0.38, facecolor=c, alpha=0.28, lw=0))
    ax.text(xx + 0.15, -0.43, ic, ha="center", va="center", fontsize=9, color=INK, fontweight="bold")
    ax.text(xx + 0.4, -0.43, txt, ha="left", va="center", fontsize=8.8, color=INK2)
bt = P["battery"]
st_typ, st_hi = bt["corner_state"]["typ"], bt["corner_state"]["high"]
ax.text(0.0, -0.43, f"粗体 = 典型：电池{st_typ}（{bt['voc'][st_typ]:g} V）\n"
        f"最坏 = 电池{st_hi}（{bt['voc'][st_hi]:g} V）、内阻大，\n接触电阻 ×2、线阻 ×1.3、铜皮 ×1.4，\n"
        "舵机电流偏大，电机电流全部从电源取",
        ha="left", va="center", fontsize=8.0, color=INK2, linespacing=1.3)
# 脚注里的压降：舵机插的那一路 V+ 排减舵机端电压（sim_power 的 lead_drop_max / stalled_drop_min/max）。
# 只算典型参数下电源撑得住的格子（典型 V+ ≥ V_LOW）：电源限流塌下去的格子（LM2596、M5 堵 2 个以上）
# 舵机拿不到电流，压降接近 0，不代表"正在用力"的舵机。伸缩前进取最用力的那个舵机；
# 堵转取堵住的舵机、热图里那几列的所有放法，范围往外取整（保证所有值都在里面）。
st_keys = [f"堵转 {k} 个" for k in STALL_COLS]
ok = [(tn, k) for tn in names for k in [K_CONC] + st_keys if T[tn]["typ"][k]["v_rail_min"] >= V_LOW]
conc_typ = max(T[tn]["typ"][k]["lead_drop_max"] for tn, k in ok if k == K_CONC)
conc_hi = max(T[tn]["high"][k]["lead_drop_max"] for tn, k in ok if k == K_CONC)
stall_lo = min(T[tn]["typ"][k]["stalled_drop_min"] for tn, k in ok if k != K_CONC)
stall_hi = max(T[tn]["typ"][k]["stalled_drop_max"] for tn, k in ok if k != K_CONC)
stall_worst = max(T[tn]["high"][k]["stalled_drop_max"] for tn, k in ok if k != K_CONC)
print(f"脚注压降：伸缩前进 典型 {conc_typ:.3f} V、最坏 {conc_hi:.3f} V；堵住的 典型 {stall_lo:.3f}–{stall_hi:.3f} V、"
      f"最坏 {stall_worst:.3f} V（不算的格子：{[(tn[:3], k) for tn in names for k in [K_CONC] + st_keys if (tn, k) not in ok]}）")
lo_s, hi_s = f"{math.floor(stall_lo * 10) / 10:.1f}", f"{math.ceil(stall_hi * 10) / 10:.1f}"
ax.text(0.0, -1.40, f"正在用力的舵机自己的端电压比 V+ 排还低（它自己那根线上的压降）：伸缩前进约 {conc_typ:.1f} V"
        f"（最坏 {conc_hi:.1f} V），堵住的那个 {lo_s}–{hi_s} V（最坏 {math.ceil(stall_worst * 10) / 10:.1f} V）。"
        "堵转取 12 选 k 所有放法里最坏的。延长线按 26AWG。", ha="left", va="center", fontsize=8.3, color=INK2)


def style(a):
    a.set_facecolor(SURF)
    for s in ("top", "right"):
        a.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        a.spines[s].set_color(GRID)
    a.tick_params(colors=INK2, labelsize=9)
    a.grid(axis="y", color=GRID, lw=0.8)
    a.set_axisbelow(True)


rec = res["recommended"]["name"]
tr = res["startup_trace"][rec]
tmax = 1.3
ts = [t for t in tr["t_stg"] if t <= tmax]

# ---------------- 下 1：上电总电流
a1 = fig.add_subplot(gs[1, 0])
style(a1)
a1.plot(tr["t"], tr["i_sim"], color=ORANGE, lw=2)
a1.plot(ts, tr["i_stg"][:len(ts)], color=BLUE, lw=2)
ub = P["ubec"]
a1.axhline(ub["i_cont"], color=INK2, lw=1, ls=(0, (4, 3)))
a1.axhline(ub["i_peak"], color=INK2, lw=1, ls=(0, (1, 2)))
a1.text(tmax, ub["i_cont"] + 0.4, f"UBEC 持续 {ub['i_cont']:g} A", ha="right", va="bottom", fontsize=8.5,
        color=INK2)
a1.text(tmax, ub["i_peak"] + 0.4, f"UBEC 峰值 {ub['i_peak']:g} A（按限流算）", ha="right", va="bottom",
        fontsize=8.5, color=INK2)
a1.annotate("12 个同时上电", (0.03, 15), xytext=(0.2, 15.5), fontsize=9.5, color=INK,
            arrowprops=dict(arrowstyle="-", color=INK2, lw=0.8))
a1.text(0.45, 5.2, "固件依次启动\n（每 0.4 s 一个）", color=INK, fontsize=9.5, ha="left")
a1.set_xlim(0, tmax)
a1.set_ylim(0, 24)
a1.set_xlabel("上电后时间（s）", color=INK, fontsize=10)
a1.set_ylabel("UBEC 输出总电流（A）", color=INK, fontsize=10)
a1.set_title("上电电流（推荐接法）", loc="left", fontsize=11.5, color=INK)

# ---------------- 下 2：NodeMCU 供电电压
a2 = fig.add_subplot(gs[1, 1])
style(a2)
a2.plot(tr["t"], tr["v_logic_sim"], color=ORANGE, lw=2)
a2.plot(ts, tr["v_logic_stg"][:len(ts)], color=BLUE, lw=2)
a2.axhline(V_LOGIC, color=CRIT, lw=1, ls=(0, (4, 3)))
a2.text(tmax, V_LOGIC - 0.07, f"× 低于 {V_LOGIC:g} V，3.3 V 稳不住", ha="right", va="top", fontsize=8.5,
        color=INK)
vmin_sim = min(v for v in tr["v_logic_sim"] if v is not None)
a2.annotate("12 个同时上电", (0.008, vmin_sim + 0.03), xytext=(0.12, 4.75), fontsize=9.5, color=INK,
            arrowprops=dict(arrowstyle="-", color=INK2, lw=0.8))
a2.text(0.45, 5.45, "固件依次启动", color=INK, fontsize=9.5)
a2.set_xlim(0, tmax)
a2.set_ylim(3.0, 6.3)
a2.set_xlabel("上电后时间（s）", color=INK, fontsize=10)
a2.set_ylabel("NodeMCU VIN（V）", color=INK, fontsize=10)
a2.set_title("NodeMCU 从 PCA9685 侧排针取电", loc="left", fontsize=11.5, color=INK)

# ---------------- 下 3：最容易发热的那一点（电流 / 额定）
a3 = fig.add_subplot(gs[1, 2])
style(a3)
RAMP = ["#9dc8f7", "#519ced", "#1b64be"]                 # 蓝色顺序色阶 200 / 350 / 550：越深越重
rating = P["pin_rating_a"]
r_sl = P["gnd_sliver_rating_a"]


def pick(prefix):
    return next(n for n in names if n.startswith(prefix))


hot = [
    (pick("T1 "), "T1 端子台\nGND 细铜条", lambda d: d["sliver_i_peak"] / r_sl),
    (pick("T2"), "T2 直接插\nUBEC 插头", lambda d: d["hot_contact_peak"] / rating),
    (pick("T3 "), "T3 Y 线\nUBEC 插头", lambda d: d["hot_contact_peak"] / rating),
    (pick("T3s"), "T3s 焊4头\n板上插针", lambda d: d["hot_contact_peak"] / rating),
]
hot_cols = [(K_CONC, "伸缩前进（高摩擦）"), ("堵转 2 个", "堵转 2 个"), ("堵转 4 个", "堵转 4 个")]
xs = list(range(len(hot)))
w = 0.26
vmax = 0.0
for k, (key, lab) in enumerate(hot_cols):
    vals = [100 * fn(T[tn]["typ"][key]) for tn, _, fn in hot]
    vmax = max(vmax, max(vals))
    bars = a3.bar([x + (k - 1) * w for x in xs], vals, width=w - 0.03, color=RAMP[k], label=lab)
    if key == "堵转 4 个":
        for b, v in zip(bars, vals):
            a3.text(b.get_x() + b.get_width() / 2, v + 4, f"{v:.0f}", ha="center", va="bottom", fontsize=8,
                    color=INK, bbox=dict(facecolor=SURF, edgecolor="none", pad=0.4))
a3.axhline(100, color=CRIT, lw=1, ls=(0, (4, 3)), label=f"额定：插针 {rating:g} A，GND 细铜条约 {r_sl:g} A")
a3.set_xticks(xs)
a3.set_xticklabels([lab for _, lab, _ in hot], fontsize=8.3)
a3.set_ylim(0, max(300, 50 * math.ceil(vmax * 1.25 / 50)))
a3.set_ylabel("最热那一点的电流 / 额定（%）", color=INK, fontsize=10)
a3.set_title("最容易发热的地方（典型参数，峰值）", loc="left", fontsize=11.5, color=INK)
a3.legend(fontsize=8.0, frameon=False, loc="upper right", labelcolor=INK)

# ---------------- 下 4：电池状态
a4 = fig.add_subplot(gs[1, 3])
style(a4)
sw = res["battery_sweep"]
states = list(bt["voc"].keys())
xs = list(range(len(states)))
for key, colr in ((K_CONC, BLUE), ("堵转 4 个", ORANGE)):
    for rlab, ls in (("新电池", "-"), ("旧电池", (0, (4, 2)))):
        ys = [sw[f"{st} {bt['voc'][st]} V，{rlab}"][key]["v_rail_min"] for st in states]
        a4.plot(xs, ys, color=colr, lw=2, ls=ls, marker="o", ms=5)
a4.axhline(V_OK, color=INK2, lw=1, ls=(0, (1, 2)))
a4.text(0, V_OK + 0.03, f"舵机标称下限 {V_OK:g} V", ha="left", va="bottom", fontsize=8.5, color=INK2)
a4.axhline(V_LOGIC, color=CRIT, lw=1, ls=(0, (4, 3)))
a4.text(len(xs) - 1, V_LOGIC + 0.03, f"NodeMCU {V_LOGIC:g} V", ha="right", va="bottom", fontsize=8.5, color=INK)
a4.set_xticks(xs)
a4.set_xticklabels([f"{st}\n{bt['voc'][st]:g} V" for st in states], fontsize=8.5)
a4.set_ylim(4.0, 6.2)
a4.set_ylabel("V+ 排最低电压（V）", color=INK, fontsize=10)
a4.set_title("电池电量的影响（推荐接法）", loc="left", fontsize=11.5, color=INK)
hand = [Line2D([], [], color=BLUE, lw=2), Line2D([], [], color=ORANGE, lw=2),
        Line2D([], [], color=INK2, lw=1.5), Line2D([], [], color=INK2, lw=1.5, ls=(0, (4, 2)))]
a4.legend(hand, ["伸缩前进（高摩擦）", "堵转 4 个", f"新电池 {bt['r_int_ohm']['typ'] * 1000:.0f} mΩ",
                 f"旧电池 {bt['r_int_ohm']['high'] * 1000:.0f} mΩ"],
          fontsize=8.0, frameon=False, loc="lower left", labelcolor=INK, ncol=2)

fig.suptitle("12 个舵机全部插在 PCA9685 上：几种供电接法的仿真比较", x=0.055, ha="left", fontsize=14.5, color=INK)
fig.savefig(out, facecolor=SURF)
print("写好", out)
