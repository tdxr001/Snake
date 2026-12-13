"""画接线图：电池 → UBEC → PCA9685（舵机全部插在板子上）+ NodeMCU。
用法：python tools/plot_wiring.py data/sim_power.json 输出.png
"""
import json
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import FancyBboxPatch, Rectangle  # noqa: E402

res = json.load(open(sys.argv[1], encoding="utf-8"))
out = sys.argv[2]
plan = res["recommended"]
servo_ch, inj_ch = plan["servo_ch"], plan["inj_ch"]
ext_awg = plan.get("ext_awg", 26)
ext = {c["servo"]: c["ext_m"] for c in res["cables"]}
plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]
plt.rcParams["axes.unicode_minus"] = False
INK, INK2, SURF, PANEL = "#191919", "#666666", "#ffffff", "#f4f3ef"
RED, BLK, SIG, I2C, VCC = "#dc3c3d", "#191919", "#f2a600", "#257de0", "#6a4ce2"
LABEL_BG = dict(facecolor=SURF, edgecolor="none", pad=0.6)

fig, ax = plt.subplots(figsize=(15, 8.8), dpi=130, facecolor=SURF)
ax.set_xlim(0, 30.5)
ax.set_ylim(0, 17.4)
ax.axis("off")


def box(x, y, w, h, fc=PANEL):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.02,rounding_size=0.25",
                                facecolor=fc, edgecolor=INK2, lw=1.2))


def wire(pts, color, lw=2.0):
    xs, ys = zip(*pts)
    ax.plot(xs, ys, color=color, lw=lw, solid_capstyle="round", solid_joinstyle="round", zorder=3)


ax.text(0.4, 17.1, "接线图：12 个舵机全部插在 PCA9685 上，UBEC 从 4 个空通道的排针进电（板子上不焊）",
        ha="left", va="top", fontsize=13.5, color=INK, fontweight="bold")
ax.text(0.4, 16.35, "红 = 6 V 电源（每根红线都配一根黑 GND 线，图上没画），黄 = 舵机信号；舵机线不剪。"
        "UBEC 两根输出线剪掉插头，在板子外面各焊两根带插头的短线", ha="left", va="top",
        fontsize=9.5, color=INK2)

# ---------------- 电池、UBEC
box(0.4, 12.0, 4.5, 2.7)
ax.text(2.65, 14.4, "2S 锂电池 7.4 V", ha="center", va="top", fontsize=10.5, color=INK, fontweight="bold")
ax.text(2.65, 13.6, "放在紧挨头部的电池节\nXT30 → 保险丝 → UBEC\n用完拔掉电池", ha="center", va="top",
        fontsize=8.6, color=INK2, linespacing=1.35)
box(0.4, 6.9, 4.5, 4.2)
ax.text(2.65, 10.8, "UBEC 10A (2-6S)", ha="center", va="top", fontsize=10.5, color=INK, fontweight="bold")
ax.text(2.65, 10.05, "Hobbywing 30603000\n拨码 1、2、3 = 关、关、开\n→ 输出 6.0 V\n两根输出线剪掉插头\n平放在头部顶板上",
        ha="center", va="top", fontsize=8.5, color=INK2, linespacing=1.4)
wire([(1.8, 12.0), (1.8, 11.1)], RED, 3)
wire([(3.5, 12.0), (3.5, 11.1)], BLK, 3)

# ---------------- PCA9685
bx, by, bw, bh = 7.2, 6.4, 17.2, 4.8
ax.add_patch(FancyBboxPatch((bx, by), bw, bh, boxstyle="round,pad=0.02,rounding_size=0.3",
                            facecolor="#eef4fb", edgecolor=INK2, lw=1.2))
ax.text(bx + bw - 0.3, by + 0.3, "PCA9685 16 路舵机板（不改、不焊）", ha="right", va="bottom",
        fontsize=10.5, color=INK, fontweight="bold")
pitch = 0.9
x_ch = {}
y_pwm, y_vp, y_gnd = by + 3.1, by + 2.5, by + 1.9
for ch in range(16):
    gx = bx + 2.3 + ch * pitch + (ch // 4) * 0.6
    x_ch[ch] = gx
    for yy, col in ((y_pwm, SIG), (y_vp, RED), (y_gnd, BLK)):
        ax.add_patch(Rectangle((gx - 0.16, yy - 0.16), 0.32, 0.32, facecolor=col, edgecolor="none", zorder=4))
    ax.text(gx, y_pwm + 0.42, str(ch), ha="center", va="bottom", fontsize=8.5, color=INK)
    # 插头外壳（每个通道都插了东西）
    used = ch in servo_ch or ch in inj_ch
    if used:
        ec = RED if ch in inj_ch else INK2
        ax.add_patch(Rectangle((gx - 0.36, y_gnd - 0.36), 0.72, y_pwm - y_gnd + 0.72, facecolor="none",
                               edgecolor=ec, lw=1.4 if ch in inj_ch else 0.8, zorder=5))
for yy, name in ((y_pwm, "PWM"), (y_vp, "V+"), (y_gnd, "GND")):
    ax.text(bx + 1.75, yy, name, ha="right", va="center", fontsize=8, color=INK2)
for j, ch in enumerate(servo_ch):
    ax.text(x_ch[ch], by - 0.2, f"舵机{j}", ha="center", va="top", fontsize=7.8, color=INK, rotation=90,
            bbox=LABEL_BG, zorder=6)
for ch in inj_ch:
    ax.text(x_ch[ch], by - 0.2, "UBEC 进电", ha="center", va="top", fontsize=7.8, color=RED, rotation=90,
            fontweight="bold", bbox=LABEL_BG, zorder=6)
for ch in range(16):
    if ch not in servo_ch and ch not in inj_ch:
        ax.text(x_ch[ch], by - 0.2, "空着", ha="center", va="top", fontsize=7.8, color=INK2, rotation=90,
                bbox=LABEL_BG, zorder=6)
# 侧排针（已焊的那一端）
side = ["GND", "OE", "SCL", "SDA", "VCC", "V+"]
side_xy = {}
for k, name in enumerate(side):
    xx = bx + 2.3 + k * 0.95
    yy = by + 0.55
    side_xy[name] = (xx, yy)
    ax.add_patch(Rectangle((xx - 0.15, yy - 0.15), 0.3, 0.3, facecolor=INK2, edgecolor="none", zorder=4))
    ax.text(xx, yy + 0.27, name, ha="center", va="bottom", fontsize=7.8, color=INK)
ax.text(bx + 0.25, by + 0.62, "侧排针", ha="left", va="center", fontsize=7.8, color=INK2)

# ---------------- UBEC 两根输出线 → 板外焊点 → 进电通道（分组和仿真一致）
outs = plan.get("inj_groups") or [inj_ch[p::2] for p in range(2)]
for p, chs in enumerate(outs):
    y_lead = 9.9 - p * 1.6
    jx = 6.05 + p * 0.45
    wire([(4.9, y_lead), (jx, y_lead)], RED, 2.6)
    ax.text(4.98, y_lead - 0.12, f"输出线{p + 1}", ha="left", va="top", fontsize=7.8, color=INK2)
    if len(chs) > 1:
        ax.plot([jx], [y_lead], marker="o", ms=8, color=INK, zorder=6)
    for q, ch in enumerate(chs):
        ytop = by + bh + 0.5 + p * 0.95 + q * 0.42
        wire([(jx, y_lead), (jx, ytop), (x_ch[ch], ytop), (x_ch[ch], y_pwm + 0.36)], RED, 1.8)
if any(len(c) > 1 for c in outs):
    ax.text(0.5, 6.55, "● = 焊点（在板子外面，套热缩管）：\nUBEC 一根输出线 + 两根带插头的短线\n（短线只用红、黑两芯）",
            ha="left", va="top", fontsize=8.2, color=INK2, linespacing=1.4)

# ---------------- NodeMCU
nx, ny, nw, nh = 7.2, 0.3, 8.6, 3.0
box(nx, ny, nw, nh)
ax.text(nx + nw / 2, ny + 0.35, "NodeMCU V3（ESP8266）", ha="center", va="bottom", fontsize=10.5, color=INK,
        fontweight="bold")
pins = [("G", "GND", BLK), ("D1", "SCL", I2C), ("D2", "SDA", I2C), ("3V", "VCC", VCC), ("VIN", "V+", RED)]
for k, (npin, ppin, col) in enumerate(pins):
    xx = side_xy[ppin][0] - 0.47                     # 错开半格，线不重叠、不交叉
    ax.add_patch(Rectangle((xx - 0.16, ny + 2.45 - 0.16), 0.32, 0.32, facecolor=INK2, edgecolor="none", zorder=4))
    ax.text(xx, ny + 2.1, npin, ha="center", va="top", fontsize=9, color=INK, fontweight="bold")
    px, py = side_xy[ppin]
    ymid = ny + nh + 0.7
    wire([(xx, ny + 2.45), (xx, ymid), (px, ymid), (px, py)], col, 1.6)

# ---------------- 说明
notes = [
    "杜邦线 5 根（母对母）：",
    "    G–GND，D1–SCL，D2–SDA，3V–VCC，VIN–V+",
    "OE 不接：板上已经下拉，输出常开",
    "进电短线、舵机的插头都按同一个方向插：",
    "    黑/棕线朝 GND 那排，中间一根是 V+",
    "进电通道、空着的通道，固件里永远不出 PWM",
]
for k, t in enumerate(notes):
    ax.text(16.3, 3.3 - k * 0.52, t, ha="left", va="top", fontsize=8.5, color=INK)

# ---------------- 舵机和延长线
tx = 25.4
ax.text(tx, 16.5, "舵机（自带线约 29 cm）", ha="left", va="top", fontsize=10.5, color=INK, fontweight="bold")
ax.text(tx, 15.75, "舵机 j 装在第 j+1 节最前面", ha="left", va="top", fontsize=8.3, color=INK2)
for j, ch in enumerate(servo_ch):
    yy = 14.7 - j * 0.98
    e = ext[j]
    txt = "直接插" if e == 0 else f"+ {int(round(e * 100))} cm"
    ax.text(tx, yy, f"舵机 {j}", ha="left", va="center", fontsize=9, color=INK)
    ax.text(tx + 2.55, yy, f"通道 {ch}", ha="right", va="center", fontsize=9, color=INK)
    ax.text(tx + 4.9, yy, txt, ha="right", va="center", fontsize=8.8, color=INK2)
ax.text(tx, 14.7 - 12 * 0.98 + 0.25, f"延长线：一公一母，{ext_awg}AWG\n长度按上表买（留了余量）",
        ha="left", va="top", fontsize=8.3, color=INK2, linespacing=1.35)

fig.savefig(out, facecolor=SURF, bbox_inches="tight")
print("写好", out)
