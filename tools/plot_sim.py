"""画 3D-print/wheels_fixed/轮子大小仿真.png。
用法：python plot_sim.py data/sim_wheel_size.json 输出.png
"""
import json, sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

res = json.load(open(sys.argv[1], encoding="utf-8"))
out = sys.argv[2]
plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]
plt.rcParams["axes.unicode_minus"] = False
INK, INK2, GRID, SURF = "#0b0b0b", "#52514e", "#e4e3df", "#fcfcfb"
COL = {"PLA 轮": "#2a78d6", "橡胶胎": "#eb6834"}
LABEL = {"PLA 轮": "PLA 轮子（不加胎）", "橡胶胎": "套 O 型圈橡胶胎"}

fig, axes = plt.subplots(1, 2, figsize=(11, 4.6), dpi=140, facecolor=SURF,
                         gridspec_kw=dict(width_ratios=[1.35, 1]))
ax, ax2 = axes
for a in axes:
    a.set_facecolor(SURF)
    for s in ("top", "right"):
        a.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        a.spines[s].set_color(GRID)
    a.tick_params(colors=INK2, labelsize=9)
    a.grid(axis="y", color=GRID, lw=0.8)
    a.set_axisbelow(True)

# 左：爬行速度
for name in ("PLA 轮", "橡胶胎"):
    d = res[name]
    x = [r["od"] for r in d]; y = [r["speed"] for r in d]
    ax.plot(x, y, color=COL[name], lw=2, marker="o", ms=5, mec=SURF, mew=1.5, label=LABEL[name])
    i = x.index(12.0)
    ax.annotate(LABEL[name], (x[i], y[i]), xytext=(0, 9 if name == "橡胶胎" else -12), textcoords="offset points",
                ha="center", va="bottom" if name == "橡胶胎" else "top", fontsize=9, color=INK)
o = res["原版 wheels.stl"]
ax.plot([o["od"]], [o["speed"]], marker="X", ms=9, color=INK2, ls="none", label="原版 wheels.stl（轴孔 Ø4）")
ax.annotate("原版 wheels.stl\n（轴孔Ø4，肚皮拖地）", (o["od"], o["speed"]), xytext=(10, 4),
            textcoords="offset points", fontsize=8.5, color=INK2, va="bottom")
ax.axvline(17, color=INK2, lw=1, ls=(0, (4, 3)))
ax.text(16.9, ax.get_ylim()[1] * 0.04, "轮罩装得下\n的上限 Ø17", ha="right", fontsize=8.5, color=INK2)
ax.set_xlim(7, 19.5)
ax.set_xlabel("轮子外径（mm，含轮胎）", color=INK, fontsize=10)
ax.set_ylabel("每个摆动周期前进（mm）", color=INK, fontsize=10)
ax.set_title("爬行速度 vs 轮子外径", color=INK, fontsize=12, loc="left")
ax.legend(fontsize=8.5, frameon=False, loc="lower center", bbox_to_anchor=(0.5, 0.2), labelcolor=INK)

# 右：受压后离地间隙
for name in ("PLA 轮", "橡胶胎"):
    d = res[name]
    ax2.plot([r["od"] for r in d], [r["clearance"] for r in d], color=COL[name], lw=2,
             marker="o", ms=5, mec=SURF, mew=1.5, label=LABEL[name])
ax2.axhspan(-0.5, 0.8, color="#f2f1ed", zorder=0)
ax2.text(15.8, 0.15, "< 0.8 mm：地面稍不平\n肚皮就会蹭地", ha="right", fontsize=8.5, color=INK2)
ax2.axhline(0, color=INK2, lw=1)
ax2.plot([7.77], [-0.29], marker="X", ms=9, color=INK2, ls="none")
ax2.annotate("原版 -0.29（碰不到地）", (7.77, -0.29), xytext=(8, -2), textcoords="offset points", fontsize=8.5, color=INK2)
ax2.set_xlim(7, 16.5); ax2.set_ylim(-0.5, 4.6)
ax2.set_xlabel("轮子外径（mm，含轮胎）", color=INK, fontsize=10)
ax2.set_ylabel("受压后轮子比底面多伸出（mm）", color=INK, fontsize=10)
ax2.set_title("离地间隙", color=INK, fontsize=12, loc="left")
ax2.legend(fontsize=8.5, frameon=False, loc="upper left", labelcolor=INK)

fig.text(0.01, 0.005, "准静态摩擦模型：13 节、12 关节、14 根轮轴，振幅 30°、相位差 30°。摩擦系数为估计值，看趋势，不看绝对数值。",
         fontsize=8, color=INK2)
fig.tight_layout(rect=(0, 0.03, 1, 1))
fig.savefig(out, facecolor=SURF)
print("saved", out)
