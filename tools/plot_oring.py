"""画 3D-print/wheels_fixed/O型圈轮子说明.png（O 型圈规格 + 轮子剖面）。
用法：python plot_oring.py 输出.png
"""
import os
import sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Polygon as MPoly, Wedge
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from make_oring_wheel import profile
plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]
plt.rcParams["axes.unicode_minus"] = False
INK, INK2, SURF = "#0b0b0b", "#52514e", "#fcfcfb"
PLA, RUB = "#c9d9ee", "#eb6834"

fig, (a1, a2) = plt.subplots(1, 2, figsize=(11, 5), dpi=140, facecolor=SURF, gridspec_kw=dict(width_ratios=[1, 1.25]))
for a in (a1, a2):
    a.set_facecolor(SURF); a.set_aspect("equal"); a.axis("off")

def dim(a, p0, p1, text, off=(0, 0), color=INK, ha="center", va="bottom", fs=10):
    a.annotate("", p1, p0, arrowprops=dict(arrowstyle="<->", color=color, lw=1.2, shrinkA=0, shrinkB=0))
    m = ((p0[0] + p1[0]) / 2 + off[0], (p0[1] + p1[1]) / 2 + off[1])
    a.text(*m, text, ha=ha, va=va, fontsize=fs, color=color)

# 左：O 型圈俯视
a1.add_patch(Wedge((0, 0), 5.0, 0, 360, width=2.0, color=RUB))
dim(a1, (-3, 0), (3, 0), "内径 6\n（中间孔的直径）", off=(0, 0.25))
dim(a1, (-5, -6.0), (5, -6.0), "外径 10 = 内径 6 + 2 × 线径 2", off=(0, -0.95), va="top")
a1.plot([-5, -5], [-5.8, 0], color=INK2, lw=0.6, ls=":"); a1.plot([5, 5], [-5.8, 0], color=INK2, lw=0.6, ls=":")
a1.annotate("", (5.0, 0), (3.0, 0), arrowprops=dict(arrowstyle="<->", color=INK, lw=1.2, shrinkA=0, shrinkB=0))
a1.text(5.4, 0, "线径 2\n（橡胶条粗细）", ha="left", va="center", fontsize=10, color=INK)
a1.set_xlim(-6.5, 10.5); a1.set_ylim(-8.2, 7)
a1.set_title("O 型圈的规格：内径 × 线径（没套上时）", color=INK, fontsize=12, loc="left")

# 右：轮子剖面（轴线水平），上下两半
prof = np.array(profile(6.6, 8.8))
for sgn in (1, -1):
    pts = np.c_[prof[:, 1], sgn * prof[:, 0]]
    a2.add_patch(MPoly(pts, closed=True, fc=PLA, ec="#2a78d6", lw=1.2))
    a2.add_patch(Circle((3.5, sgn * (3.3 + 1.91 / 2)), 1.91 / 2, fc=RUB, ec="none"))
a2.plot([-0.8, 8.0], [0, 0], color=INK2, lw=0.8, ls=(0, (6, 3, 1, 3)))
a2.text(8.1, 0, "轴线", ha="left", va="center", fontsize=9, color=INK2)
# 总外径（右侧）
a2.plot([3.5, 9.6], [5.21, 5.21], color=INK2, lw=0.5, ls=":"); a2.plot([3.5, 9.6], [-5.21, -5.21], color=INK2, lw=0.5, ls=":")
a2.annotate("", (9.4, 5.21), (9.4, -5.21), arrowprops=dict(arrowstyle="<->", color=INK, lw=1.2, shrinkA=0, shrinkB=0))
a2.text(9.7, -1.0, "套上后总外径\n≈ Ø10.4\n（着地的是橡胶）", ha="left", va="center", fontsize=10, color=INK)
# 轴孔（在孔里）
a2.annotate("", (5.6, 1.5), (5.6, -1.5), arrowprops=dict(arrowstyle="<->", color=INK, lw=1.0, shrinkA=0, shrinkB=0))
a2.text(3.2, 0.25, "轴孔 Ø3", ha="center", va="bottom", fontsize=9, color=INK)
# 左侧：凹槽底（内）和轮缘（外）
for x, r, lab in ((-1.4, 3.3, "凹槽底 Ø6.6"), (-3.4, 4.4, "轮缘 Ø8.8")):
    a2.plot([x - 0.2, 3.0 if r < 4 else 1.35], [r, r], color=INK2, lw=0.5, ls=":")
    a2.plot([x - 0.2, 3.0 if r < 4 else 1.35], [-r, -r], color=INK2, lw=0.5, ls=":")
    a2.annotate("", (x, r), (x, -r), arrowprops=dict(arrowstyle="<->", color=INK, lw=1.0, shrinkA=0, shrinkB=0))
    a2.text(x, -r - 0.25, lab, ha="center", va="top", fontsize=9, color=INK)
a2.annotate("凹槽深 1.1 mm：圈的圆心\n低于轮缘，侧推也不易掉", (3.5, 4.4), xytext=(-1.0, 7.4), fontsize=9, color=INK,
            arrowprops=dict(arrowstyle="-", color=INK2, lw=0.8))
a2.annotate("胎面比轮缘高 0.8 mm", (3.5, 5.21), xytext=(5.2, 7.1), fontsize=9, color=INK,
            arrowprops=dict(arrowstyle="-", color=INK2, lw=0.8))
a2.text(3.5, -7.0, "宽 7 mm（同原版）", ha="center", fontsize=9, color=INK2)
a2.set_xlim(-5.5, 14.5); a2.set_ylim(-7.6, 9.4)
a2.set_title("新轮子剖面：O 型圈撑在加深的凹槽里", color=INK, fontsize=12, loc="left")
fig.tight_layout()
fig.savefig(sys.argv[1], facecolor=SURF)
print("saved")
