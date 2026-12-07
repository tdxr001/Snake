"""画 3D-print/disc_adapter/预览图_圆盘转接块.png：俯视（星形孔、转接块、金属圆盘）+ 侧面剖视（各层高度）。
用法：python plot_disc_adapter.py 原版main_piece.stl 输出.png
"""
import os
import sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Polygon as MPoly, Rectangle
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from make_disc_adapter import pocket_outline, make_adapter, BOLT_R, BOLT_D, CENTER_D

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]
plt.rcParams["axes.unicode_minus"] = False
INK, INK2, SURF = "#0b0b0b", "#52514e", "#fcfcfb"
PLA, ARM, METAL, SCREW = "#c9d9ee", "#d9d7d0", "#9aa3ad", "#3d3d3d"
BLUE = "#2a78d6"

hole = pocket_outline(sys.argv[1])
_, star, bolts, info = make_adapter(hole)
GAP, ENG, H = info["gap"], info["engage"], info["height"]

fig, (a1, a2) = plt.subplots(1, 2, figsize=(12, 5.6), dpi=140, facecolor=SURF, gridspec_kw=dict(width_ratios=[1, 1.15]))
for a in (a1, a2):
    a.set_facecolor(SURF); a.set_aspect("equal"); a.axis("off")

# ---- 左：俯视 ----
a1.add_patch(Circle((0, 0), 21, fc=ARM, ec="none"))
a1.add_patch(MPoly(np.array(hole.exterior.coords), closed=True, fc=SURF, ec=INK2, lw=0.8))
a1.add_patch(MPoly(np.array(star.exterior.coords), closed=True, fc=PLA, ec=BLUE, lw=1.2))
a1.add_patch(Circle((0, 0), 10, fc="none", ec=METAL, lw=1.6, ls="--"))
for k in range(4):
    ang = np.radians(90 * k + 90)
    p = (BOLT_R * np.cos(ang), BOLT_R * np.sin(ang))
    used = any(np.hypot(p[0] - b[0], p[1] - b[1]) < 0.5 for b in bolts)
    a1.add_patch(Circle(p, BOLT_D / 2, fc=SCREW if used else "none", ec=SCREW if used else METAL, lw=1.0))
a1.add_patch(Circle((0, 0), CENTER_D / 2, fc=SURF, ec=BLUE, lw=1.0))
a1.annotate("M3 螺丝 ×2\n（在星形的角上）", bolts[1], xytext=(9, 17.5), fontsize=9, color=INK,
            arrowprops=dict(arrowstyle="-", color=INK2, lw=0.8))
a1.annotate("圆盘另外 2 个孔空着\n（落在星形的谷里，\n孔边离外壁太近）", (-7, 0), xytext=(-27, -13), fontsize=9, color=INK,
            arrowprops=dict(arrowstyle="-", color=INK2, lw=0.8))
a1.annotate("金属圆盘 Ø20\n（在上臂下面，虚线）", (7.1, -7.1), xytext=(11, -19), fontsize=9, color=INK,
            arrowprops=dict(arrowstyle="-", color=INK2, lw=0.8))
a1.annotate("中心 Ø6.5 孔：放圆盘中心螺丝头，\n螺丝刀从这里伸进去", (0, 0), xytext=(-27, 18.5), fontsize=9, color=INK,
            arrowprops=dict(arrowstyle="-", color=INK2, lw=0.8))
a1.set_xlim(-28, 28); a1.set_ylim(-23, 23)
a1.set_title("俯视：转接块（蓝）插在上臂（灰）的星形孔里", color=INK, fontsize=12, loc="left")

# ---- 右：侧面剖视（只画一半的宽度示意，单位 mm）----
z_disc = 0.0                                  # 圆盘顶面
arm0, arm1 = z_disc + GAP, z_disc + GAP + 8.0
a2.add_patch(Rectangle((-22, arm0), 44, 8, fc=ARM, ec="none"))                       # 上臂
a2.add_patch(Rectangle((-8.2, arm0), 16.4, 8, fc=SURF, ec="none"))                   # 星形孔（剖到谷）
a2.add_patch(Rectangle((-8.0, z_disc), 16.0, H, fc=PLA, ec=BLUE, lw=1.2))            # 转接块
a2.add_patch(Rectangle((-CENTER_D / 2, z_disc), CENTER_D, H, fc=SURF, ec=BLUE, lw=0.8))
a2.add_patch(Rectangle((-10, z_disc - 2), 20, 2, fc=METAL, ec="none"))               # 盘片
a2.add_patch(Rectangle((-4.5, z_disc - 4.5), 9, 2.5, fc=METAL, ec="none"))           # 花键轮毂
a2.add_patch(Rectangle((-2.9, z_disc - 4.8), 5.8, 4.1, fc="#6b7480", ec="none"))     # 舵机花键轴
a2.add_patch(Rectangle((-14, z_disc - 7.5), 28, 2.7, fc="#2b2b2b", ec="none"))       # 舵机顶
for x in (-BOLT_R, BOLT_R):                                                           # 2 颗 M3×12
    a2.add_patch(Rectangle((x - 1.5, z_disc - 2), 3, H + 2, fc=SCREW, ec="none"))
    a2.add_patch(Rectangle((x - 2.75, z_disc + H), 5.5, 3, fc=SCREW, ec="none"))
a2.add_patch(Rectangle((-1.5, z_disc - 3.5), 3, 3.5, fc=SCREW, ec="none"))           # 中心螺丝
a2.add_patch(Rectangle((-2.75, z_disc), 5.5, 2.4, fc=SCREW, ec="none"))

def vdim(x, z0, z1, text, side="right"):
    a2.annotate("", (x, z1), (x, z0), arrowprops=dict(arrowstyle="<->", color=INK, lw=1.0, shrinkA=0, shrinkB=0))
    a2.text(x + (0.6 if side == "right" else -0.6), (z0 + z1) / 2, text, fontsize=9, color=INK,
            ha="left" if side == "right" else "right", va="center")

vdim(23, arm0, arm1, "上臂 8")
vdim(23, z_disc, arm0, f"空隙 {GAP:g}\n（≥ 凸台高 3.5，\n叉子才套得进去）")
vdim(-23, z_disc, z_disc + H, f"转接块 {H:g}\n（{GAP:g} 在臂下 +\n{ENG:g} 插在孔里）", side="left")
vdim(-12.5, z_disc - 2, z_disc, "盘 2", side="left")
a2.text(0, z_disc - 9.2, "舵机", ha="center", fontsize=9, color=INK2)
a2.text(10.5, z_disc - 3.3, "金属圆盘", fontsize=9, color=INK2)
a2.annotate("M3×12 ×2", (BOLT_R + 2.75, z_disc + H + 1.5), xytext=(10.5, arm1 + 3.2), fontsize=9, color=INK,
            arrowprops=dict(arrowstyle="-", color=INK2, lw=0.8))
a2.set_xlim(-38, 40); a2.set_ylim(-11, arm1 + 5)
a2.set_title("侧面剖视（各层高度，mm）", color=INK, fontsize=12, loc="left")
fig.tight_layout()
fig.savefig(sys.argv[2], facecolor=SURF)
print("saved", sys.argv[2])
