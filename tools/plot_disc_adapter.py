"""画 3D-print/disc_adapter/预览图_圆盘星形舵盘.png：
左：新叉子上臂的星形孔（中间扩成 Ø21 圆）+ 金属圆盘 + 星形舵盘 俯视；右：侧面剖视和要量的深度 d。
用法：python plot_disc_adapter.py 新叉子main_piece.stl 原版main_piece.stl 输出.png
"""
import os
import sys
import numpy as np
import trimesh
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Polygon as MPoly, Rectangle, PathPatch
from matplotlib.path import Path
from shapely.geometry import Polygon, Point, box
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from make_disc_adapter import pocket_outline, make_horn, AXIS, BOLT_R, BOLT_D, CENTER_D

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]
plt.rcParams["axes.unicode_minus"] = False
INK, INK2, SURF = "#0b0b0b", "#52514e", "#fcfcfb"
PLA, ARM, METAL, SCREW, BLUE = "#c9d9ee", "#d9d7d0", "#9aa3ad", "#3d3d3d", "#2a78d6"


def shapely_patch(poly, **kw):
    verts, codes = [], []
    for ring in [poly.exterior] + list(poly.interiors):
        xy = np.array(ring.coords)
        verts += xy.tolist(); codes += [Path.MOVETO] + [Path.LINETO] * (len(xy) - 2) + [Path.CLOSEPOLY]
    return PathPatch(Path(verts, codes), **kw)


new_part, orig_part, out = sys.argv[1], sys.argv[2], sys.argv[3]
star = pocket_outline(orig_part)
_, shape, pocket, bolts, info = make_horn(star, 8.0)

# 新叉子在上臂中间高度的真实截面（以转轴为原点）
m = trimesh.load(new_part)
sec = m.section(plane_origin=[0, 0, 54], plane_normal=[0, 0, 1])
polys = [Polygon(e[:, :2] - AXIS) for e in sec.discrete]
polys.sort(key=lambda p: -p.area)
arm = polys[0]
for p in polys[1:]:
    if arm.contains(p.representative_point()):
        arm = arm.difference(p)
arm = arm.intersection(box(-27, -27, 27, 27))

fig, (a1, a2) = plt.subplots(1, 2, figsize=(12.5, 5.8), dpi=140, facecolor=SURF, gridspec_kw=dict(width_ratios=[1, 1.1]))
for a in (a1, a2):
    a.set_facecolor(SURF); a.set_aspect("equal"); a.axis("off")

# ---- 左：俯视 ----
for g in getattr(arm, "geoms", [arm]):
    a1.add_patch(shapely_patch(g, fc=ARM, ec=INK2, lw=0.6))
a1.add_patch(MPoly(np.array(shape.exterior.coords), closed=True, fc=PLA, ec=BLUE, lw=1.2))
a1.add_patch(Circle((0, 0), 10, fc="none", ec=METAL, lw=1.6, ls="--"))
for b in bolts:
    a1.add_patch(Circle(b, BOLT_D / 2, fc=SCREW, ec=SCREW))
a1.add_patch(Circle((0, 0), CENTER_D / 2, fc=SURF, ec=BLUE, lw=1.0))
a1.add_patch(MPoly(np.array(star.exterior.coords), closed=True, fc="none", ec=INK, lw=1.0, ls=":"))
a1.annotate("原来的星形孔（点线）：\n中间最窄 Ø16.5，圆盘过不去", (-7.3, 3.6), xytext=(-27, 21), fontsize=9, color=INK, bbox=dict(fc=SURF, ec="none", alpha=0.85),
            arrowprops=dict(arrowstyle="-", color=INK2, lw=0.8))
a1.annotate("新孔：中间扩成 Ø21 圆，\n6 个星形角不动", (9.3, -5.2), xytext=(12, -24), fontsize=9, color=INK, bbox=dict(fc=SURF, ec="none", alpha=0.85),
            arrowprops=dict(arrowstyle="-", color=INK2, lw=0.8))
a1.annotate("金属圆盘 Ø20（虚线）\n从上面穿过去", (-7.1, -7.1), xytext=(-27, -24), fontsize=9, color=INK, bbox=dict(fc=SURF, ec="none", alpha=0.85),
            arrowprops=dict(arrowstyle="-", color=INK2, lw=0.8))
a1.annotate("M3 螺丝 ×4\n（全在中间实心圆里）", bolts[0], xytext=(12, 20), fontsize=9, color=INK, bbox=dict(fc=SURF, ec="none", alpha=0.85),
            arrowprops=dict(arrowstyle="-", color=INK2, lw=0.8))
a1.set_xlim(-28, 28); a1.set_ylim(-27, 26)
a1.set_title("俯视：星形舵盘（蓝）在新叉子的星形孔里", color=INK, fontsize=12, loc="left")

# ---- 右：侧面剖视（示意，单位 mm）----
top = 8.0
d = 6.0                                       # 示意：圆盘顶面在上臂顶面以下 6
zd = top - d
a2.add_patch(Rectangle((-24, 0), 48, 8, fc=ARM, ec="none"))                        # 上臂
a2.add_patch(Rectangle((-10.5, 0), 21, 8, fc=SURF, ec="none"))                      # 中间 Ø21 圆孔
a2.add_patch(Rectangle((-10, zd - 2), 20, 2, fc=METAL, ec="none"))                  # 盘片
a2.add_patch(Rectangle((-4.5, zd - 4.5), 9, 2.5, fc=METAL, ec="none"))              # 花键轮毂
a2.add_patch(Rectangle((-2.9, zd - 4.8), 5.8, 4.1, fc="#6b7480", ec="none"))        # 花键轴
a2.add_patch(Rectangle((-14, zd - 8.0), 28, 3.2, fc="#2b2b2b", ec="none"))          # 舵机顶
a2.add_patch(Rectangle((-10.3, zd), 20.6, d, fc=PLA, ec=BLUE, lw=1.2))              # 星形舵盘（高 6）
a2.add_patch(Rectangle((-CENTER_D / 2, zd), CENTER_D, d, fc=SURF, ec=BLUE, lw=0.8))
for x in (-BOLT_R, BOLT_R):
    a2.add_patch(Rectangle((x - 1.5, zd - 2), 3, d + 2, fc=SCREW, ec="none"))
    a2.add_patch(Rectangle((x - 2.75, zd + d), 5.5, 3, fc=SCREW, ec="none"))
a2.add_patch(Rectangle((-1.5, zd - 3.5), 3, 3.5, fc=SCREW, ec="none"))
a2.add_patch(Rectangle((-2.75, zd), 5.5, 2.4, fc=SCREW, ec="none"))


def vdim(x, z0, z1, text, side="right"):
    a2.annotate("", (x, z1), (x, z0), arrowprops=dict(arrowstyle="<->", color=INK, lw=1.0, shrinkA=0, shrinkB=0))
    a2.text(x + (0.6 if side == "right" else -0.6), (z0 + z1) / 2, text, fontsize=9, color=INK,
            ha="left" if side == "right" else "right", va="center")


vdim(25, 0, 8, "上臂 8")
vdim(-25, zd, top, "d：上臂顶面 →\n圆盘顶面的深度\n（要实测）", side="left")
a2.plot([-25.5, -10], [top, top], color=INK2, lw=0.5, ls=":")
a2.plot([-25.5, -10], [zd, zd], color=INK2, lw=0.5, ls=":")
a2.text(0, zd - 9.6, "舵机", ha="center", fontsize=9, color=INK2)
a2.text(11, zd - 3.6, "金属圆盘", fontsize=9, color=INK2)
a2.annotate("星形舵盘：选不超过 d 的最高一档\n高 4 / 6 / 8 → 螺丝 M3×6 / ×8 / ×10", (5, zd + d / 2), xytext=(4, top + 6.5),
            fontsize=9, color=INK, arrowprops=dict(arrowstyle="-", color=INK2, lw=0.8))
a2.set_xlim(-40, 34); a2.set_ylim(zd - 11, top + 10)
a2.set_title("侧面剖视（示意，d = 6 的情况）", color=INK, fontsize=12, loc="left")
fig.tight_layout()
fig.savefig(out, facecolor=SURF)
print("saved", out)
