"""画电池管改前改后的对比图（3D-print/modified_+5mm_bearing_disc/对比图_电池管.png）。

左：横剖面（沿蛇身看，y 取电池管中间），原来的电池管（虚线）和加大后的（实线），里面画几种电池。
右：俯视，电池管、上臂、星形孔，和电池往前最多能伸到哪里（电池节紧挨头部时，再往前伸转弯会碰头壳后沿）。

依赖：numpy shapely matplotlib
用法：python plot_battery_bay.py 原电池节.stl 新电池节.stl 输出.png [电池前端最靠前的 y=54] [示例电池 宽x厚x长=31x19x70] [那时能转到的角度=88] [示例电池的名字]
"""
import os
import sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, PathPatch
from matplotlib.path import Path
from shapely.geometry import Polygon

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from enlarge_battery_bay import read_binary_stl, index_mesh  # noqa: E402

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]
plt.rcParams["axes.unicode_minus"] = False
INK, INK2, SURF = "#0b0b0b", "#52514e", "#fcfcfb"
PLA, OLD, BLUE, ORANGE = "#c9d9ee", "#8a8984", "#2a78d6", "#d9822b"


def section(tris, axis, c):
    """平面截面（even-odd 填充），返回 shapely 多边形，坐标是另外两个轴（按 x、y、z 顺序）。
    交点按网格的边编号，相邻三角形在同一条边上的交点是同一个点，所以封闭网格一定连成闭环。"""
    o = [i for i in range(3) if i != axis]
    V, F = index_mesh(tris)
    d = V[:, axis] - c
    d[np.abs(d) < 1e-9] = 1e-9
    s = d > 0
    nxt = {}
    pt = {}
    for f in F:
        keys = []
        for i in range(3):
            a, b = int(f[i]), int(f[(i + 1) % 3])
            if s[a] != s[b]:
                k = (min(a, b), max(a, b))
                if k not in pt:
                    t = d[a] / (d[a] - d[b])
                    pt[k] = tuple((V[a] + t * (V[b] - V[a]))[o])
                keys.append(k)
        if len(keys) == 2:
            nxt.setdefault(keys[0], []).append(keys[1])
            nxt.setdefault(keys[1], []).append(keys[0])
    seen, polys = set(), []
    for k0 in nxt:
        if k0 in seen:
            continue
        loop, prev, cur = [k0], None, k0
        seen.add(k0)
        while True:
            cand = [k for k in nxt[cur] if k != prev]
            if not cand or cand[0] == k0:
                break
            prev, cur = cur, cand[0]
            if cur in seen:
                break
            seen.add(cur)
            loop.append(cur)
        if len(loop) >= 3:
            p = Polygon([pt[k] for k in loop]).buffer(0)
            if p.area > 1e-6:
                polys.append(p)
    polys.sort(key=lambda p: -p.area)
    res = Polygon()
    for p in polys:
        res = res.symmetric_difference(p)
    return res


def patch(poly, **kw):
    verts, codes = [], []
    for g in getattr(poly, "geoms", [poly]):
        for ring in [g.exterior] + list(g.interiors):
            xy = np.array(ring.coords)
            verts += xy.tolist()
            codes += [Path.MOVETO] + [Path.LINETO] * (len(xy) - 2) + [Path.CLOSEPOLY]
    return PathPatch(Path(verts, codes), **kw)


def outline(ax, poly, **kw):
    for g in getattr(poly, "geoms", [poly]):
        for ring in [g.exterior] + list(g.interiors):
            xy = np.array(ring.coords)
            ax.plot(xy[:, 0], xy[:, 1], **kw)


if __name__ == "__main__":
    old = read_binary_stl(sys.argv[1])
    new = read_binary_stl(sys.argv[2])
    out = sys.argv[3]
    y_front = float(sys.argv[4]) if len(sys.argv) > 4 else 54.0
    bw, bt_, bl = (float(x) for x in (sys.argv[5] if len(sys.argv) > 5 else "31x19x70").split("x"))
    ang = sys.argv[6] if len(sys.argv) > 6 else "88"
    bname = sys.argv[7] if len(sys.argv) > 7 else f"{bw:g} × {bt_:g} 的电池"
    hi = new.reshape(-1, 3)
    bay_y = np.unique(np.round(hi[hi[:, 2] > 58.5][:, 1], 3))
    yc = float(bay_y.mean())

    fig, (a1, a2) = plt.subplots(1, 2, figsize=(13.5, 6.2), gridspec_kw=dict(width_ratios=[1, 1.35]))
    fig.patch.set_facecolor(SURF)

    # ---- 左：横剖面 ----
    s_new = section(new, 1, yc)
    s_old = section(old, 1, yc)
    a1.add_patch(patch(s_new, facecolor=PLA, edgecolor=INK, lw=1.2))
    outline(a1, s_old, color=OLD, lw=1.2, ls="--")
    # 电池（厚度方向朝上，宽度居中，底面贴在 z 58）
    a1.add_patch(Rectangle((10.5 - 15, 58), 30, 7.5, facecolor="none", edgecolor=OLD, lw=1.6, ls="--"))
    a1.add_patch(Rectangle((10.5 - bw / 2, 58), bw, bt_, facecolor=BLUE, alpha=0.10, edgecolor=BLUE, lw=1.8))
    a1.text(10.5, 58 + bt_ + 1.7, f"例：{bname}（{bw:g} × {bt_:g}）", ha="center", va="center", fontsize=10,
            color=BLUE, fontweight="bold")
    a1.text(10.5, 58 + 3.75, "原来的 2S 350 mAh（30 × 7.5）", ha="center", va="center", fontsize=9, color=INK2)
    # 尺寸
    zt_new = float(hi[:, 2].max()) - 3.0
    xs = sorted(set(np.round(hi[hi[:, 2] > 58.5][:, 0], 2)))
    a1.annotate("", xy=(xs[1], zt_new - 0.9), xytext=(xs[2], zt_new - 0.9),
                arrowprops=dict(arrowstyle="<->", color=INK, lw=0.9))
    a1.text(10.5, zt_new + 3.5, f"内宽 {xs[2] - xs[1]:.0f}（原 31），墙 2 mm（原 3）", ha="center", va="bottom",
            fontsize=9.5, color=INK)
    a1.annotate("", xy=(31.5, 58), xytext=(31.5, zt_new), arrowprops=dict(arrowstyle="<->", color=INK, lw=0.9))
    a1.text(32.2, (58 + zt_new) / 2, f"内高 {zt_new - 58:.0f}\n（原 12）", ha="left", va="center", fontsize=9.5, color=INK)
    a1.text(-7.5, 51.5, "叉子上臂（z 50–58）", ha="left", va="center", fontsize=9, color=INK2)
    a1.set_xlim(-14, 40)
    a1.set_ylim(44, zt_new + 10)
    a1.set_aspect("equal")
    a1.set_xlabel("x（mm，横向）", color=INK2)
    a1.set_ylabel("z（mm，向上）", color=INK2)
    a1.set_title(f"横剖面（y = {yc:.1f}，沿蛇身看）\n虚线 = 原来的电池管和电池", loc="left", fontsize=11.5, color=INK)

    # ---- 右：俯视（z 57.9 截面 = 上臂顶面，和电池管的墙） ----
    top = section(new, 2, 57.9)
    walls = section(new, 2, 60.0)
    a2.add_patch(patch(top, facecolor="#e4e2dc", edgecolor=INK2, lw=0.8))
    a2.add_patch(patch(walls, facecolor=PLA, edgecolor=INK, lw=1.2))
    a2.add_patch(Rectangle((xs[1], bay_y[0]), xs[2] - xs[1], bay_y[1] - bay_y[0], facecolor="none",
                           edgecolor=INK, lw=1.0, ls=":"))
    # 例：前端放在最靠前的位置
    a2.add_patch(Rectangle((10.5 - bw / 2, y_front), bw, bl, facecolor=BLUE, alpha=0.12, edgecolor=BLUE, lw=1.6))
    a2.text(10.5, y_front + 6, f"例：{bname}（长 {bl:g}）", ha="center", va="center", fontsize=9.5, color=BLUE)
    a2.axhline(y_front, color=ORANGE, lw=1.6)
    a2.text(-14, y_front - 1.0, f"电池前端最多到这里\n（电池管前沿往前 {bay_y[0] - y_front:.0f} mm）",
            ha="left", va="bottom", fontsize=9.5, color=ORANGE, linespacing=1.3)
    a2.annotate("朝头部", xy=(38, 16), xytext=(38, 36), ha="center", fontsize=9.5, color=INK2,
                arrowprops=dict(arrowstyle="->", color=INK2))
    a2.plot([10], [95], marker="+", color=INK, ms=10)
    a2.annotate("关节转轴", xy=(10, 95), xytext=(31, 104), fontsize=9, color=INK2,
                arrowprops=dict(arrowstyle="-", color=INK2, lw=0.7))
    a2.text(10.5, (bay_y[0] + bay_y[1]) / 2, "电池管", ha="center", va="center", fontsize=9.5, color=INK)
    a2.set_xlim(-15, 46)
    a2.set_ylim(max(130.0, y_front + bl + 4), 10)
    a2.set_aspect("equal")
    a2.set_xlabel("x（mm）", color=INK2)
    a2.set_ylabel("y（mm，沿蛇身，向下是尾巴方向）", color=INK2)
    a2.set_title("俯视：电池往后伸不受限，往前伸有限制", loc="left", fontsize=11.5, color=INK)
    for a in (a1, a2):
        a.set_facecolor(SURF)
        for sp in a.spines.values():
            sp.set_color("#c9c7c1")
        a.tick_params(colors=INK2, labelsize=8.5)
    fig.text(0.01, 0.015, "电池节紧挨头部时，电池往前伸太多，关节转到 85° 左右时电池前角会碰到头壳后沿。"
             f"前端在橙线以后时，转到 {ang}° 还有 1 mm 间隙（固件软限位 ±85°）。往后伸到 y 140 也碰不到下一节。",
             fontsize=9, color=INK2)
    fig.tight_layout(rect=(0, 0.04, 1, 1))
    fig.savefig(out, dpi=130, facecolor=SURF)
    print("写好", out)
