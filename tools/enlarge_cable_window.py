"""把走线孔加高。

每节零件中间下面（叉子竖墙底下、两个轮罩正上方）有两个沿蛇身方向的方孔，给舵机线穿过去：
  左孔 x -2.9~5.0（宽 7.9），z 10.92~17.95（高 7.03）
  右孔 x 16.0~24.0（宽 8.0），z 11.07~17.95（高 6.88）
  main_piece / piece_battery 在 y 48~60，head_piece 在 y 40~52
这是整条走线通道最窄的地方（其它地方都有 13 mm 以上）。

孔底下是轮罩，只有 0.9 mm 厚，不能往下挖；孔顶上是叉子的竖墙，从 Z 18 一直实心到 Z 50，
所以只把孔顶往上抬，让孔高 = 目标值，孔的宽度、位置、孔底都不变。

孔的位置自动找：y 截面里面积 20~200 mm² 的封闭矩形孔；孔顶的 y 范围取孔顶那块朝下平面的范围。

依赖：numpy trimesh shapely manifold3d
用法：python enlarge_cable_window.py 输入.stl 输出.stl [孔高=7.3]
"""
import sys
import numpy as np
import trimesh
from shapely.geometry import Polygon


def find_windows(m, y_step=0.5):
    found = {}
    for y in np.arange(m.bounds[0][1] + 0.5, m.bounds[1][1], y_step):
        sec = m.section(plane_origin=[0, y, 0], plane_normal=[0, 1, 0])
        if sec is None:
            continue
        polys = [Polygon(e[:, [0, 2]]).buffer(0) for e in sec.discrete]
        polys = [p for p in polys if p.area > 1e-3]
        for i, p in enumerate(polys):
            depth = sum(1 for j, q in enumerate(polys) if j != i and q.area > p.area and q.contains(p.representative_point()))
            x0, z0, x1, z1 = p.bounds
            if depth % 2 == 1 and 20 < p.area < 200 and abs(p.area - (x1 - x0) * (z1 - z0)) < 0.5:   # 封闭的矩形孔
                found.setdefault(tuple(np.round(p.bounds, 3)), []).append(y)
    wins = []
    for (x0, z0, x1, z1) in found:
        # 孔顶：朝下的水平面，z ≈ z1，x 在孔的范围里 → 取它的 y 范围
        f = (m.face_normals[:, 2] < -0.99) & (np.abs(m.triangles_center[:, 2] - z1) < 0.02) \
            & (m.triangles_center[:, 0] > x0) & (m.triangles_center[:, 0] < x1)
        ys = m.triangles[f][:, :, 1]
        wins.append(dict(x0=x0, x1=x1, floor=z0, roof=z1, y0=float(ys.min()), y1=float(ys.max())))
    return sorted(wins, key=lambda w: w["x0"])


def enlarge(m, height=7.3):
    wins = find_windows(m)
    cuts = []
    for w in wins:
        top = w["floor"] + height
        if top <= w["roof"]:
            continue
        b = trimesh.creation.box(bounds=[[w["x0"], w["y0"], w["roof"] - 0.05], [w["x1"], w["y1"], top]])
        cuts.append(b)
    out = trimesh.boolean.difference([m] + cuts, engine="manifold") if cuts else m
    return out, wins


if __name__ == "__main__":
    src, dst = sys.argv[1], sys.argv[2]
    h = float(sys.argv[3]) if len(sys.argv) > 3 else 7.3
    m = trimesh.load(src)
    out, wins = enlarge(m, h)
    out.export(dst)
    for w in wins:
        print(f"  孔 x {w['x0']:.2f}~{w['x1']:.2f}  y {w['y0']:.2f}~{w['y1']:.2f}  高 {w['roof'] - w['floor']:.2f} -> {h}")
    print(dst, "watertight", out.is_watertight, "体积 %.1f -> %.1f" % (m.volume, out.volume))
