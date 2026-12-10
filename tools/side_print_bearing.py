"""侧放打印用的轴承孔 / 凸台形状（尺寸来自 sim_bearing_fit.py 的仿真）。

侧放（lay_on_side.py：零件 x 最大的面贴热床，打印“上”= 零件的 −x 方向）时，孔和凸台的轴线是水平的：
  圆孔顶上那一段、圆凸台底下那一段都是平的悬垂，会长树状支撑，残留清不干净，就是装不进的主要原因。
改成：
  轴承孔：泪滴形——Ø12.15 的圆 + 朝上（−x）的 45° 尖顶。圆的部分包住轴承 270°，孔顶全是 45° 斜面，不用支撑。
          孔底下的 Ø9 通孔也做成同样的泪滴，里面也不用支撑。
  凸台  ：D 形——Ø7.90 的圆，朝下（+x）那一侧在 ±45° 处削平（削掉 1.16 mm）。
          剩下的圆弧坡度都 ≥ 45°，不用支撑；支撑只顶在平面上，残留不在轴承接触的圆弧上，
          平面两边的棱上如果有一点残留，用刀刮一下就行。
  轴承还是被 270° 的圆弧定住（超过半圈），不会晃。
其它地方一点不动。只适合按 侧放/ 里的方向打（不要翻面）；竖着打也能装，只是用不上这些好处。

还会出一块小测试件（侧放，立着打）：泪滴孔 Ø12.10 / 12.15 / 12.20，D 形凸台 Ø7.85 / 7.90 / 7.95，
用 1~3 个点标档位，2 个点 = 推荐尺寸。

依赖：numpy trimesh shapely manifold3d scipy
用法：python side_print_bearing.py 输入.stl 输出.stl [孔径=12.15] [凸台径=7.90]
      python side_print_bearing.py --coupon 输出.stl
"""
import sys
import numpy as np
import trimesh
import manifold3d as mf
from shapely.geometry import Polygon, Point

POCKET_D, BOSS_D = 12.15, 7.90
POCKET_Z0, FLOOR_Z0, BOSS_Z0 = -3.44, -5.0, -3.5
THROUGH_D = 9.0
UP = np.array([-1.0, 0.0])             # 侧放时打印的“上”在零件坐标里的方向
FLAT_DEG = 45.0


def to_manifold(m):
    return mf.Manifold(mf.Mesh(vert_properties=np.asarray(m.vertices, np.float32), tri_verts=np.asarray(m.faces, np.uint32)))


def from_manifold(M):
    sys.path.insert(0, __import__("os").path.dirname(__file__))
    from enlarge_cable_window import weld
    g = M.to_mesh()
    t = weld(np.asarray(g.vert_properties[:, :3], np.float64), np.asarray(g.tri_verts, np.int64))
    assert t.is_watertight, "结果不封闭"
    return t


def prism(poly, z0, z1):
    """shapely 多边形 → 竖直拉伸成 manifold"""
    pts = np.asarray(poly.exterior.coords)[:-1]
    if Polygon(pts).exterior.is_ccw is False:
        pts = pts[::-1]
    return mf.CrossSection([pts]).extrude(z1 - z0).translate([0, 0, z0])


def teardrop(cx, cy, d, up=UP, n=256):
    """圆 + 朝 up 方向的 45° 尖顶（尖顶离圆心 r√2）"""
    r = d / 2
    circ = Point(cx, cy).buffer(r, quad_segs=n // 4)
    apex = np.array([cx, cy]) + up * r * np.sqrt(2)
    return circ.union(Polygon([apex, *[(np.array([cx, cy]) + r * np.array([np.cos(a), np.sin(a)])) for a in np.linspace(0, 2 * np.pi, n, endpoint=False)]]).convex_hull)


def dflat(cx, cy, d, down=-UP, flat_deg=FLAT_DEG, n=256):
    """圆，朝 down 方向在 ±flat_deg 处削平"""
    r = d / 2
    circ = Point(cx, cy).buffer(r, quad_segs=n // 4)
    c = np.array([cx, cy]); t = np.array([-down[1], down[0]])
    keep = c + down * r * np.cos(np.radians(flat_deg))           # 平面位置
    half = Polygon([keep + t * 50, keep + t * 50 - down * 50, keep - t * 50 - down * 50, keep - t * 50])
    return circ.intersection(half)


def find_features(m):
    sec = m.section(plane_origin=[0, 0, -1.75], plane_normal=[0, 0, 1])
    pockets, bosses = [], []
    for e in sec.discrete:
        p = Polygon(e[:, :2]); d = 2 * np.sqrt(abs(p.area) / np.pi); c = (round(p.centroid.x, 3), round(p.centroid.y, 3))
        r = np.linalg.norm(e[:, :2] - c, axis=1)
        if r.max() / r.min() > 1.02:          # 只认正圆：已经改成泪滴 / D 形的不再改第二次
            continue
        solid = bool(m.contains([[c[0], c[1], -1.75]])[0])
        if 11.85 < d < 12.6 and not solid:
            pockets.append(c)
        elif 7.5 < d < 8.1 and solid:
            bosses.append(c)
    return pockets, bosses


def modify(m, pocket_d=POCKET_D, boss_d=BOSS_D):
    pockets, bosses = find_features(m)
    M = to_manifold(m)
    for (x, y) in bosses:
        M = M - prism(Point(x, y).buffer(4.4, quad_segs=64), BOSS_Z0 - 0.5, 0.0)        # 去掉旧凸台（z<0 只有凸台）
        M = M + prism(dflat(x, y, boss_d), BOSS_Z0, 0.3)                                 # 新 D 形凸台，伸进本体 0.3
    for (x, y) in pockets:
        M = M - prism(teardrop(x, y, pocket_d), POCKET_Z0, 0.5)                          # 轴承孔：孔底 −3.44 不变
        M = M - prism(teardrop(x, y, THROUGH_D), FLOOR_Z0 - 0.5, POCKET_Z0 + 0.01)       # 下面的 Ø9 通孔
    return from_manifold(M), pockets, bosses


def coupon(pockets=(12.10, 12.15, 12.20), bosses=(7.85, 7.90, 7.95)):
    """侧放测试件：先在平放坐标里做（孔朝 +z），打印的“上”= +y，再立起来"""
    PITCH, T, W = 16.0, 5.0, 36.0
    L = PITCH * len(pockets) + 4.0
    up = np.array([0.0, 1.0])
    M = prism(Polygon([(0, 0), (L, 0), (L, W), (0, W)]), 0, T)
    yp, yb = 11.0, 27.0
    for i, (dp, db) in enumerate(zip(pockets, bosses)):
        x = 2.0 + PITCH * (i + 0.5)
        M = M + prism(dflat(x, yb, db, down=-up), T - 0.3, T + 3.5)
        M = M - prism(teardrop(x, yp, dp, up=up), T - 3.44, T + 1)
        M = M - prism(teardrop(x, yp, THROUGH_D, up=up), -1, T - 3.44 + 0.01)
        for k in range(i + 1):
            dx = (k - i / 2) * 2.0
            M = M - prism(Point(x + dx, 2.4).buffer(0.6, quad_segs=8), T - 0.6, T + 1)
            M = M - prism(Point(x + dx, W - 2.4).buffer(0.6, quad_segs=8), T - 0.6, T + 1)
    t = from_manifold(M)
    t.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [1, 0, 0]))   # 立起来：打印上 = 原 +y
    t.apply_translation(-t.bounds[0])
    return t


if __name__ == "__main__":
    if sys.argv[1] == "--coupon":
        t = coupon()
        t.export(sys.argv[2])
        print(sys.argv[2], "size", t.extents.round(2).tolist(), "watertight", t.is_watertight)
        sys.exit()
    src, dst = sys.argv[1], sys.argv[2]
    pd = float(sys.argv[3]) if len(sys.argv) > 3 else POCKET_D
    bd = float(sys.argv[4]) if len(sys.argv) > 4 else BOSS_D
    m = trimesh.load(src)
    out, pockets, bosses = modify(m, pd, bd)
    out.export(dst)
    print(f"{dst}: 轴承孔 {pockets} -> 泪滴 Ø{pd}；凸台 {bosses} -> D 形 Ø{bd}；watertight {out.is_watertight}；体积 {m.volume:.1f} -> {out.volume:.1f}")
