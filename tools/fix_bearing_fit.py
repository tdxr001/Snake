"""把零件上的轴承孔和凸台改成实测合适的尺寸（MR128 轴承：8 × 12 × 3.5）。

零件是侧放 + 树状支撑打的，尺寸用同样打法的侧放测试件（make_bearing_fit_test.py 的 *_侧放.stl）试出来：
  轴承孔：5 个点 = Ø12.4（Ø12.3 压不进；原版 Ø12.0 的 36 边形，实际只有 Ø11.95）
  凸台  ：3 个点 = Ø7.8（Ø7.9 套不上；原版是 Ø8.0 的 30 边形）
  （更早用平放打的测试件试出来是孔 Ø12.1 / 凸台 Ø8.0，侧放打的零件用这个尺寸装不进）
这里用和测试件完全一样的几何（128 边正圆）替换原版的孔和凸台，其余部分一点不动：
  轴承孔：Z -3.44 ~ 0，孔底高度不变，下面的 Ø9 通孔不变
  凸台  ：Z -3.5 ~ 0，先切掉原版 30 边形凸台，再补上正圆凸台
孔和凸台的位置自动查找（Z=-1.75 截面上 Ø≈12 的孔、Ø≈8 的实心圆）。

依赖：numpy trimesh shapely manifold3d
用法：python fix_bearing_fit.py 输入.stl 输出.stl [孔径=12.4] [凸台径=7.8]
"""
import sys
import numpy as np
import trimesh
from shapely.geometry import Polygon

POCKET_Z0, BOSS_Z0, TOP = -3.44, -3.5, 0.0
SECTIONS = 128                       # 和测试件一致


def cyl(d, z0, z1, x, y):
    c = trimesh.creation.cylinder(radius=d / 2, height=z1 - z0, sections=SECTIONS)
    c.apply_translation([x, y, (z0 + z1) / 2])
    return c


def find_features(m):
    sec = m.section(plane_origin=[0, 0, -1.75], plane_normal=[0, 0, 1])
    pockets, bosses = [], []
    for e in sec.discrete:
        p = Polygon(e[:, :2])
        d = 2 * np.sqrt(abs(p.area) / np.pi)
        c = (p.centroid.x, p.centroid.y)
        solid = bool(m.contains([[c[0], c[1], -1.75]])[0])
        if 11.85 < d < 12.05 and not solid:
            pockets.append(c)
        elif 7.85 < d < 8.05 and solid:
            bosses.append(c)
    return pockets, bosses


def fix(m, pocket_d=12.4, boss_d=7.8):
    pockets, bosses = find_features(m)
    out = m
    for (x, y) in bosses:
        out = trimesh.boolean.difference([out, cyl(boss_d + 0.6, BOSS_Z0 - 0.5, TOP, x, y)], engine="manifold")
        out = trimesh.boolean.union([out, cyl(boss_d, BOSS_Z0, TOP + 0.5, x, y)], engine="manifold")
    for (x, y) in pockets:
        out = trimesh.boolean.difference([out, cyl(pocket_d, POCKET_Z0, TOP + 0.5, x, y)], engine="manifold")
    return out, pockets, bosses


if __name__ == "__main__":
    src, dst = sys.argv[1], sys.argv[2]
    pd = float(sys.argv[3]) if len(sys.argv) > 3 else 12.4
    bd = float(sys.argv[4]) if len(sys.argv) > 4 else 7.8
    m = trimesh.load(src)
    new, pockets, bosses = fix(m, pd, bd)
    new.export(dst)
    print(f"{dst}: 轴承孔 {len(pockets)} 个 {pockets} -> Ø{pd}; 凸台 {len(bosses)} 个 {bosses} -> Ø{bd}; "
          f"watertight {new.is_watertight}; 体积 {m.volume:.1f} -> {new.volume:.1f}")
