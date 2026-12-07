"""把叉子上臂的星形孔中间扩成圆孔，让 Ø20 金属圆盘舵盘能从上面穿过星形孔装到舵机上。

原版星形孔：6 个角，尖端半径 16.484，谷底半径 8.236（最窄处 Ø16.5），比 Ø20 圆盘小。
这里只把"谷"里挡住圆盘的那一点材料去掉：新孔 = 原星形孔 ∪ 以转轴为圆心的 Ø21 圆。
6 个星形角原样保留（继续靠它传扭矩），其余部分一点不动。

转轴位置：星形孔中心相对转轴偏了 (-0.355, +0.200)（原设计如此），所以 转轴 = 星形中心 - 偏移。
  main_piece / piece_battery：(10, 95)；head_piece：(10, 87)
上臂的高度范围自动找（截面里有星形孔的那一段），圆柱只切这一段，前后各多 0.5 mm（那里本来就是空的）。

输入用已经改好轴承孔 / 凸台的零件（modified_+5mm_bearing），所以轴承孔 Ø12.1、凸台 Ø8.0 保持不变。

依赖：numpy trimesh shapely manifold3d
用法：python widen_star_pocket.py 输入.stl 输出.stl [圆孔直径=21.0]
"""
import sys
import numpy as np
import trimesh
from shapely.geometry import Polygon, Point

STAR_OFFSET = np.array([-0.355, 0.200])     # 星形孔中心 - 转轴
STAR_AREA = (500.0, 620.0)                  # 原版星形孔面积范围（mm²），用来认出星形孔


def star_sections(m, z_lo=30.0, z_hi=80.0, step=0.25):
    """逐层截面，返回上臂那一段连续的 [(z, 星形孔多边形)]。
    只取从下往上第一次出现星形孔开始、形状不变的连续一段（piece_battery 上臂上面还有电池盖板，不能碰）。"""
    out = []
    for z in np.arange(z_lo, z_hi, step):
        sec = m.section(plane_origin=[0, 0, z], plane_normal=[0, 0, 1])
        found = None
        for e in (sec.discrete if sec is not None else []):
            p = Polygon(e[:, :2])
            if STAR_AREA[0] < abs(p.area) < STAR_AREA[1] and not m.contains([[p.centroid.x, p.centroid.y, z]])[0]:
                if not out or (abs(p.area - out[0][1].area) < 0.01 * out[0][1].area
                               and p.centroid.distance(out[0][1].centroid) < 0.05):
                    found = p
        if found is not None:
            out.append((z, found))
        elif out:
            break
    return out


def widen(m, hole_d=21.0):
    secs = star_sections(m)
    if not secs:
        raise ValueError("没找到星形孔")
    z0, z1 = secs[0][0], secs[-1][0]
    star = secs[len(secs) // 2][1]
    axis = np.array(star.centroid.coords[0]) - STAR_OFFSET
    cyl = trimesh.creation.cylinder(radius=hole_d / 2, height=(z1 - z0) + 2 * 0.25 + 1.0, sections=192)
    cyl.apply_translation([axis[0], axis[1], (z0 + z1) / 2])
    out = trimesh.boolean.difference([m, cyl], engine="manifold")
    # 理论上切掉的体积 = (圆 - 星形) 的面积 × 上臂厚度
    expect = Point(axis).buffer(hole_d / 2, resolution=192).difference(star).area
    return out, dict(axis=axis.round(3).tolist(), star_z=(round(z0, 2), round(z1, 2)), star_area=round(star.area, 1),
                     removed=round(m.volume - out.volume, 1), expect_per_mm=round(expect, 2))


if __name__ == "__main__":
    src, dst = sys.argv[1], sys.argv[2]
    d = float(sys.argv[3]) if len(sys.argv) > 3 else 21.0
    m = trimesh.load(src)
    out, info = widen(m, d)
    out.export(dst)
    print(dst, "watertight", out.is_watertight, info)
