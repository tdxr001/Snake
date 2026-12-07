"""配 Ø20 金属圆盘舵盘的星形舵盘（打印件），插进"中间扩圆"的新星形孔（见 widen_star_pocket.py）。

金属圆盘（店家图纸）：
  铝合金，盘径 Ø20，盘片厚 2，总高 4.5（下面是 Ø9 高 2.5 的花键轮毂，朝舵机）
  25T 花键，中心 M3 螺丝孔；4 个 M3 螺纹孔，对孔中心距 14（即在 Ø14 圆上，每 90° 一个）
  平的一面朝外（朝上），中心螺丝头在这一面

新叉子的星形孔 = 原星形孔 ∪ 以转轴为圆心的 Ø21 圆，所以圆盘能从上面穿过星形孔装到舵机花键上，叉子不用再加高。
装配顺序：
  1. 叉子照常套好
  2. 圆盘（轮毂朝下）从上面穿过星形孔，压到舵机花键上，拧中心螺丝
  3. 星形舵盘从上面放进星形孔，底面贴圆盘平面
  4. 4 颗 M3 从上往下穿过星形舵盘，拧进圆盘的螺纹孔

星形舵盘的形状就是新星形孔单边缩 0.20：
  - 中间 Ø20.6 的圆整块盖住圆盘，4 个 Ø3.4 螺丝孔都在这块实心圆里（孔边到外壁 ≥ 1.6 mm），4 个孔全用
  - 6 个星形角照旧插在孔的 6 个角里传扭矩
  - 螺丝孔在 45°/135°/225°/315°，避开 piece_battery 上方电池盖板那一侧，螺丝刀好伸进去
  - 中心 Ø6.5 通孔：放圆盘中心螺丝的头，螺丝刀也从这里伸进去拧
  - 底边 0.4 mm 阶梯倒角（抵消象脚，方便从上面放进星形孔）
  - 顶面三角记号指向叉臂圆头（+Y 方向那个角），和之前的星形舵盘一样
星形孔中心相对转轴偏了 (-0.355, +0.200) mm（原设计如此），舵盘照做，所以只有一个方向放得进去。

高度：圆盘落在花键上以后，它的顶面在上臂里的高度要实测（量"上臂顶面 → 圆盘顶面"的深度 d）。
  默认出 高 4 / 6 / 8 三档，选不超过 d 的最高那一档（d < 4 就用 4，顶面会高出一点）。
  螺丝长度 = 舵盘高 + 盘片 2，螺尾刚好和盘片底面平齐：高 4 → M3×6，高 6 → M3×8，高 8 → M3×10。

依赖：numpy trimesh shapely manifold3d
用法：python make_disc_adapter.py 原版main_piece.stl 输出目录 [高度, 默认 4,6,8] [星形单边间隙=0.20] [圆孔直径=21.0]
"""
import os
import sys
import numpy as np
import trimesh
from shapely.geometry import Polygon, Point
from shapely import affinity

AXIS = np.array([10.0, 95.0])        # main_piece 上的转轴（轴承孔中心）
BOLT_R = 7.0                         # 圆盘螺纹孔所在圆半径（对孔中心距 14）
BOLT_D = 3.4                         # M3 过孔
BOLT_ANGLES = [45.0, 135.0, 225.0, 315.0]
CENTER_D = 6.5                       # 中心螺丝头 + 螺丝刀
CHAMFER = 0.4                        # 底边阶梯倒角
DISC_FLANGE = 2.0                    # 圆盘盘片厚（螺纹长度）
HOLE_D = 21.0                        # 新星形孔中间的圆（widen_star_pocket.py 的默认值）


def pocket_outline(main_piece_path):
    """原版星形孔，以转轴为原点。"""
    m = trimesh.load(main_piece_path)
    sec = m.section(plane_origin=[0, 0, 49], plane_normal=[0, 0, 1])
    loops = [Polygon(e[:, :2]) for e in sec.discrete]
    star = min(loops, key=lambda p: p.area)                    # 上臂截面里最小的环就是星形孔
    return affinity.translate(star, -AXIS[0], -AXIS[1])


def new_pocket(star_hole, hole_d=HOLE_D):
    """新星形孔 = 原星形孔 ∪ 以转轴为圆心的圆。"""
    return star_hole.union(Point(0, 0).buffer(hole_d / 2, resolution=192))


def prism(poly, z0, z1):
    mesh = trimesh.creation.extrude_polygon(poly, z1 - z0)
    mesh.apply_translation([0, 0, z0])
    return mesh


def make_horn(star_hole, height, clearance=0.20, hole_d=HOLE_D):
    pocket = new_pocket(star_hole, hole_d)
    shape = pocket.buffer(-clearance, join_style="round", resolution=32)
    bolts = [(BOLT_R * np.cos(np.radians(a)), BOLT_R * np.sin(np.radians(a))) for a in BOLT_ANGLES]

    parts = [prism(shape.buffer(-CHAMFER, join_style="round", resolution=32), 0, 0.2 + 0.01),
             prism(shape.buffer(-CHAMFER / 2, join_style="round", resolution=32), 0.2, 0.4 + 0.01),
             prism(shape, 0.4, height)]
    body = trimesh.boolean.union(parts, engine="manifold")
    cuts = [prism(Point(0, 0).buffer(CENTER_D / 2, resolution=96), -1, height + 1)]
    for (x, y) in bolts:
        cuts.append(prism(Point(x, y).buffer(BOLT_D / 2, resolution=48), -1, height + 1))
    c = np.array(star_hole.centroid.coords[0])
    tri = Polygon([(c[0], c[1] + 14.0), (c[0] - 1.8, c[1] + 10.5), (c[0] + 1.8, c[1] + 10.5)])
    cuts.append(prism(tri, height - 0.4, height + 1))
    horn = trimesh.boolean.difference([body] + cuts, engine="manifold")

    info = dict(height=height, clearance=clearance, pocket_hole_d=hole_d,
                min_wall_to_outside=round(min(shape.exterior.distance(Point(b)) for b in bolts) - BOLT_D / 2, 2),
                wall_to_center=round(BOLT_R - BOLT_D / 2 - CENTER_D / 2, 2),
                screw=f"M3×{int(round(height + DISC_FLANGE))}")
    return horn, shape, pocket, bolts, info


if __name__ == "__main__":
    src, out_dir = sys.argv[1], sys.argv[2]
    heights = [float(sys.argv[3])] if len(sys.argv) > 3 else [4.0, 6.0, 8.0]
    clearance = float(sys.argv[4]) if len(sys.argv) > 4 else 0.20
    hole_d = float(sys.argv[5]) if len(sys.argv) > 5 else HOLE_D
    os.makedirs(out_dir, exist_ok=True)
    star_hole = pocket_outline(src)
    for h in heights:
        horn, _, _, _, info = make_horn(star_hole, h, clearance, hole_d)
        path = os.path.join(out_dir, f"圆盘星形舵盘_高{h:g}_{info['screw'].replace('×', 'x')}.stl")
        horn.export(path)
        print(path, "watertight", horn.is_watertight, "vol %.1f" % horn.volume, info)
