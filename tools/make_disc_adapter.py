"""金属圆盘舵盘 → 星形孔 的转接块（打印件）。

金属圆盘（店家图纸）：
  铝合金，盘径 Ø20，盘片厚 2，总高 4.5（下面是 Ø9 高 2.5 的花键轮毂，朝舵机）
  25T 花键，中心 M3 螺丝孔；4 个 M3 螺纹孔，对孔中心距 14（即在 Ø14 圆上，每 90° 一个）
  平的一面朝外（朝上），中心螺丝头在这一面

装配关系（从下往上）：
  舵机花键 → 金属圆盘（装在叉子上臂下面）→ 转接块（底面贴圆盘平面，
  上半截插进上臂的星形孔）→ 2 颗 M3 螺丝从上往下穿过转接块，拧进圆盘对角的两个螺纹孔

转接块整块就是星形孔的形状（单边留间隙），所以可以在叉子装好以后，从上面穿过星形孔放下去：
  - 下段 GAP mm 在上臂下面，填满"圆盘顶面 → 上臂底面"的空隙
    （这段空隙必须 ≥ 3.5 mm 凸台高度 + 余量，叉子才能在圆盘已装好的情况下套进去，见 README）
  - 上段 ENGAGE mm 插在 8 mm 深的星形孔里，顶面比上臂顶面低 8 - ENGAGE mm
  - 中心 Ø6.5 通孔：放圆盘中心螺丝的头，螺丝刀也从这里伸进去拧
  - 2 个 Ø3.4 通孔，在正对着的两个星形角上（孔边到外壁约 1.8 mm）。
    星形的角很窄、角之间的"谷"很宽，圆盘 4 个孔每 90° 一个，无论怎么转都有两个落在谷里
    （孔边到外壁最多只剩 0.24 mm），所以只用对角的 2 个孔，另外 2 个空着。
    2 颗 M3 传 25 kg·cm：每颗受剪约 180 N，PLA 孔壁挤压约 6 MPa，都远低于极限
  - 底边做 0.4 mm 的阶梯倒角（抵消象脚，方便从上面穿进星形孔）
  - 顶面三角记号指向叉臂圆头（+Y 方向那个角），和星形舵盘一样

星形孔中心相对转轴偏了 (-0.355, +0.200) mm（原设计如此），转接块照做，所以只有一个方向插得进去。

依赖：numpy trimesh shapely manifold3d
用法：python make_disc_adapter.py 原版main_piece.stl 输出.stl [GAP=4.0] [ENGAGE=6.0] [星形单边间隙=0.20]
"""
import sys
import numpy as np
import trimesh
from shapely.geometry import Polygon, Point
from shapely import affinity

AXIS = np.array([10.0, 95.0])        # main_piece 上的转轴（轴承孔中心）
BOLT_R = 7.0                         # 圆盘螺纹孔所在圆半径（对孔中心距 14）
BOLT_D = 3.4                         # M3 过孔
CENTER_D = 6.5                       # 中心螺丝头 + 螺丝刀
CHAMFER = 0.4                        # 底边阶梯倒角
DISC_FLANGE = 2.0                    # 圆盘盘片厚（螺纹长度）


def pocket_outline(main_piece_path):
    m = trimesh.load(main_piece_path)
    sec = m.section(plane_origin=[0, 0, 49], plane_normal=[0, 0, 1])
    loops = [Polygon(e[:, :2]) for e in sec.discrete]
    star = min(loops, key=lambda p: p.area)                    # 上臂截面里最小的环就是星形孔
    return affinity.translate(star, -AXIS[0], -AXIS[1])        # 以转轴为原点


def arm_angles(star_hole):
    """6 个星形角（尖端）的方向，度。"""
    c = np.array(star_hole.centroid.coords[0])
    xy = np.array(star_hole.exterior.coords)[:-1] - c
    r = np.hypot(xy[:, 0], xy[:, 1])
    ang = np.degrees(np.arctan2(xy[:, 1], xy[:, 0]))
    tips = []
    for i in np.argsort(-r):                                   # 从最远的点开始，每 60° 取一个
        if all(abs((ang[i] - t + 180) % 360 - 180) > 20 for t in tips):
            tips.append(ang[i])
        if len(tips) == 6:
            break
    return sorted(tips)


def prism(poly, z0, z1):
    mesh = trimesh.creation.extrude_polygon(poly, z1 - z0)
    mesh.apply_translation([0, 0, z0])
    return mesh


def make_adapter(star_hole, gap=4.0, engage=6.0, clearance=0.20):
    H = gap + engage
    star = star_hole.buffer(-clearance, join_style="round", resolution=32)
    # 螺丝孔：放在正好相对（相差 180°）的一对星形角上
    tips = arm_angles(star_hole)
    pairs = [(a, b) for i, a in enumerate(tips) for b in tips[i + 1:]]
    a0, a1 = min(pairs, key=lambda ab: abs(abs(ab[0] - ab[1]) - 180))
    mid = (a0 + (a1 - 180)) / 2              # 两个角不是正好差 180°，把误差平分给两个孔
    bolt_angles = [mid, mid + 180]
    bolts = [(BOLT_R * np.cos(np.radians(a)), BOLT_R * np.sin(np.radians(a))) for a in bolt_angles]

    # 主体：底部两层 0.2 的阶梯倒角 + 星形柱
    parts = [prism(star.buffer(-CHAMFER, join_style="round", resolution=32), 0, 0.2 + 0.01),
             prism(star.buffer(-CHAMFER / 2, join_style="round", resolution=32), 0.2, 0.4 + 0.01),
             prism(star, 0.4, H)]
    body = trimesh.boolean.union(parts, engine="manifold")

    cuts = [prism(Point(0, 0).buffer(CENTER_D / 2, resolution=96), -1, H + 1)]
    for (x, y) in bolts:
        cuts.append(prism(Point(x, y).buffer(BOLT_D / 2, resolution=48), -1, H + 1))
    # 方向记号：顶面指向 +Y 那个角的三角形，深 0.4
    c = np.array(star_hole.centroid.coords[0])
    tri = Polygon([(c[0], c[1] + 14.0), (c[0] - 1.8, c[1] + 10.5), (c[0] + 1.8, c[1] + 10.5)])
    cuts.append(prism(tri, H - 0.4, H + 1))
    adapter = trimesh.boolean.difference([body] + cuts, engine="manifold")

    # 壁厚检查：螺丝孔边 → 外壁、螺丝孔边 → 中心孔
    walls = [star.exterior.distance(Point(b)) - BOLT_D / 2 for b in bolts]
    to_center = BOLT_R - BOLT_D / 2 - CENTER_D / 2
    info = dict(height=H, gap=gap, engage=engage, clearance=clearance,
                bolt_angles=[round(a % 360, 1) for a in bolt_angles],
                min_wall_to_outside=round(min(walls), 2), wall_to_center=round(to_center, 2),
                screw=f"M3×{int(round(H + DISC_FLANGE))}（转接块 {H:g} + 盘片 {DISC_FLANGE:g}）")
    return adapter, star, bolts, info


if __name__ == "__main__":
    src, out = sys.argv[1], sys.argv[2]
    gap = float(sys.argv[3]) if len(sys.argv) > 3 else 4.0
    engage = float(sys.argv[4]) if len(sys.argv) > 4 else 6.0
    clearance = float(sys.argv[5]) if len(sys.argv) > 5 else 0.20
    adapter, _, _, info = make_adapter(pocket_outline(src), gap, engage, clearance)
    adapter.export(out)
    print(out, "watertight", adapter.is_watertight, "vol %.1f" % adapter.volume, info)
