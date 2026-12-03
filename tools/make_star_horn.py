"""生成适配 flipper-snake 星形孔的 25T 星形舵盘。

依赖：numpy trimesh shapely manifold3d
用法：python make_star_horn.py 原版main_piece.stl 输出目录 [星形单边间隙mm，默认0.20]

关键尺寸（全部从原版 main_piece.stl 量取）：
  星形孔：6 角，尖端半径 16.484，谷底半径 8.236，深 8 mm，通孔
  星形孔中心相对转轴(轴承孔/凸台)偏移 (-0.355, +0.200) mm —— 原设计如此，
  所以舵盘的星形也做同样偏心，只有一个方向能插进去（顶面三角记号指向叉臂圆头）。
花键孔：25T，与用户测试件 ds3225_25t_fit_test_kit 的 #1/#2/#3 三档完全一致。
"""
import sys, os
import numpy as np
import trimesh
from shapely.geometry import Polygon, Point
from shapely import affinity

AXIS = np.array([10.0, 95.0])          # main_piece 上的转轴（轴承孔中心）
H = 7.5                                # 舵盘总高
RELIEF = 0.5                           # 星形臂底面比中心轮毂抬高，避免蹭舵机壳
HUB_R = 5.5                            # 底部轮毂半径
SPLINE_DEPTH = 4.1                     # 花键孔深（同测试件）
SCREW_D = 3.3                          # M3 过孔
CB_D, CB_DEPTH = 6.4, 1.4              # 顶部沉头孔（放 M3 螺丝头）
SPLINES = {1: 3.017, 2: 3.067, 3: 3.117}   # 25T 花键孔平均半径（测试件 #1/#2/#3）
SPLINE_AMP = 0.147                     # 齿高半幅


def pocket_outline(main_piece_path):
    m = trimesh.load(main_piece_path)
    sec = m.section(plane_origin=[0, 0, 49], plane_normal=[0, 0, 1])
    loops = [Polygon(e[:, :2]) for e in sec.discrete]
    star = min(loops, key=lambda p: p.area)            # 上臂截面里最小的环就是星形孔
    return affinity.translate(star, -AXIS[0], -AXIS[1])  # 以转轴为原点


def spline_poly(r_mean, n=500):
    t = np.linspace(0, 2 * np.pi, n, endpoint=False)
    r = r_mean + SPLINE_AMP * np.cos(25 * t)
    return Polygon(np.c_[r * np.cos(t), r * np.sin(t)])


def prism(poly, z0, z1):
    mesh = trimesh.creation.extrude_polygon(poly, z1 - z0)
    mesh.apply_translation([0, 0, z0])
    return mesh


def make_horn(star_hole, variant, clearance):
    star = star_hole.buffer(-clearance, join_style="round", resolution=32)
    hub = star.intersection(Point(0, 0).buffer(HUB_R, resolution=64))
    body = trimesh.boolean.union([prism(hub, 0, RELIEF + 0.01), prism(star, RELIEF, H)], engine="manifold")

    cuts = [
        prism(spline_poly(SPLINES[variant]), -1, SPLINE_DEPTH),
        prism(Point(0, 0).buffer(SCREW_D / 2, resolution=64), -1, H + 1),
        prism(Point(0, 0).buffer(CB_D / 2, resolution=64), H - CB_DEPTH, H + 1),
    ]
    # 方向记号：顶面（螺丝面）上指向 +Y 那个臂的三角形，深 0.4
    c = np.array(star_hole.centroid.coords[0])
    tri = Polygon([(c[0], c[1] + 14.0), (c[0] - 1.8, c[1] + 10.5), (c[0] + 1.8, c[1] + 10.5)])
    cuts.append(prism(tri, H - 0.4, H + 1))
    # 档位记号：底面（花键面）上指向 -Y 那个臂，打 1/2/3 个小圆点，深 0.5
    for k in range(variant):
        x = c[0] + (k - (variant - 1) / 2) * 2.2
        cuts.append(prism(Point(x, c[1] - 12.0).buffer(0.6, resolution=24), RELIEF - 1, RELIEF + 0.5))
    horn = trimesh.boolean.difference([body] + cuts, engine="manifold")
    return horn, star


if __name__ == "__main__":
    src, out_dir = sys.argv[1], sys.argv[2]
    clearance = float(sys.argv[3]) if len(sys.argv) > 3 else 0.20
    os.makedirs(out_dir, exist_ok=True)
    star_hole = pocket_outline(src)
    for v in SPLINES:
        horn, _ = make_horn(star_hole, v, clearance)
        # 打印朝向：螺丝面（顶面）朝下贴热床
        horn.apply_transform(trimesh.transformations.rotation_matrix(np.pi, [1, 0, 0]))
        horn.apply_translation([0, 0, -horn.bounds[0][2]])
        path = os.path.join(out_dir, f"star_horn_25T_{v}.stl")
        horn.export(path)
        print(path, "watertight", horn.is_watertight, "vol %.1f" % horn.volume)
