"""轴承（MR128：内径 8 × 外径 12 × 宽 3.5）配合测试件。

原版尺寸（从 main_piece.stl 量的）：
  轴承孔 Ø12.0 深 3.44（36 边形，边的中点只有 Ø11.95），下面 Ø9 通孔
  凸台   Ø8.0  高 3.5 （30 边形）
都是"零间隙"，再加上打印时孔会缩小、柱会变粗，所以塞不进去。

测试件一块板上两排，每排 5 档，旁边打 1~5 个小圆点标档位（1 点 = 原版尺寸）：
  下排 轴承孔：Ø12.0 / 12.1 / 12.2 / 12.3 / 12.4，深 3.44，下面 Ø9 通孔（可以从背面把轴承捅出来）
  上排 凸台  ：Ø8.0  / 7.9  / 7.8  / 7.7  / 7.6 ，高 3.5
所有圆都用 128 边，不再有原版多边形"吃掉"的那 0.05 mm。

输出两种摆放（打印时要和你打零件的方向一致，孔的松紧才对得上）：
  *_平放.stl：孔和凸台的轴线竖直（对应 main_piece_first.3mf 那种正放）
  *_侧放.stl：板子立起来，轴线水平（对应 main_piece_横板.3mf 那种侧放）

依赖：numpy trimesh manifold3d
用法：python make_bearing_fit_test.py 输出目录
"""
import os, sys
import numpy as np
import trimesh

POCKETS = [12.0, 12.1, 12.2, 12.3, 12.4]
BOSSES = [8.0, 7.9, 7.8, 7.7, 7.6]
PITCH, T = 15.0, 5.0                  # 每档间距、板厚（和原版下臂一样 5 mm）
POCKET_DEPTH, THROUGH_D = 3.44, 9.0
BOSS_H = 3.5
L, W = PITCH * len(POCKETS) + 3.0, 35.0
Y_POCKET, Y_BOSS = 11.0, 26.0          # 两排的中心线
DOT_D, DOT_DEPTH = 1.2, 0.6


def cyl(d, z0, z1, x, y, sections=128):
    c = trimesh.creation.cylinder(radius=d / 2, height=z1 - z0, sections=sections)
    c.apply_translation([x, y, (z0 + z1) / 2])
    return c


def build():
    plate = trimesh.creation.box(extents=[L, W, T])
    plate.apply_translation([L / 2, W / 2, T / 2])
    adds, cuts = [], []
    for i, (dp, db) in enumerate(zip(POCKETS, BOSSES)):
        x = 1.5 + PITCH * (i + 0.5)
        cuts.append(cyl(dp, T - POCKET_DEPTH, T + 1, x, Y_POCKET))       # 轴承孔
        cuts.append(cyl(THROUGH_D, -1, T + 1, x, Y_POCKET))              # 下面的通孔
        adds.append(cyl(db, T - 0.01, T + BOSS_H, x, Y_BOSS))            # 凸台
        for k in range(i + 1):                                            # 档位圆点：1~5 个
            dx = (k - i / 2) * 2.0
            cuts.append(cyl(DOT_D, T - DOT_DEPTH, T + 1, x + dx, 2.6, 24))       # 孔的档位，在下边缘
            cuts.append(cyl(DOT_D, T - DOT_DEPTH, T + 1, x + dx, W - 2.6, 24))   # 凸台的档位，在上边缘
    body = trimesh.boolean.union([plate] + adds, engine="manifold")
    return trimesh.boolean.difference([body] + cuts, engine="manifold")


if __name__ == "__main__":
    out = sys.argv[1]
    os.makedirs(out, exist_ok=True)
    flat = build()
    side = flat.copy()
    side.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [1, 0, 0]))  # 板子立起来，轴线变水平
    side.apply_translation(-side.bounds[0])
    for name, m in (("平放", flat), ("侧放", side)):
        p = os.path.join(out, f"轴承配合测试_{name}.stl")
        m.export(p)
        print(p, "watertight", m.is_watertight, "size", m.extents.round(2), "vol %.1f" % m.volume)
