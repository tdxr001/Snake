"""按原版 wheels.stl 的外形重新生成小轮，修正轴孔，可选加大外径。

原版 wheels.stl：宽 7 mm，两道 Ø7.77 的轮缘（各宽 1 mm），中间一道 Ø6.77 的槽（宽 2 mm），
两侧 Ø6.01 的轮毂；轴孔 Ø4.0。但 wheel_axis.stl 的轴只有 Ø2.6，零件上的轴孔是 Ø3.0。
轴孔 Ø4.0 套在 Ø2.6 的轴上会松 0.7 mm，而轮子按设计只比底面多伸出约 0.6 mm，
受压后轮子会被顶上去，碰不到地面。这里把轴孔改成 Ø3.0（和零件上的轴孔一样）。

依赖：numpy trimesh
用法：python make_wheel.py 输出.stl [外径mm，默认7.77=原版] [轴孔mm，默认3.0]
"""
import sys
import numpy as np
import trimesh

# 原版外形（z 从 0 到 7，宽 7 mm），半径单位 mm
ORIG = [(0.0, 3.005), (1.5, 3.885), (2.5, 3.385), (4.5, 3.885), (5.5, 3.005)]  # (该段起点z, 半径)
WIDTH = 7.0
ORIG_OD = 7.77


def make_wheel(od=ORIG_OD, bore=3.0, sections=96):
    dr = od / 2 - ORIG_OD / 2
    zs = [s[0] for s in ORIG] + [WIDTH]
    outer = []
    for i, (z0, r) in enumerate(ORIG):
        outer += [(r + dr, z0), (r + dr, zs[i + 1])]
    ri = bore / 2
    prof = [(ri, 0.0)] + outer + [(ri, WIDTH), (ri, 0.0)]  # 闭合截面（r, z）
    wheel = trimesh.creation.revolve(np.array(prof)[::-1], sections=sections)
    if wheel.volume < 0:
        wheel.invert()
    return wheel


if __name__ == "__main__":
    out = sys.argv[1]
    od = float(sys.argv[2]) if len(sys.argv) > 2 else ORIG_OD
    bore = float(sys.argv[3]) if len(sys.argv) > 3 else 3.0
    w = make_wheel(od, bore)
    w.export(out)
    print(f"{out}: 外径 {od} 轴孔 {bore} 宽 {WIDTH} watertight={w.is_watertight} vol={w.volume:.1f}")
