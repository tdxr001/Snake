"""配 O 型圈（当轮胎）的加深凹槽小轮。

默认按最常见的规格 "内径 6 × 线径 2"（很多店写成 "外径 10 × 线径 2"）设计：
  凹槽底径 Ø6.6 → O 型圈撑大约 10%，抱得紧不容易掉
  凹槽深 1.1 mm → O 型圈截面的圆心低于两侧轮缘，侧向受力也不容易滚出来
  套上后总外径 ≈ 6.6 + 2×1.91 ≈ Ø10.4（线径被撑细一点：2.0×√(6/6.6)）
  轮缘 Ø8.8，比胎面低 0.8 mm，着地的是橡胶不是 PLA
轮宽 7 mm、轴孔 Ø3.0，和之前的轮子一样，装进原版零件的轮槽。
两侧是 45° 锥面、凹槽两角和轮缘边都倒了角，平放打印不用支撑；凹槽上沿只剩 0.6 mm 的小悬空。

依赖：numpy trimesh
用法：python make_oring_wheel.py 输出.stl [O型圈内径=6] [线径=2.0] [凹槽底径=6.6]
"""
import sys
import numpy as np
import trimesh

WIDTH, BORE = 7.0, 3.0
GROOVE_W = 2.3          # 凹槽口宽（O 型圈线径 1.8–2.0 都放得下）
GROOVE_CH = 0.5         # 凹槽底两角 45° 倒角
RIM_CH = 0.3            # 轮缘靠凹槽一侧的倒角，方便把圈滚进去、不割圈
SIDE_R = 3.05           # 两侧端面外半径（和原版轮毂一样小，减少和轮槽侧壁的摩擦）


def profile(groove_d, rim_d):
    rg, rr = groove_d / 2, rim_d / 2
    cone = rr - SIDE_R                       # 45° 锥面的轴向长度
    z1 = cone                                # 锥面结束 = 轮缘开始
    zg0 = (WIDTH - GROOVE_W) / 2             # 凹槽口两侧
    zg1 = WIDTH - zg0
    assert z1 < zg0 - 0.5, "轮缘太窄，改小轮缘直径或凹槽宽"
    outer = [
        (SIDE_R, 0.0), (rr, z1),                               # 下侧 45° 锥面
        (rr, zg0 - RIM_CH), (rr - RIM_CH, zg0),                # 下轮缘 + 倒角
        (rg + GROOVE_CH, zg0), (rg, zg0 + GROOVE_CH),          # 凹槽下侧壁 + 底角倒角
        (rg, zg1 - GROOVE_CH), (rg + GROOVE_CH, zg1),          # 凹槽底 + 底角倒角
        (rr - RIM_CH, zg1), (rr, zg1 + RIM_CH),                # 凹槽上侧壁 + 倒角
        (rr, WIDTH - z1), (SIDE_R, WIDTH),                     # 上轮缘 + 上侧 45° 锥面
    ]
    ri = BORE / 2
    return [(ri, 0.0)] + outer + [(ri, WIDTH), (ri, 0.0)]


def make(oring_id=6.0, cs=2.0, groove_d=6.6, sections=128):
    cs_eff = cs * np.sqrt(oring_id / groove_d)               # 撑大后线径变细
    rim_d = groove_d + 2 * 1.1                               # 凹槽深 1.1
    wheel = trimesh.creation.revolve(np.array(profile(groove_d, rim_d))[::-1], sections=sections)
    if wheel.volume < 0:
        wheel.invert()
    info = dict(oring=f"内径{oring_id}×线径{cs}", stretch=f"{100*(groove_d/oring_id-1):.0f}%",
                groove_d=groove_d, rim_d=round(rim_d, 2), cs_eff=round(cs_eff, 2),
                tire_od=round(groove_d + 2 * cs_eff, 2), tire_above_rim=round(groove_d / 2 + cs_eff - rim_d / 2, 2),
                center_below_rim=round(rim_d / 2 - (groove_d / 2 + cs_eff / 2), 2))
    return wheel, info


if __name__ == "__main__":
    out = sys.argv[1]
    a = [float(v) for v in sys.argv[2:5]]
    w, info = make(*a)
    w.export(out)
    print(out, "watertight", w.is_watertight, "vol %.1f" % w.volume, info)
    for cs in (1.8, 1.9, 2.0):   # 买到别的线径时的结果
        _, i2 = make(a[0] if a else 6.0, cs, a[2] if len(a) > 2 else 6.6)
        print(f"  若用线径 {cs}: 套上后外径 Ø{i2['tire_od']}，胎面高出轮缘 {i2['tire_above_rim']} mm，圈心低于轮缘 {i2['center_below_rim']} mm")
