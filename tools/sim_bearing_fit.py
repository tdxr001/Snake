"""侧放打印时轴承孔 / 凸台的配合仿真（MR128：内径 8 × 外径 12 × 宽 3.5）。

侧放时孔和凸台的轴线是水平的，截面圆立在竖直面里，每 0.2 mm 一层地堆出来。
这里在这个竖直截面上逐层“打印”一遍，再看轴承放不放得进去：
  1. 切片：每层取层中间高度的截面宽度（Bambu 的切法），整层都按这个宽度打 → 台阶
  2. 每层是一条两头圆的挤出线（圆角半径 = 层高/2），外墙再往外鼓 b
  3. 悬垂：某层比下面一层多伸出 Δ。悬垂角 atan(0.2/Δ) < 30°（你的支撑阈值）→ 长树状支撑，
     那一段表面多出“残留 + 支撑间隙下垂”r；≥ 30° → 不加支撑，下垂 d0·Δ/0.2
  4. 冷却收缩 k（按直径比例）
  5. 判断：把轴承放到最合适的位置，看它要挤掉多少塑料（截面里重叠的面积）。
     台阶尖角很小，一压就平；整圈都紧才真的压不进。重叠面积 ≤ A 就算装得上（A 不知道，一起标定）

b、d0、r、k、A 都不知道准确值，先给一个范围（均匀分布），再用你的实测结果筛：
  侧放测试件（带树状支撑）：孔 Ø12.0 放不进、Ø12.1 放得进；凸台 Ø8.0 套得上
  侧放零件（带树状支撑）：  孔 Ø12.1 差一点点放不进；凸台 Ø8.0 差一点点套不上
  （“一点点”= 孔再大 0.1 / 凸台再小 0.1 就行）
筛下来的参数组合再去算新形状（零件上的条件）：
  孔：泪滴形（顶上 45° 尖角，孔顶不再需要支撑），圆的部分包住轴承 270°
  凸台：底部削平（D 形，平面在 ±45° 处），剩下的圆弧都 ≥ 45°，不用支撑；支撑只碰平面，碰不到轴承
看每个名义直径装得上的概率和松紧，选最合适的。

依赖：numpy scipy shapely matplotlib
用法：python sim_bearing_fit.py [输出图.png]
"""
import os
import sys
import numpy as np
from multiprocessing import Pool
from shapely.geometry import box, Point, LineString
from shapely.ops import unary_union
from scipy.interpolate import RegularGridInterpolator

H = 0.2                     # 层高
SUP_ANGLE = 30.0            # 支撑阈值角
OUTER, INNER = 12.0, 8.0    # MR128
V0 = 19.0                   # 侧放时孔 / 凸台中心高度（零件 19.0，测试件 11.0 / 26.0，都正好在层分界上）
FLAT_DEG = 45.0             # D 形凸台平面的位置（离最低点 ±45°）
TAN_SUP = np.tan(np.radians(SUP_ANGLE))


def hole_halfwidth(D, y, shape):
    R = D / 2
    if y <= -R:
        return 0.0
    if shape == "round" or y <= R / np.sqrt(2):
        return np.sqrt(max(R * R - y * y, 0.0))
    return max(R * np.sqrt(2) - y, 0.0)          # 泪滴：45° 线收到顶点 R√2


def boss_halfwidth(D, y, shape):
    R = D / 2
    if abs(y) >= R:
        return 0.0
    if shape == "dflat" and y < -R * np.cos(np.radians(FLAT_DEG)):
        return 0.0
    return np.sqrt(R * R - y * y)


def bead(u0, u1, mid):
    """一条挤出线的截面：两头是半径 H/2 的半圆"""
    r = H / 2 + 1e-6
    if u1 - u0 <= 2 * r:
        return Point((u0 + u1) / 2, mid).buffer(max((u1 - u0) / 2, 1e-4), quad_segs=6)
    return LineString([(u0 + r, mid), (u1 - r, mid)]).buffer(r, quad_segs=6)


def bands(lo, hi):
    return [(k * H, k * H + H) for k in range(int(np.floor(lo / H)), int(np.ceil(hi / H)))]


def printed_hole_solid(D, b, d0, r, shape, v0=V0):
    R, Wf = D / 2, D / 2 + 2.0
    parts, w_prev = [], None
    for a, c in bands(v0 - R - 1.0, v0 + R * 1.5 + 1.0):
        mid = (a + c) / 2; y = mid - v0
        w = hole_halfwidth(D, y, shape)
        w = w - b if w > b else 0.0
        if w <= 0:
            parts.append(box(-Wf, a, Wf, c))
        else:
            parts += [bead(-Wf, -w, mid), bead(w, Wf, mid)]
        if y > 0 and w_prev is not None and w_prev > w:      # 孔顶：这层比下面一层往里伸 Δ
            dlt = w_prev - w
            sag = r if (w == 0 or H / dlt < TAN_SUP) else d0 * dlt / H
            if sag > 0:
                parts += [box(w, a - sag, w_prev, a + 1e-4), box(-w_prev, a - sag, -w, a + 1e-4)]
        w_prev = w
    return unary_union(parts)


def printed_boss(D, b, d0, r, shape, v0=V0):
    R = D / 2
    parts, s_prev = [], 0.0
    for a, c in bands(v0 - R - 0.2, v0 + R + 0.2):
        mid = (a + c) / 2; y = mid - v0
        s0 = boss_halfwidth(D, y, shape)
        s = s0 + b if s0 > 0 else 0.0
        if s > 0:
            parts.append(bead(-s, s, mid))
            if y < 0 and s > s_prev:                          # 凸台下半：这层比下面一层往外伸 Δ
                dlt = s - s_prev
                sag = r if (s_prev == 0 or H / dlt < TAN_SUP) else d0 * dlt / H
                if sag > 0:
                    if s_prev == 0:
                        parts.append(box(-s, a - sag, s, a + 1e-4))
                    else:
                        parts += [box(s_prev, a - sag, s, a + 1e-4), box(-s, a - sag, -s_prev, a + 1e-4)]
        s_prev = s
    return unary_union(parts)


def _golden(f, lo, hi, it=14):
    g = (np.sqrt(5) - 1) / 2
    x1, x2 = hi - g * (hi - lo), lo + g * (hi - lo); f1, f2 = f(x1), f(x2)
    for _ in range(it):
        if f1 < f2:
            hi, x2, f2 = x2, x1, f1; x1 = hi - g * (hi - lo); f1 = f(x1)
        else:
            lo, x1, f1 = x1, x2, f2; x2 = lo + g * (hi - lo); f2 = f(x2)
    return min(f1, f2)


def eval_hole(args):
    """返回（轴承外圈 Ø12 放进去最少要挤掉的面积 mm²，孔里能放下的最大圆直径）"""
    D, b, d0, r, shape = args
    S = printed_hole_solid(D, b, d0, r, shape)
    ring = lambda cy: Point(0, V0 + cy).buffer(OUTER / 2, quad_segs=64)
    area = _golden(lambda cy: ring(cy).intersection(S).area, -0.4, 0.4)
    insc = -_golden(lambda cy: -2 * Point(0, V0 + cy).distance(S), -0.4, 0.4)
    return area, insc


def eval_boss(args):
    """返回（套上轴承内圈 Ø8 最少要挤掉的面积 mm²，凸台的最小外接圆直径）"""
    D, b, d0, r, shape = args
    S = printed_boss(D, b, d0, r, shape)
    bore = lambda cy: Point(0, V0 + cy).buffer(INNER / 2, quad_segs=64)
    area = _golden(lambda cy: S.difference(bore(cy)).area, -0.4, 0.4)
    pts = np.vstack([np.asarray(g.exterior.coords) for g in getattr(S, "geoms", [S])])
    encl = _golden(lambda cy: 2 * np.sqrt(((pts - [0, V0 + cy]) ** 2).sum(1)).max(), -0.4, 0.4)
    return area, encl


B = np.linspace(0, 0.06, 4)
D0 = np.linspace(0, 0.05, 3)
RR = np.linspace(0, 0.30, 4)


def build_tables(pool):
    specs = {
        "hole_round": (eval_hole, np.round(np.arange(11.90, 12.301, 0.05), 3), "round", RR),
        "boss_round": (eval_boss, np.round(np.arange(7.80, 8.051, 0.05), 3), "round", RR),
        "hole_tear": (eval_hole, np.round(np.arange(11.95, 12.451, 0.05), 3), "teardrop", np.array([0.0, 0.3])),
        "boss_dflat": (eval_boss, np.round(np.arange(7.60, 8.051, 0.05), 3), "dflat", RR),
    }
    tabs = {}
    for name, (fn, Ds, shape, rs) in specs.items():
        grid = [(D, b, d, r, shape) for D in Ds for b in B for d in D0 for r in rs]
        out = np.array(pool.map(fn, grid, chunksize=4)).reshape(len(Ds), len(B), len(D0), len(rs), 2)
        tabs[name] = (Ds, rs, out)
        print(f"  表 {name}: {len(grid)} 个组合算完", flush=True)
    return tabs


def interp(tab, D, b, d0, r, which):
    Ds, rs, out = tab
    f = RegularGridInterpolator((Ds, B, D0, rs), out[..., which], bounds_error=False, fill_value=None)
    return f(np.c_[D, b, d0, r])


def run(tabs, N=400_000, seed=1, A_max=1.0, r_max=0.3):
    rng = np.random.default_rng(seed)
    u = lambda lo, hi: rng.uniform(lo, hi, N)
    b, d0 = u(0, 0.06), u(0, 0.05)
    r_hc, r_hp, r_bc, r_bp = u(0, r_max), u(0, r_max), u(0, r_max), u(0, r_max)     # c = 测试件，p = 零件
    k_c, k_p = u(0, 0.005), u(0, 0.005)
    A_h, A_b = u(0, A_max), u(0, A_max)
    hr, br = tabs["hole_round"], tabs["boss_round"]
    ov = lambda tab, D, k, r: interp(tab, D * (1 - k), b, d0, r, 0)

    ok = (ov(hr, 12.0, k_c, r_hc) > A_h) & (ov(hr, 12.1, k_c, r_hc) <= A_h) & (ov(br, 8.0, k_c, r_bc) <= A_b) \
        & (ov(hr, 12.1, k_p, r_hp) > A_h) & (ov(hr, 12.2, k_p, r_hp) <= A_h) \
        & (ov(br, 8.0, k_p, r_bp) > A_b) & (ov(br, 7.9, k_p, r_bp) <= A_b)
    P = {k: v[ok] for k, v in dict(b=b, d0=d0, r_hc=r_hc, r_hp=r_hp, r_bc=r_bc, r_bp=r_bp, k_c=k_c, k_p=k_p, A_h=A_h, A_b=A_b).items()}
    n = int(ok.sum())
    res = dict(n_prior=N, n_post=n, post=P, hole=[], boss=[], hole_round=[], boss_round=[])
    for name, key, Ds, r_key, A_key in (("hole_tear", "hole", np.round(np.arange(12.00, 12.401, 0.05), 2), "r_hp", "A_h"),
                                        ("boss_dflat", "boss", np.round(np.arange(7.65, 8.001, 0.05), 2), "r_bp", "A_b"),
                                        ("hole_round", "hole_round", np.round(np.arange(12.00, 12.251, 0.05), 2), "r_hp", "A_h"),
                                        ("boss_round", "boss_round", np.round(np.arange(7.85, 8.001, 0.05), 2), "r_bp", "A_b")):
        for D in Ds:
            rr = P[r_key]
            Dk = D * (1 - P["k_p"])
            area = interp(tabs[name], Dk, P["b"], P["d0"], rr, 0)
            size = interp(tabs[name], Dk, P["b"], P["d0"], rr, 1)
            clear = size - OUTER if key.startswith("hole") else INNER - size     # + 是松
            A = P[A_key]
            res[key].append(dict(D=D, p_fit=float(np.mean(area <= A)), p_easy=float(np.mean(area <= 0.5 * A)),
                                 p_loose=float(np.mean(clear > 0.05)), press=area / A, clear=clear, area=area))
    return res


def report(res):
    print(f"先验 {res['n_prior']} 组参数，和你的实测都对得上的 {res['n_post']} 组")
    p = res["post"]
    names = dict(b="外墙鼓出 b", d0="悬垂下垂 d0", r_hc="测试件支撑残留(孔)", r_hp="零件支撑残留(孔)",
                 r_bc="测试件支撑残留(凸台)", r_bp="零件支撑残留(凸台)", k_c="测试件收缩", k_p="零件收缩",
                 A_h="孔能压进的重叠面积", A_b="凸台能压进的重叠面积")
    for k, nm in names.items():
        print(f"  {nm:14s} 中位 {np.median(p[k]):.3f}  （5%~95%: {np.percentile(p[k], 5):.3f} ~ {np.percentile(p[k], 95):.3f}）")
    for key, title in (("hole", "孔（泪滴形）"), ("boss", "凸台（D 形）"), ("hole_round", "对照：圆孔 + 支撑"), ("boss_round", "对照：圆凸台 + 支撑")):
        print(f"{title}：Ø | 装得上 | 轻松压进(用力≤测试件极限一半) | 偏松(>0.05) | 用力/极限 中位 | 内切(外接)圆余量 中位（5%~95%）+ 是松")
        for e in res[key]:
            c = e["clear"]
            print(f"  Ø{e['D']:.2f} | {e['p_fit'] * 100:5.1f}% | {e['p_easy'] * 100:5.1f}% | {e['p_loose'] * 100:5.1f}% | {np.median(e['press']):4.2f} | "
                  f"{np.median(c):+.3f} ({np.percentile(c, 5):+.3f} ~ {np.percentile(c, 95):+.3f})")


if __name__ == "__main__":
    cache = os.environ.get("SIM_CACHE")          # 设了就把算好的表存在这里，下次直接读
    if cache and os.path.exists(cache):
        z = np.load(cache, allow_pickle=True); tabs = z["tabs"].item()
    else:
        with Pool() as pool:
            tabs = build_tables(pool)
        if cache:
            np.savez(cache, tabs=np.array(tabs, dtype=object))
    res = run(tabs)
    report(res)
    if len(sys.argv) > 1:
        import plot_sim_bearing_fit
        plot_sim_bearing_fit.plot(res, sys.argv[1])
