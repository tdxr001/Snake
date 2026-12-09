"""把走线孔加高。

每节零件中间下面（叉子竖墙底下、两个轮罩正上方）有两个沿蛇身方向的方孔，给舵机线穿过去：
  左孔 x -2.9~5.0（宽 7.9），z 10.92~17.95（高 7.03）
  右孔 x 16.0~24.0（宽 8.0），z 11.07~17.95（高 6.88）
  main_piece / piece_battery 在 y 48~60，head_piece 在 y 42~52
这是整条走线通道最窄的地方（其它地方都有 13 mm 以上）。

孔底下是轮罩，只有 0.9 mm 厚，不能往下挖；孔顶上是叉子的竖墙，从 Z 18 一直实心到 Z 50，
所以只把孔顶往上抬，让孔高 = 目标值，孔的宽度、位置、孔底都不变。

main_piece / piece_battery 的孔在舵机那头（y 41.35~48）紧贴着一堵 14 mm 厚的横墙，墙底在 z 18.06。
只抬孔顶的话，线从孔里出来时要从孔底边（z 10.92 / 11.07）和墙底边（18.06）中间过，实际只有 7.14 / 6.99。
所以孔口外面紧挨着的这段墙底也一起抬到同样高度（孔宽左右各多 1 mm，削掉 0.15~0.31 mm），
这样一个 7.3 高的东西能平着穿过去；多出来的 1 mm 让孔口那条竖棱也是从孔底直通到孔顶的一整条。
head_piece 那头是空的，不用削。
另一头（y 60 / head 的 y 52）右边那根梁比孔口多伸出 0.05 mm，梁底也在 18.06，同样卡成 6.99；
这种薄边（< 0.5 mm）在孔宽 ±1 mm 里也削到同高。

布尔运算会在孔的竖棱上留下旧孔顶（17.946）和切割盒底（17.896）的点，把一条棱切成几段，
切片软件里点那条棱只会量到其中一段（比如 6.981），看着像没改。
所以最后在孔附近做一遍“共线 / 共面点合并”（边塌缩，只塌缩不改变形状的点，翻面就不做）。

孔的位置自动找：y 截面里面积 20~200 mm² 的封闭矩形孔；孔顶的 y 范围取孔顶那块朝下平面的范围。

依赖：numpy trimesh shapely manifold3d
用法：python enlarge_cable_window.py 输入.stl 输出.stl [孔高=7.3]
"""
import sys
import numpy as np
import trimesh
import manifold3d as mf
from shapely.geometry import Polygon


def find_windows(m, y_step=0.5):
    found = {}
    for y in np.arange(m.bounds[0][1] + 0.5, m.bounds[1][1], y_step):
        sec = m.section(plane_origin=[0, y, 0], plane_normal=[0, 1, 0])
        if sec is None:
            continue
        polys = [Polygon(e[:, [0, 2]]).buffer(0) for e in sec.discrete]
        polys = [p for p in polys if p.area > 1e-3]
        for i, p in enumerate(polys):
            depth = sum(1 for j, q in enumerate(polys) if j != i and q.area > p.area and q.contains(p.representative_point()))
            x0, z0, x1, z1 = p.bounds
            if depth % 2 == 1 and 20 < p.area < 200 and abs(p.area - (x1 - x0) * (z1 - z0)) < 0.5:   # 封闭的矩形孔
                found.setdefault(tuple(np.round(p.bounds, 3)), []).append(y)
    wins = []
    for (x0, z0, x1, z1) in found:
        # 孔顶：朝下的水平面，z ≈ z1，x 在孔的范围里 → 取它的 y 范围
        f = (m.face_normals[:, 2] < -0.99) & (np.abs(m.triangles_center[:, 2] - z1) < 0.02) \
            & (m.triangles_center[:, 0] > x0) & (m.triangles_center[:, 0] < x1)
        ys = m.triangles[f][:, :, 1]
        wins.append(dict(x0=x0, x1=x1, floor=z0, roof=z1, y0=float(ys.min()), y1=float(ys.max())))
    return sorted(wins, key=lambda w: w["x0"])


def _ceiling_here(m, w, top, y):
    """孔口外 y 处：孔宽范围内，旧孔顶以下是空的、新孔顶以下却有实体（= 一块比新孔顶低的“天花板”）"""
    xs = np.linspace(w["x0"] + 0.3, w["x1"] - 0.3, 7)
    above = m.contains(np.c_[xs, np.full_like(xs, y), np.full_like(xs, top - 0.01)])
    below = m.contains(np.c_[xs, np.full_like(xs, y), np.full_like(xs, w["roof"] - 0.3)])
    return above.all() and not below.any()


def _ceiling_extent(m, w, top, side):
    """从孔口往外（side=-1 往 y 小，+1 往 y 大）找紧贴孔口的低天花板延伸到哪，返回它的另一头 y；没有就 None"""
    edge = w["y0"] if side < 0 else w["y1"]
    if not _ceiling_here(m, w, top, edge + side * 0.1):
        return None
    d = 0.1
    while d < 30 and _ceiling_here(m, w, top, edge + side * (d + 0.1)):
        d += 0.1
    lo, hi = d, d + 0.1                     # 二分到 0.005
    while hi - lo > 0.005:
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if _ceiling_here(m, w, top, edge + side * mid) else (lo, mid)
    y_end = edge + side * lo
    near = m.vertices[np.abs(m.vertices[:, 1] - y_end) < 0.03][:, 1]   # 对齐到墙面上已有的点，免得留一条薄片
    return float(near[np.argmin(np.abs(near - y_end))]) if len(near) else y_end


def _lip_depth(m, w, top, side, margin, max_d=0.5):
    """孔口外 max_d 以内、孔顶高度带里有没有伸出来的薄边；返回它伸出多深（0 = 没有，None = 不是薄边是实墙）"""
    edge = w["y0"] if side < 0 else w["y1"]
    xs = np.linspace(w["x0"] - margin + 0.02, w["x1"] + margin - 0.02, 41)
    zs = np.linspace(w["roof"] + 0.02, w["top"] - 0.02, 4)
    ds = np.arange(0.005, max_d, 0.005)
    D, X, Z = np.meshgrid(ds, xs, zs, indexing="ij")
    inside = m.contains(np.c_[X.ravel(), edge + side * D.ravel(), Z.ravel()]).reshape(len(ds), -1).any(1)
    if not inside.any():
        return 0.0
    depth = ds[np.nonzero(inside)[0].max()]
    return None if depth > max_d - 0.05 else float(depth)


def weld(V, F, tol=1e-4):
    """把距离 < tol 的点合并成一个（manifold 输出里会有相距 1e-5 的“同一个点”），去掉因此退化的三角形"""
    from scipy.spatial import cKDTree
    parent = np.arange(len(V))
    def find(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a
    for a, b in cKDTree(V).query_pairs(tol, output_type="ndarray"):
        ra, rb = find(a), find(b)
        if ra != rb:
            parent[max(ra, rb)] = min(ra, rb)
    roots = np.array([find(i) for i in range(len(V))])
    F = roots[F]
    F = F[(F[:, 0] != F[:, 1]) & (F[:, 1] != F[:, 2]) & (F[:, 0] != F[:, 2])]
    t = trimesh.Trimesh(V, F, process=False)
    t.update_faces(t.area_faces >= 1e-10)
    t.remove_unreferenced_vertices()
    return t


def _box(x0, x1, y0, y1, z0, z1):
    return mf.Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])


def _unit(n):
    l = np.linalg.norm(n, axis=-1, keepdims=True)
    return n / np.where(l == 0, 1, l)


def merge_flat_vertices(V, F, zones, ang_tol=1e-5, dist_tol=2e-4):
    """在 zones（[(lo, hi), ...] 的盒子）里，把只落在 1 个平面上（面内点）或 2 个平面交线上（直棱上的点）的顶点
    塌缩到相邻点上。只做不改变形状、不翻面、不破坏流形的塌缩。"""
    V = V.copy(); F = F.copy()
    inzone = np.zeros(len(V), bool)
    for lo, hi in zones:
        inzone |= ((V >= lo) & (V <= hi)).all(1)
    changed = True
    while changed:
        changed = False
        N = _unit(np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]]))
        vf = [[] for _ in range(len(V))]
        for i, f in enumerate(F):
            for a in f:
                vf[a].append(i)
        dead_f = np.zeros(len(F), bool)
        touched = np.zeros(len(V), bool)
        for v in np.nonzero(inzone)[0]:
            fs = [i for i in vf[v] if not dead_f[i]]
            if not fs or touched[v] or any(touched[F[i]].any() for i in fs):
                continue
            # 平面分组
            groups = []
            for i in fs:
                for g in groups:
                    if N[i] @ N[g[0]] > 1 - ang_tol:
                        g.append(i); break
                else:
                    groups.append([i])
            if len(groups) > 2:
                continue
            nbrs = {}
            for i in fs:
                for a in F[i]:
                    if a != v:
                        nbrs.setdefault(a, []).append(i)
            if len(groups) == 1:
                cands = list(nbrs)
            else:
                gid = {i: k for k, g in enumerate(groups) for i in g}
                cands = [u for u, fi in nbrs.items() if len(fi) == 2 and gid[fi[0]] != gid[fi[1]]]
                if len(cands) != 2:
                    continue
                a, b = V[cands[0]], V[cands[1]]          # v 必须在这两点连线上
                if np.linalg.norm(b - a) < 1e-6:
                    continue
                d = np.linalg.norm(np.cross(V[v] - a, b - a)) / np.linalg.norm(b - a)
                if not d <= dist_tol:
                    continue
            for u in sorted(cands, key=lambda u: np.linalg.norm(V[u] - V[v])):
                shared = nbrs[u]                          # 同时含 v、u 的面（应正好 2 个）
                if len(shared) != 2:
                    continue
                opp = {int(a) for i in shared for a in F[i] if a not in (u, v)}
                nu = {int(a) for i in vf[u] if not dead_f[i] for a in F[i] if a != u}
                if (set(nbrs) & nu) - {u} != opp:          # link condition，保证还是流形
                    continue
                ok = True
                newf = {}
                for i in fs:
                    if i in shared:
                        continue
                    f = np.where(F[i] == v, u, F[i])
                    n = np.cross(V[f[1]] - V[f[0]], V[f[2]] - V[f[0]])
                    if np.linalg.norm(n) < 1e-9 or _unit(n) @ N[i] < 1 - ang_tol:
                        ok = False; break
                    newf[i] = f
                if not ok:
                    continue
                for i, f in newf.items():
                    F[i] = f
                for i in shared:
                    dead_f[i] = True
                touched[[v, u]] = True
                touched[list(opp)] = True
                inzone[v] = False
                changed = True
                break
        F = F[~dead_f]
    used = np.unique(F)
    remap = -np.ones(len(V), int); remap[used] = np.arange(len(used))
    return V[used], remap[F]


def enlarge(m, height=7.3, margin=1.0):
    wins = find_windows(m)
    M = mf.Manifold(mf.Mesh(vert_properties=np.asarray(m.vertices, np.float32), tri_verts=np.asarray(m.faces, np.uint32)))
    for w in wins:
        top = w["floor"] + height
        w["top"], w["ext"], w["lip"] = top, [], []
        if top <= w["roof"]:
            continue
        M = M - _box(w["x0"], w["x1"], w["y0"], w["y1"], w["roof"] - 0.05, top)
        for side in (-1, 1):
            y_end = _ceiling_extent(m, w, top, side)
            if y_end is None:
                lip = _lip_depth(m, w, top, side, margin)
                if lip:                               # 孔口外的薄边：从孔口切到薄边外 0.2（那里是空的）
                    edge = w["y0"] if side < 0 else w["y1"]
                    ya, yb = sorted((edge, edge + side * (lip + 0.2)))
                    M = M - _box(w["x0"] - margin, w["x1"] + margin, ya, yb, w["roof"] - 0.05, top)
                    w["lip"].append((round(ya, 2), round(yb, 2)))
                elif lip is None:
                    print(f"  注意：孔 x {w['x0']:.1f}~{w['x1']:.1f} 的 {'y 小' if side < 0 else 'y 大'}那头孔口外是实墙，没动")
                continue
            ya, yb = (y_end, w["y0"]) if side < 0 else (w["y1"], y_end)     # 正好到孔口那个面，不削进孔两边
            M = M - _box(w["x0"] - margin, w["x1"] + margin, ya, yb, w["roof"] - 0.05, top)
            w["ext"].append((round(ya, 2), round(yb, 2)))
    g = M.to_mesh()
    # 切割盒的面和零件原来的面重合时，manifold 会在（几乎）同一位置留两个点、中间夹零面积三角形；合并点后把它们去掉
    t = weld(np.asarray(g.vert_properties[:, :3], np.float64), np.asarray(g.tri_verts, np.int64))
    assert t.is_watertight, "布尔运算结果不封闭"
    V, F = np.asarray(t.vertices), np.asarray(t.faces, np.int64)
    zones = []
    for w in wins:
        ys = [w["y0"], w["y1"]] + [y for e in w["ext"] + w["lip"] for y in e]
        zones.append((np.array([w["x0"] - margin - 0.5, min(ys) - 0.5, w["floor"] - 0.5]),
                      np.array([w["x1"] + margin + 0.5, max(ys) + 0.5, w["top"] + 0.5])))
    V, F = merge_flat_vertices(V, F, zones)
    out = trimesh.Trimesh(V, F, process=True)
    return out, wins


if __name__ == "__main__":
    src, dst = sys.argv[1], sys.argv[2]
    h = float(sys.argv[3]) if len(sys.argv) > 3 else 7.3
    m = trimesh.load(src)
    out, wins = enlarge(m, h)
    out.export(dst)
    for w in wins:
        ext = "，孔口外墙底也抬到同高 y " + ", ".join(f"{a}~{b}" for a, b in w["ext"]) if w["ext"] else ""
        ext += "，削掉孔口外薄边 y " + ", ".join(f"{a}~{b}" for a, b in w["lip"]) if w["lip"] else ""
        print(f"  孔 x {w['x0']:.2f}~{w['x1']:.2f}  y {w['y0']:.2f}~{w['y1']:.2f}  高 {w['roof'] - w['floor']:.2f} -> {h}{ext}")
    print(dst, "watertight", out.is_watertight, "体积 %.1f -> %.1f" % (m.volume, out.volume))
