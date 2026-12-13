"""把 piece_battery 上面的电池管加宽、加高，好放更大的 2S 电池。

原来的电池管：上臂顶面（z 58）上两面 2.98 mm 厚的竖墙（x −8~−5.02、26.02~29）加一块 3 mm 顶板（z 70~73），
沿蛇身方向（y 70.68~86.18）只有 15.5 mm 长，两头是通的。内腔 31.04 宽 × 12 高，只能放厚 ≤ 11 mm 的电池。

做法（只移动顶点，不做布尔运算，所以三角形的连接关系完全不变，网格照样封闭）：
  1. 加宽：两面墙的内侧面往外挪，墙变薄，外侧面不动（零件总宽还是 37）。
     内宽 33 时内侧面各挪 0.98 mm，墙厚 2.98 → 2.00 mm。墙脚的两个顶点也在上臂顶面上，一起挪，顶面还是平的。
  2. 加高：在墙的半高处横切，切面以上的顶点（墙的上半截和顶板）整体上移，墙被拉长，顶板厚度不变。
     切面处只有竖直的墙面，和 stretch_fork.py 一样。
其它地方的顶点一个都不动：按原文件里的值逐位写回（只用取整后的坐标判断哪些点是同一个点）。

检查（任何一条不满足就报错、不写文件）：
  - 电池管的形状和上面说的一样（z 58 以上只有 8 个顶点）；
  - 墙挪过去的那条地方没有别的顶点（星形孔离墙脚还有 1 mm 以上）；
  - 每条边正好被两个三角形用、方向相反（封闭）；
  - 没有三角形翻面或变成一条线；
  - 体积变化等于按尺寸算出来的值。

依赖：numpy
用法：python enlarge_battery_bay.py 输入.stl 输出.stl [内宽=33] [内高=20] [--side 侧放输出.stl]
  --side 另外存一份侧放的（和 lay_on_side.py 一样：x 最大的侧面贴热床，新 z = −x）。
"""
import sys
import numpy as np

REC = np.dtype([("normal", "<f4", 3), ("v", "<f4", (3, 3)), ("attr", "<u2")])
TOL = 2e-3


def read_binary_stl(path):
    data = open(path, "rb").read()
    n = int(np.frombuffer(data, dtype="<u4", count=1, offset=80)[0])
    if 84 + 50 * n != len(data):
        raise ValueError("不是二进制 STL（或文件损坏）")
    return np.frombuffer(data, dtype=REC, count=n, offset=84)["v"].astype(np.float64)


def write_binary_stl(path, tris, header=b"enlarge_battery_bay.py"):
    t = np.asarray(tris, np.float64)
    nrm = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    ln = np.linalg.norm(nrm, axis=1, keepdims=True)
    nrm = np.divide(nrm, ln, out=np.zeros_like(nrm), where=ln > 0)
    out = np.zeros(len(t), dtype=REC)
    out["normal"] = nrm
    out["v"] = t
    with open(path, "wb") as f:
        f.write(header.ljust(80, b"\0")[:80])
        f.write(np.uint32(len(t)).tobytes())
        f.write(out.tobytes())


def index_mesh(tris):
    """合并相同的点：按取整到 1e-4 的坐标判断，但 V 里存原来的值（没动的点写回去逐位不变）。"""
    pts = tris.reshape(-1, 3)
    _, first, inv = np.unique(np.round(pts, 4), axis=0, return_index=True, return_inverse=True)
    inv = inv.reshape(-1)
    V = pts[first].copy()
    dev = np.abs(V[inv] - pts).max()
    if dev > 1e-4:
        raise ValueError(f"同一个点在不同三角形里的坐标差了 {dev:.2e} mm")
    return V, inv.reshape(-1, 3)


def volume(V, F):
    a, b, c = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    return float(np.einsum("ij,ij->i", a, np.cross(b, c)).sum() / 6.0)


def check_closed(F):
    e = np.concatenate([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]])
    fwd = {tuple(x) for x in e}
    if len(fwd) != len(e):
        raise ValueError("有重复的有向边：网格不是封闭的流形")
    for a, b in e:
        if (b, a) not in fwd:
            raise ValueError(f"边 {a}-{b} 只被一个三角形用：网格有洞")


def find_bay(V):
    """电池管：z 比上臂顶面高的顶点只有 8 个：内侧 4 个（墙内面顶 = 顶板底）、外侧 4 个（顶板顶）。"""
    hi = V[V[:, 2] > 58.5]
    if len(hi) != 8:
        raise ValueError(f"z>58.5 的顶点有 {len(hi)} 个，不像 piece_battery 的电池管（应为 8 个）")
    zs = np.unique(np.round(hi[:, 2], 3))
    if len(zs) != 2:
        raise ValueError(f"电池管顶点的高度不是两档：{zs}")
    z_in_top, z_out_top = zs
    inner = hi[np.isclose(hi[:, 2], z_in_top, atol=TOL)]
    outer = hi[np.isclose(hi[:, 2], z_out_top, atol=TOL)]
    xi = np.unique(np.round(inner[:, 0], 3))
    xo = np.unique(np.round(outer[:, 0], 3))
    ys = np.unique(np.round(hi[:, 1], 3))
    if len(xi) != 2 or len(xo) != 2 or len(ys) != 2:
        raise ValueError("电池管不是一个简单的 ∩ 形")
    return dict(x_in=(xi[0], xi[1]), x_out=(xo[0], xo[1]), y=(ys[0], ys[1]),
                z_floor=58.0, z_in_top=z_in_top, z_out_top=z_out_top)


def enlarge(tris, inner_w, inner_h):
    V0, F = index_mesh(tris)
    check_closed(F)
    bay = find_bay(V0)
    (xl, xr), (xol, xor_), (y0, y1) = bay["x_in"], bay["x_out"], bay["y"]
    zf, zt, zo = bay["z_floor"], bay["z_in_top"], bay["z_out_top"]
    xc = (xl + xr) / 2
    nl, nr = xc - inner_w / 2, xc + inner_w / 2
    dh = inner_h - (zt - zf)
    if nl - xol < 1.2 or xor_ - nr < 1.2:
        raise ValueError(f"内宽 {inner_w} 太大：墙会薄于 1.2 mm（外侧面在 {xol}、{xor_}）")
    if inner_w < xr - xl - TOL or dh < -TOL:
        raise ValueError("这个脚本只放大电池管，不缩小")

    V = V0.copy()
    in_y = (V[:, 1] > y0 - TOL) & (V[:, 1] < y1 + TOL)
    in_z = (V[:, 2] > zf - TOL) & (V[:, 2] < zt + TOL)
    # 墙挪过去的那条地方（新旧内侧面之间）不能有别的顶点
    for a, b in ((min(nl, xl), max(nl, xl)), (min(xr, nr), max(xr, nr))):
        strip = in_y & in_z & (V[:, 0] > a + TOL) & (V[:, 0] < b - TOL)
        if strip.any():
            raise ValueError(f"x {a:.2f}~{b:.2f} 里有别的顶点，挪墙会压到它们：{V[strip][:5]}")
    ml = in_y & in_z & np.isclose(V[:, 0], xl, atol=TOL)
    mr = in_y & in_z & np.isclose(V[:, 0], xr, atol=TOL)
    if ml.sum() != 4 or mr.sum() != 4:
        raise ValueError(f"墙内侧面的顶点数不对：左 {ml.sum()}、右 {mr.sum()}（应各 4 个）")
    V[ml, 0] = nl
    V[mr, 0] = nr

    # 加高：墙半高处横切，只有竖直面穿过切面
    z_cut = (zf + zt) / 2
    zf_tri = V[F][:, :, 2]
    crossing = (zf_tri.min(1) < z_cut) & (zf_tri.max(1) > z_cut)
    t = V[F[crossing]]
    nz = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    nz = np.abs(nz[:, 2]) / np.linalg.norm(nz, axis=1)
    if nz.max() > 1e-6:
        raise ValueError(f"z={z_cut} 处有非竖直面穿过")
    if np.any(np.abs(V[:, 2] - z_cut) < TOL):
        raise ValueError(f"有顶点正好在 z={z_cut}")
    V[V[:, 2] > z_cut, 2] += dh

    # 没有翻面、没有退化
    def normals(VV):
        a, b, c = VV[F[:, 0]], VV[F[:, 1]], VV[F[:, 2]]
        return np.cross(b - a, c - a)
    n0, n1 = normals(V0), normals(V)
    a0 = np.linalg.norm(n0, axis=1)
    a1 = np.linalg.norm(n1, axis=1)
    ok = a0 > 1e-9
    if np.any(a1[ok] < 1e-6):
        raise ValueError("有三角形变成了一条线")
    cosang = np.einsum("ij,ij->i", n0[ok], n1[ok]) / (a0[ok] * a1[ok])
    if cosang.min() < 0.999999:
        raise ValueError(f"有三角形翻面或转了方向（cos = {cosang.min():.6f}）")

    # 体积：墙变薄去掉的 + 墙拉高加上的
    L = y1 - y0
    t_old = ((xl - xol) + (xor_ - xr))
    t_new = ((nl - xol) + (xor_ - nr))
    dv_expect = -(t_old - t_new) * L * (zt - zf) + t_new * L * dh
    dv = volume(V, F) - volume(V0, F)
    if abs(dv - dv_expect) > 1e-3 * max(1.0, abs(dv_expect)):
        raise ValueError(f"体积变化 {dv:.3f} 和计算值 {dv_expect:.3f} 不一致")
    check_closed(F)
    info = dict(bay_before=bay, inner_x=(nl, nr), wall=((nl - xol), (xor_ - nr)),
                inner_top=zt + dh, outer_top=zo + dh, dv=dv)
    return V[F], info


def lay_on_side(tris):
    """和 lay_on_side.py 一样：新 x = z、新 y = y、新 z = −x，再平移到 0 起。"""
    t = tris.reshape(-1, 3)
    out = np.stack([t[:, 2], t[:, 1], -t[:, 0]], axis=1)
    out -= out.min(axis=0)
    return out.reshape(-1, 3, 3)


if __name__ == "__main__":
    args = [a for a in sys.argv[1:]]
    side = None
    if "--side" in args:
        i = args.index("--side")
        side = args[i + 1]
        del args[i:i + 2]
    src, dst = args[0], args[1]
    w = float(args[2]) if len(args) > 2 else 33.0
    h = float(args[3]) if len(args) > 3 else 20.0
    tris, info = enlarge(read_binary_stl(src), w, h)
    write_binary_stl(dst, tris)
    print(f"完成：{dst}")
    print(f"  内腔 x {info['inner_x'][0]:.2f}~{info['inner_x'][1]:.2f}（宽 {info['inner_x'][1] - info['inner_x'][0]:.2f}），"
          f"z 58~{info['inner_top']:.2f}（高 {info['inner_top'] - 58:.2f}）；"
          f"墙厚 {info['wall'][0]:.2f} / {info['wall'][1]:.2f}；顶板顶面 z {info['outer_top']:.2f}；体积变化 {info['dv']:+.1f} mm³")
    if side:
        write_binary_stl(side, lay_on_side(tris))
        print(f"  侧放：{side}")
