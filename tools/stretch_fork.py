"""把 flipper-snake 零件的 U 形叉上臂整体抬高（加大上下臂间距），用来适配更高的舵机。

原理：原模型在 Z=32.5~35 之间只有竖直墙面（叉子的竖直连接段），
把 Z > 切割面 的所有顶点整体上移 OFFSET 毫米，竖直墙被拉长，
上臂厚度(8mm)、星形孔、轴承孔、凸台、舵机座全部保持原尺寸不变。

用法（只需要 numpy）：
    python stretch_fork.py 输入.stl 输出.stl [抬高量mm，默认5] [切割面Z，默认33.5]
"""
import sys
import numpy as np


def read_binary_stl(path):
    data = open(path, "rb").read()
    n = int(np.frombuffer(data, dtype="<u4", count=1, offset=80)[0])
    if 84 + 50 * n != len(data):
        raise ValueError("不是二进制 STL（或文件损坏）")
    rec = np.dtype([("normal", "<f4", 3), ("v", "<f4", (3, 3)), ("attr", "<u2")])
    return np.frombuffer(data, dtype=rec, count=n, offset=84).copy()


def write_binary_stl(path, tris, header=b"stretched by stretch_fork.py"):
    with open(path, "wb") as f:
        f.write(header.ljust(80, b"\0")[:80])
        f.write(np.uint32(len(tris)).tobytes())
        f.write(tris.tobytes())


def stretch(tris, offset, z_cut):
    z = tris["v"][:, :, 2]
    crossing = (z.min(axis=1) < z_cut) & (z.max(axis=1) > z_cut)
    # 穿过切割面的三角形必须是竖直面，否则拉伸会把斜面拉歪
    nz = np.abs(tris["normal"][crossing][:, 2])
    if crossing.any() and nz.max() > 1e-4:
        raise ValueError(f"Z={z_cut} 处有非竖直面穿过，换一个切割面")
    if np.any(np.abs(z - z_cut) < 1e-4):
        raise ValueError(f"有顶点正好落在 Z={z_cut}，换一个切割面")
    z[z > z_cut] += offset
    return tris


if __name__ == "__main__":
    src, dst = sys.argv[1], sys.argv[2]
    offset = float(sys.argv[3]) if len(sys.argv) > 3 else 5.0
    z_cut = float(sys.argv[4]) if len(sys.argv) > 4 else 33.5
    tris = stretch(read_binary_stl(src), offset, z_cut)
    write_binary_stl(dst, tris)
    print(f"完成：{dst}（Z>{z_cut} 的部分抬高 {offset} mm）")
