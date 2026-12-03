"""把三种轮子各 2 个拼成一盘：3D-print/wheels_fixed/3种轮子测试.stl
每种一行，从前到后：原版 wheels.stl（孔 4.0）、Ø7.77 孔 3.0、Ø9 孔 3.0；两列间距 14 mm。

依赖：numpy trimesh
用法：python make_wheel_test_plate.py
"""
import os
import numpy as np
import trimesh

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "3D-print")
src = [
    ("原版 Ø7.77 孔4.0", os.path.join(ROOT, "wheels.stl")),
    ("Ø7.77 孔3.0", os.path.join(ROOT, "wheels_fixed", "wheel_D7.8_bore3.0.stl")),
    ("Ø9 孔3.0", os.path.join(ROOT, "wheels_fixed", "wheel_D9_bore3.0.stl")),
]
parts = []
for row, (name, path) in enumerate(src):
    w = trimesh.load(path)
    w.apply_translation(-np.r_[w.bounds.mean(axis=0)[:2], w.bounds[0][2]])  # 居中、贴床
    for col in range(2):
        t = w.copy()
        t.apply_translation([(col - 0.5) * 14.0, (row - 1) * 14.0, 0])
        parts.append(t)
plate = trimesh.util.concatenate(parts)
out = os.path.join(ROOT, "wheels_fixed", "3种轮子测试.stl")
plate.export(out)
print("saved", out, "bodies", len(plate.split(only_watertight=False)), "bounds", plate.bounds.round(2).tolist())
