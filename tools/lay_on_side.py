"""把零件转成侧放（和 main_piece_横板.3mf 一样：零件 x 最大的那个侧面贴热床，新 z = -x），直接导入就是躺着的。
竖放时上臂下面 50 mm 全要支撑（main_piece 约 90 cm³），侧放只要约 21 cm³，层数也从 315 降到 185。

依赖：numpy trimesh
用法：python lay_on_side.py 输入.stl 输出.stl
"""
import sys
import numpy as np
import trimesh

if __name__ == "__main__":
    m = trimesh.load(sys.argv[1])
    R = np.eye(4)
    R[:3, :3] = [[0, 0, 1], [0, 1, 0], [-1, 0, 0]]
    m.apply_transform(R)
    m.apply_translation(-m.bounds[0])
    m.export(sys.argv[2])
    print(sys.argv[2], "size", m.extents.round(1).tolist(), "watertight", m.is_watertight)
