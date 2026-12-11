"""画 sim_bearing_fit.py 的结果：名义直径 → “轻松压进”和“偏松”的概率。由 sim_bearing_fit.py 调用。"""
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]
plt.rcParams["axes.unicode_minus"] = False
INK, INK2, GRID = "#191919", "#666666", "#e5e5e5"
S1, S2, S3 = "#257de0", "#f47230", "#00b894"        # 分类色 1~3（已用 validate_palette.py 校验）


def _panel(ax, new, old, chosen, title, xlabel):
    D = [e["D"] for e in new]
    easy = [e["p_easy"] * 100 for e in new]
    loose = [e["p_loose"] * 100 for e in new]
    Do = [e["D"] for e in old]
    easy_o = [e["p_easy"] * 100 for e in old]
    ax.plot(Do, easy_o, color=S3, lw=1.6, ls=":", marker="^", ms=5, label="原来圆形 + 支撑：轻松压进")
    ax.plot(D, easy, color=S1, lw=1.6, marker="o", ms=5, label="新形状：轻松压进")
    ax.plot(D, loose, color=S2, lw=1.6, ls="--", marker="s", ms=5, label="新形状：偏松（> 0.05 mm）")
    ax.axvline(chosen, color=INK2, lw=1, zorder=0)
    ax.text(chosen, 106, f"选 Ø{chosen:.2f}", ha="center", va="bottom", fontsize=9, color=INK)
    ax.set_title(title, fontsize=10, color=INK, pad=16)
    ax.set_xlabel(xlabel, fontsize=9, color=INK2)
    ax.set_ylim(-4, 112); ax.set_yticks([0, 25, 50, 75, 100])
    ax.set_yticklabels([f"{v}%" for v in [0, 25, 50, 75, 100]])
    ax.grid(axis="y", color=GRID, lw=0.8); ax.set_axisbelow(True)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color("#bbbbbb")
    ax.tick_params(colors=INK2, labelsize=8)


def plot(res, path):
    fig, axes = plt.subplots(1, 2, figsize=(8.4, 3.9), dpi=150)
    _panel(axes[0], res["hole"], res["hole_round"], 12.15, "轴承孔（泪滴形，装 Ø12 外圈）", "孔的名义直径 (mm)")
    _panel(axes[1], res["boss"], res["boss_round"], 7.90, "凸台（D 形，插 Ø8 内圈）", "凸台的名义直径 (mm)")
    axes[1].invert_xaxis()                     # 凸台越小越松，让两边都是“往右越松”
    # 直接标注（文字用正文颜色，旁边的线条带颜色）
    h = res["hole"]
    axes[0].annotate("轻松压进", (h[2]["D"], h[2]["p_easy"] * 100), xytext=(12.02, 80), fontsize=8, color=INK,
                     arrowprops=dict(arrowstyle="-", color=INK2, lw=0.6))
    axes[0].annotate("偏松", (h[6]["D"], h[6]["p_loose"] * 100), xytext=(12.33, 45), fontsize=8, color=INK,
                     arrowprops=dict(arrowstyle="-", color=INK2, lw=0.6))
    axes[0].annotate("原来圆孔", (12.20, res["hole_round"][4]["p_easy"] * 100), xytext=(12.11, 38), fontsize=8, color=INK,
                     arrowprops=dict(arrowstyle="-", color=INK2, lw=0.6))
    b = {e["D"]: e for e in res["boss"]}; bo = {e["D"]: e for e in res["boss_round"]}
    axes[1].annotate("轻松压进", (7.70, 100), xytext=(7.72, 82), fontsize=8, color=INK,
                     arrowprops=dict(arrowstyle="-", color=INK2, lw=0.6))
    axes[1].annotate("偏松", (7.65, b[7.65]["p_loose"] * 100), xytext=(7.73, 42), fontsize=8, color=INK,
                     arrowprops=dict(arrowstyle="-", color=INK2, lw=0.6))
    axes[1].annotate("原来圆凸台", (7.85, bo[7.85]["p_easy"] * 100), xytext=(7.83, 52), fontsize=8, color=INK,
                     arrowprops=dict(arrowstyle="-", color=INK2, lw=0.6))
    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="upper center", ncol=3, frameon=False, fontsize=8.5, bbox_to_anchor=(0.5, 0.945),
               labelcolor=INK)
    fig.suptitle("侧放打印仿真：名义直径和“轻松压进 / 偏松”的概率", fontsize=11.5, color=INK, y=0.995)
    fig.text(0.5, 0.012, f"仿真结果，不是实测：参数按测试件和零件的实测结果标定（{res['n_prior']} 组里对得上的 {res['n_post']} 组）\n"
             "轻松压进 = 要挤掉的塑料 ≤ 测试件能压进极限的一半；偏松 = 轴承能晃 0.05 mm 以上",
             ha="center", va="bottom", fontsize=7.5, color=INK2, linespacing=1.5)
    fig.tight_layout(rect=(0, 0.08, 1, 0.9))
    fig.savefig(path, facecolor="white")
    print("图:", path)
