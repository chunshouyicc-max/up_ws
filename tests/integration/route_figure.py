"""Plot the synthetic route and controller result, not live measurements."""

import sys
from pathlib import Path
import json
import numpy as np
from matplotlib.figure import Figure
import matplotlib as mpl
from matplotlib.patches import FancyBboxPatch

folder = Path(sys.argv[1])
graph = json.loads((folder / "graph.json").read_text())
edges = {e["id"]: np.array(e["path"]) for e in graph["edges"]}
rows = np.loadtxt(folder / "simulation.csv", delimiter=",")
mpl.rcParams.update(
    {"font.family": "Noto Sans CJK JP", "axes.unicode_minus": False, "font.size": 11}
)
fig = Figure(figsize=(12, 6.1), facecolor="#f6f8fb")
fig.text(
    0.05, 0.91, "BR   /   蓝方启动位到 L1 私有北塔", fontsize=19, weight="bold", color="#132f48"
)
fig.text(0.95, 0.92, "合成场地 · 空载闭环仿真", ha="right", color="#51677a")
top = fig.add_axes([0.04, 0.65, 0.92, 0.21], frameon=False)
top.set(xlim=(0, 10), ylim=(0, 1))
top.axis("off")
for i, (name, key) in enumerate(
    [("地面启动", "1"), ("坡前停车", "2"), ("坡顶交界", "3"), ("L1 私有北塔", "4")]
):
    x = 0.95 + i * 2.68
    top.add_patch(
        FancyBboxPatch(
            (x - 0.85, 0.25),
            1.7,
            0.54,
            boxstyle="round,pad=0.018,rounding_size=0.08",
            facecolor="#124069" if i < 2 else "#006b64",
            edgecolor="none",
        )
    )
    top.text(x, 0.52, key + "   " + name, ha="center", va="center", color="white", fontsize=12)
    if i < 3:
        top.annotate(
            "",
            xy=(x + 1.78, 0.5),
            xytext=(x + 0.90, 0.5),
            arrowprops=dict(arrowstyle="->", lw=2, color="#d27821"),
        )
        top.text(
            x + 1.34, 0.69, ["地面", "上坡", "L1"][i], color="#784017", ha="center", fontsize=10
        )
for index in (0, 1):
    ax = fig.add_axes([0.09 + index * 0.485, 0.14, 0.375, 0.43])
    for key, color in [("1-2", "#124069"), ("2-3", "#d27821"), ("3-4", "#006b64")]:
        path = edges[key]
        if index == 0:
            ax.plot(*path[:, :2].T, color=color, lw=5, alpha=0.7)
    if index == 0:
        sub = rows[rows[:, 0] == 0.30]
        ax.plot(sub[:, 2], sub[:, 3], ls="--", color="#182735", lw=1.2, label="30% 平移损失")
        for key in "1234":
            x, y = graph["nodes"][key]["pose"][:2]
            ax.scatter(x, y, color="#172c48", zorder=3)
            ax.annotate(key, (x, y), xytext=(5, 5), textcoords="offset points")
        ax.set(xlim=(0.85, 5.35), ylim=(-5.5, 3.35), xlabel="field X (m)", ylabel="field Y (m)")
        ax.legend(loc="lower left", frameon=False)
    else:
        for ratio, color in zip([0, 0.15, 0.30], ["#124069", "#006b64", "#b26210"]):
            sub = rows[rows[:, 0] == ratio]
            ax.plot(
                sub[:, 1], sub[:, 4], color=color, lw=2, label=f"{ratio:.0%}   {sub[-1,1]:.2f} s"
            )
        ax.set(xlabel="时间 (s)", ylabel="支撑面高度 (m)", ylim=(-0.05, 0.7))
        ax.legend(loc="upper left", frameon=False, fontsize=9)
    ax.grid(color="#e3ebef")
    ax.spines[["top", "right"]].set_visible(False)
    ax.set_title(["平面路径与模拟轨迹", "不同平移损失下的爬坡过程"][index], loc="left", fontsize=12)
fig.savefig(sys.argv[2], dpi=140)
