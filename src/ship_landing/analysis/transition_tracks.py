"""图 5.1-9。按入场方位着色，按制导方法标示线型，只绘制归档的实飞位置。"""

import json

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import to_rgb
from matplotlib.lines import Line2D
from matplotlib.patches import Rectangle
from matplotlib.ticker import MaxNLocator

from ship_landing.simulation.transition_batch import FIGURE_BEARINGS, METHODS

TITLE = "图5.1-9 两档来流下不同方位进场的过渡阶段实飞航迹"
COLORS = dict(
    zip(
        FIGURE_BEARINGS,
        (
            "#285EAC",
            "#B25124",
            "#048566",
            "#B43768",
            "#19769C",
            "#9A6A00",
            "#7158A9",
            "#498029",
            "#C64648",
            "#158080",
            "#9E478E",
            "#826039",
        ),
    )
)
STYLES = {
    "A": ("-", None, 1),
    "B": ((0, (5.2, 3.4)), "^", 0.81),
    "C": ("-.", "s", 0.72),
    "D": ((0, (0.8, 2.85)), "D", 0.55),
}
WIDTH = 1.6
SHIP = "#182636"


def draw_tracks(folder, tracks, methods=METHODS):
    """tracks 以 (来流, 方位, 方法) 为键，保留完整比较清单中的缺测项。"""
    fig, axes = plt.subplots(1, 2, figsize=(14.4, 8.2))
    fig.subplots_adjust(left=0.064, right=0.982, bottom=0.235, top=0.925, wspace=0.115)
    styles = dict(STYLES) if "D" in methods else {"A": STYLES["A"], "B": STYLES["B"], "C": STYLES["D"]}
    pairs = ("AB", "BD") if "D" in methods else ("AC",)
    totals = {pair: [0, 0] for pair in pairs}
    records = []
    for ax, wind, panel in zip(axes, (12, 15), ("（a）五级海况", "（b）六级海况")):
        paths = {}
        ship_end = 0
        for (w, b, m), (row, pos) in tracks.items():
            if w != wind:
                continue
            records.append({"算例": row["id"], "方位角": b, "来流": w, "方法": m, "结局": row["结局"]})
            if pos is not None:
                paths[b, m] = pos[:, [1, 0]] / 1000
                ship_end = max(ship_end, row["结束时刻"] * row["ship"] * 1.852 / 3600)
        ax.set(xlim=(-2.43, 2.43), ylim=(-2.19, 2.34), aspect="equal", xlabel="东向距离（千米）")
        ax.set_title(f"{panel}    平均来流 {wind} 米/秒", fontsize=15, pad=12)
        ax.set_axisbelow(True)
        ax.grid(True, color="#dfe3e8", linewidth=0.58)
        outside = []
        for (b, m), xy in sorted(paths.items(), key=lambda item: item[0][1]):
            style, marker, scale = styles[m]
            color = np.asarray(to_rgb(COLORS[b])) * scale
            marked = []
            if marker:
                arc = np.r_[0, np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
                i = np.searchsorted(arc, {"B": 0.35, "C": 0.69, "D": 1.03}[m])
                if i < len(xy):
                    marked = [i]
            ax.plot(
                *xy.T,
                lw=WIDTH,
                ls=style,
                color=color,
                marker=marker,
                markevery=marked,
                markersize=5.2,
                markerfacecolor="white" if m in ("C", "D") else color,
                dash_capstyle="round",
            )
            if ((xy < [-2.43, -2.19]) | (xy > [2.43, 2.34])).any():
                outside.append((xy, color, style))
        if outside:
            mini = ax.inset_axes([0.042, 0.755, 0.18, 0.197], zorder=10)
            mini.set_title("超出主图的航迹", fontsize=8, pad=3)
            mini.set_aspect("equal")
            mini.add_patch(Rectangle((-2.43, -2.19), 4.86, 4.53, facecolor="#eff2f4", edgecolor="#8c969e"))
            for xy, color, style in outside:
                mini.plot(*xy.T, lw=WIDTH, color=color, ls=style)
            mini.autoscale_view()
            mini.tick_params(labelsize=6.5, length=2, pad=1)
            for axis in (mini.xaxis, mini.yaxis):
                axis.set_major_locator(MaxNLocator(3))
        ax.plot([0, 0], [0, ship_end], lw=WIDTH, color=SHIP, ls="-.", zorder=4)
        if ship_end:
            ax.plot(0, ship_end, "^", ms=7, color=SHIP, zorder=5)
        ax.plot(0, 0, "s", color=SHIP, ms=7, markeredgecolor="white", zorder=6)
        for b in FIGURE_BEARINGS:
            for pair in pairs:
                left, right = pair
                if (b, left) in paths and (b, right) in paths:
                    totals[pair][0] += 1
                    totals[pair][1] += int(np.array_equal(tracks[wind, b, left][1], tracks[wind, b, right][1]))
            first = next((paths[b, m][0] for m in methods if (b, m) in paths), None)
            if first is None:
                continue
            ax.plot(*first, "o", ms=7.1, mfc="white", mec=COLORS[b], mew=1.6, zorder=6)
            dx, dy = 7 * np.array([np.sin(np.radians(b)), np.cos(np.radians(b))])
            if b == 0:
                dx, dy = -9.5, 8
            name = {0: "北 ", 90: "东 ", 180: "南 ", 270: "西 "}.get(b, "")
            ax.annotate(
                f"{name}{b}°",
                first,
                xytext=(dx, dy),
                textcoords="offset points",
                ha="left" if dx > 2 else "right" if dx < -2 else "center",
                va="bottom" if dy > 2 else "top" if dy < -2 else "center",
                fontsize=10,
                color=COLORS[b],
                zorder=7,
            )
        ax.text(0.99, 0.015, f"实绘 {len(paths)}/{len(FIGURE_BEARINGS) * len(methods)} 架次", transform=ax.transAxes, ha="right", fontsize=8)
    axes[0].set_ylabel("北向距离（千米）")
    handles = [
        Line2D(
            [],
            [],
            lw=WIDTH,
            ls=style,
            marker=marker,
            color=SHIP,
            mfc="white" if m in ("C", "D") else SHIP,
            label=f"方法 {m}",
        )
        for m, (style, marker, _) in styles.items()
    ]
    handles.extend(
        [
            Line2D([], [], ls="none", marker="o", mec=SHIP, mfc="white", label="直升机起始位置"),
            Line2D([], [], ls="none", marker="s", color=SHIP, label="舰船起始位置"),
            Line2D([], [], ls="-.", lw=WIDTH, marker="^", color=SHIP, label="舰船航线（向北）"),
        ]
    )
    fig.legend(handles=handles, loc="lower center", bbox_to_anchor=(0.5, 0.105), ncol=len(handles), frameon=False)
    fig.text(
        0.5,
        0.067,
        "颜色对应进场方位，方位角自正北顺时针量取。初始水平距离为1海里，初始水平速度指向初始舰位。",
        ha="center",
    )
    fig.text(
        0.5,
        0.029,
        "三维实飞位置完全重合组数／可比较组数    " + "；  ".join(
            f"{a} 与 {b}：{same}／{paired}" for (a, b), (paired, same) in totals.items()
        ),
        ha="center",
    )
    fig.savefig(
        folder / (TITLE + ".png"),
        dpi=320,
        facecolor="white",
        metadata={"Title": TITLE, "Source": json.dumps(records, ensure_ascii=False)},
    )
    plt.close(fig)
