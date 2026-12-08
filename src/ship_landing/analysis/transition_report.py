"""按论文第 5.1.3 节从完整采样记录复核事件、配对统计和绘图。"""

import csv
import html
import math
import zlib
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib import font_manager
from scipy.io import loadmat
from scipy.io.matlab import MatReadError

from ship_landing.analysis.transition_tracks import draw_tracks
from ship_landing.simulation.transition_batch import (
    FIGURE_BEARINGS,
    LABELS,
    LEVELS,
    METHODS,
    NOMINAL,
    archive_status,
)

KN = 1852 / 3600
STAGES = ("规划成功", "捕获", "进入追近", "完成")
WINDS = ((12, "五级海况"), (15, "六级海况"))
COLORS = ("#165a78", "#b95832", "#378062", "#71529d")
PARAMETERS = {
    "radius": "最小转弯半径（米）",
    "speed": "机速（节）",
    "ship": "舰速（节）",
    "distance": "捕获纵距（米）",
}


def setup_font():
    fonts = {f.name for f in font_manager.fontManager.ttflist}
    for family in (
        "Noto Sans CJK SC",
        "Noto Sans CJK JP",
        "PingFang SC",
        "Heiti SC",
        "Songti SC",
        "SimHei",
        "Arial Unicode MS",
    ):
        if family in fonts:
            plt.rcParams.update({"font.family": family, "axes.unicode_minus": False, "font.size": 10})
            return family
    raise RuntimeError("缺少中文字体，请安装 fonts-noto-cjk 后执行 fc-cache -f")


def first(mask):
    indices = np.flatnonzero(mask)
    return int(indices[0]) if len(indices) else None


def length(v):
    return np.linalg.norm(v, axis=1)


def scaled_mean(x, t):
    if len(t) < 2:
        return math.nan
    return np.sqrt(np.average(x[:-1] ** 2, weights=np.diff(t), axis=0))


def curve(plan, t):
    """在解析圆弧上计算参考位置、切向和圆心，保持北东地符号约定。"""
    t = np.asarray(t)
    chi, gamma, entry, speed, radius = plan[3:8]
    u = np.clip(t, 0, entry)
    half = gamma * u / (2 * entry) if entry else np.zeros_like(t)
    travel = speed * u * np.sinc(half / np.pi)
    p = np.tile(plan[:3], (len(t), 1))
    p[:, 0] += travel * np.cos(gamma - half) * np.cos(chi)
    p[:, 1] += travel * np.cos(gamma - half) * np.sin(chi)
    p[:, 2] += travel * np.sin(gamma - half)
    heading = np.full(len(t), chi)
    center = np.full((len(t), 2), np.nan)
    remaining = speed * np.maximum(t - entry, 0)
    for sign, total in zip(plan[8:11], plan[11:14]):
        s = np.clip(remaining, 0, total)
        if sign:
            active = (t >= entry) & (remaining >= 0) & (remaining < total)
            center[active] = p[active, :2] + sign * radius * np.column_stack(
                (-np.sin(heading[active]), np.cos(heading[active]))
            )
        angle = sign * s / radius
        mid = heading + angle / 2
        chord = s * np.sinc(angle / (2 * np.pi))
        p[:, :2] += chord[:, None] * np.column_stack((np.cos(mid), np.sin(mid)))
        heading += angle
        remaining -= total
    return p, heading, center


def measurements(case, mat):
    r = dict(case, 有效=False, 结局="缺测", **dict.fromkeys(STAGES, False))
    if mat is None:
        return r, None
    status = str(mat["status"])
    if status == "无效":
        r["结局"] = "无效"
        r["诊断"] = str(mat["message"])
        return r, None
    r["有效"] = True
    if status == "规划失败":
        r["结局"] = "规划未获有效解"
        return r, None
    s, plan = mat["trace"], mat["plan"]
    for key, target in mat.get("aliases", {}).items():
        s[key] = s[target]
    t = np.atleast_1d(mat["time"])
    if not len(t) or not np.allclose(np.diff(t), 0.02, rtol=0, atol=1e-7):
        raise ValueError("日志采样时钟缺失或不连续")
    names = [
        "position_NED_m",
        "velocity_feedback_mps",
        "issued_mps",
        "phase_reference_m",
        "transition_state",
        "after_plant_state",
        "native_feedback_kn",
        "port_gain",
        "endpoint_reached",
        "noise_input",
        "gust_rad",
    ]
    for name in names:
        if name in mat["clocks"] and not np.array_equal(mat["clocks"][name], t):
            raise ValueError("未对齐的信号时钟：" + name)
    count = len(t)

    def array(key, width):
        return np.asarray(s[key]).reshape(count, width)

    position = array(names[0], 3)
    crossing = first(position[:, 2] >= 0)
    # 海面以下的数值延拓保存在原始归档，不纳入有效飞行品质指标。
    end = crossing if crossing is not None else count
    if end == 0:
        raise ValueError("入场位置已穿越海面")
    t = t[:end]
    pos = position[:end]
    v, cmd, ref = (array(key, 3)[:end] for key in names[1:4])
    phase = array("transition_state", 10)[:end]
    state = array("after_plant_state", 9)[:end]
    if not all(np.isfinite(x).all() for x in (pos, v, cmd, ref, phase, state)):
        raise ValueError("有效飞行时段出现非有限状态")
    vs = case["ship"] * KN
    arr = float(mat["arrival"])
    goal, terminal_heading, _ = curve(plan, [arr])
    gap = vs * t - pos[:, 0]
    goal_error = length(np.column_stack((gap - case["distance"], pos[:, 1], pos[:, 2] - goal[0, 2])))
    course = np.degrees(np.arctan2(v[:, 1], v[:, 0]))
    cap = first(
        (t >= arr) & (t <= arr + 30 + 1e-8) & (goal_error <= 2) & (abs(course) <= 2) & (abs(v[:, 2]) < 0.70)
    )
    err = length(np.column_stack((gap - 95, pos[:, 1], pos[:, 2] + 50)))
    relative = length(v - np.array([vs, 0, 0]))
    rates = np.degrees(state[:, [5, 2, 6]])
    deviation = np.degrees(state[:, [7, 3]])
    yaw = (np.degrees(state[:, 8] + mat["trim"][2]) + 180) % 360 - 180
    gates = np.column_stack(
        (err <= 1, relative <= 0.20, abs(course) <= 1, abs(yaw) <= 2, abs(deviation) <= 2, abs(rates) <= 5)
    )
    valid = (phase[:, 0] == 2) & np.all(gates, axis=1)
    dwell = np.zeros(end)
    for k in range(1, end):
        if valid[k] and valid[k - 1]:
            dwell[k] = dwell[k - 1] + t[k] - t[k - 1]
    resets = np.flatnonzero(valid[:-1] & ~valid[1:]) + 1
    entered = first((phase[:, 0] == 2) & (err <= 1))
    settled = first(dwell >= 3 - 1e-9)
    pursued = np.flatnonzero(phase[:, 0] == 2)
    pursuit = int(np.argmin(abs(t - phase[pursued[0], 8]))) if len(pursued) else None
    recorded = array("endpoint_reached", 1)[:end, 0].astype(bool)
    if (settled is not None) != bool(recorded.any()):
        raise ValueError("驻留判据复核与停止标志不一致")
    braked = np.flatnonzero(phase[:, 0] >= 1)
    if len(braked) and (cap is None or abs(t[cap] - phase[braked[0], 1]) > 1e-7):
        raise ValueError("实测捕获判据与阶段记录不一致")
    if crossing is not None:
        outcome = "穿越海面"
    elif status == "积分中断":
        outcome = status
    elif settled is not None:
        outcome = "稳定交接"
    elif cap is None:
        outcome = "捕获超时"
    elif pursuit is None:
        outcome = "减速未完成"
    else:
        outcome = "追近超时"
    r.update(
        结局=outcome,
        规划成功=True,
        捕获=cap is not None,
        进入追近=pursuit is not None,
        完成=outcome == "稳定交接",
        规划长度=float(sum(plan[11:14])),
        计划到达=arr,
        末弧时长=float(plan[13] / plan[6]) if plan[10] else 0.0,
        曲线族="".join({0: "S", 1: "R", -1: "L"}[a] for a in plan[8:11]),
        复位次数=len(resets),
    )
    r.update(
        末帧舰后纵距=gap[-1],
        末帧高度=-pos[-1, 2],
        末帧位置误差=err[-1],
        末帧相对速度=relative[-1],
        滚转角偏差=deviation[-1, 0],
        俯仰角偏差=deviation[-1, 1],
        偏航角=yaw[-1],
    )
    for axis, k in zip(("滚转", "俯仰", "偏航"), range(3)):
        r["末帧" + axis + "角速率"] = rates[-1, k]
    r["规划终端水平残差"] = np.hypot(goal[0, 0] - (vs * arr - case["distance"]), goal[0, 1])
    r["规划终端航迹角误差"] = abs((np.degrees(terminal_heading[0]) + 180) % 360 - 180)
    r["结束时刻"] = float(mat["time"][crossing]) if crossing is not None else t[-1]
    for title, idx in [
        ("捕获时刻", cap),
        ("追近时刻", pursuit),
        ("首次位置入域", entered),
        ("首次联合达标", first(valid)),
        ("交接耗时", settled),
    ]:
        r[title] = t[idx] if idx is not None else np.nan
    if cap is not None:
        r.update(
            捕获滞后=t[cap] - arr, 捕获误差=goal_error[cap], 捕获闭合速度=v[cap, 0] - vs, 入口纵距=gap[cap]
        )
    if pursuit is not None and cap is not None:
        r.update(
            减速历时=t[pursuit] - t[cap],
            出口余量=gap[pursuit] - 95,
            距离消耗=gap[cap] - gap[pursuit],
            滤波时间常数=phase[pursued[0], 7],
        )
    if settled is not None:
        r["驻留等待"] = t[settled] - t[entered]
    _, heading, centers = curve(plan, t)
    planar = (t >= plan[5]) & (t <= arr) & (phase[:, 0] == 0)
    pe = pos - ref
    error_fields = {
        "沿程误差": pe[:, 0] * np.cos(heading) + pe[:, 1] * np.sin(heading),
        "横向误差": -pe[:, 0] * np.sin(heading) + pe[:, 1] * np.cos(heading),
        "高度误差": pe[:, 2],
    }
    radial = length(pos[:, :2] - centers) - plan[7]
    radial_segment = planar & np.isfinite(radial)
    if radial_segment.any():
        r["半径偏差峰值"] = np.max(abs(radial[radial_segment]))
        r["最小实飞半径"] = plan[7] + np.min(radial[radial_segment])
        if len(t) > 1:
            vn, ve = v[:, 0], v[:, 1]
            curvature = (vn * np.gradient(ve, t) - ve * np.gradient(vn, t)) / np.maximum(
                np.hypot(vn, ve), 1e-8
            ) ** 3
            r["曲率绝对偏差峰值"] = np.max(abs(abs(curvature[radial_segment]) - 1 / plan[7]))
    end_turn = t[cap] if cap is not None else min(t[-1], arr + 30)
    manoeuvre = (t >= plan[5]) & (t <= end_turn)
    r["计划平面机动历时"] = arr - plan[5]
    r["实飞平面机动历时"] = max(0, end_turn - plan[5])
    r["实飞平面航程"] = sum(length(np.diff(pos[manoeuvre, :2], axis=0)))
    for name, values in error_fields.items():
        if planar.any():
            r[name + "均方根"] = scaled_mean(values[planar], t[planar])
            r[name + "峰值"] = np.max(abs(values[planar]))
    for stage, label in [(0, "机动"), (1, "减速"), (2, "追近")]:
        use = phase[:, 0] == stage
        if use.any():
            for axis, values in zip("北东地", (v - cmd).T):
                r[label + axis + "速误差均方根"] = scaled_mean(values[use], t[use])
                r[label + axis + "速误差峰值"] = np.max(abs(values[use]))
    for k, name in enumerate(
        ("位置", "相对速度", "航迹角", "偏航角", "滚转角", "俯仰角", "滚转角速率", "俯仰角速率", "偏航角速率")
    ):
        r[name + "复位数"] = np.count_nonzero(~gates[resets, k])
    if settled is not None:
        window = (t >= t[settled] - 3 - 1e-8) & (t <= t[settled])
        r["最小角速率裕量"] = 5 - np.max(abs(rates[window]))
        for name, threshold, series in (
            ("位置（米）", 1, err),
            ("相对速度（米/秒）", 0.2, relative),
            ("航迹角（度）", 1, course),
            ("偏航角（度）", 2, yaw),
            ("滚转角（度）", 2, deviation[:, 0]),
            ("俯仰角（度）", 2, deviation[:, 1]),
            ("滚转角速率（度/秒）", 5, rates[:, 0]),
            ("俯仰角速率（度/秒）", 5, rates[:, 1]),
            ("偏航角速率（度/秒）", 5, rates[:, 2]),
        ):
            r["驻留窗最小裕量·" + name] = threshold - np.max(np.abs(series[window]))
    view = {
        "t": t,
        "pos": pos,
        "plan": plan,
        "arrival": arr,
        "gap": gap,
        "err": err,
        "relative": relative,
        "rates": rates,
        "gates": gates,
        "dwell": dwell,
        "resets": resets,
        "cap": cap,
        "pursuit": pursuit,
        "settled": settled,
        "entered": entered,
        "first_valid": first(valid),
        "v": length(v),
        "cmd": length(cmd),
        "native": length(array("native_feedback_kn", 3)[:end]) * KN,
        "gain": array("port_gain", 1)[:end, 0],
        "integral": np.r_[0, np.cumsum((v[:-1, 0] + v[1:, 0] - 2 * vs) * np.diff(t) / 2)],
    }
    return r, view


def finite(values):
    a = np.asarray(values, dtype=float)
    return a[np.isfinite(a)]


def median(values):
    a = finite(values)
    return np.median(a) if len(a) else np.nan


def table(folder, name, rows, columns=None, printable=False):
    fields = columns or list(dict.fromkeys(key for r in rows for key in r))

    def cell(x):
        if isinstance(x, (float, np.floating)):
            return f"{x:.10g}" if np.isfinite(x) else "—"
        if isinstance(x, (bool, np.bool_)):
            return "是" if x else "否"
        return x

    with (folder / (name + ".csv")).open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.writer(f)
        w.writerow(fields)
        for r in rows:
            w.writerow([cell(r.get(k, "—")) for k in fields])
    if printable:

        def cells(tag, values):
            return "<tr>" + "".join(f"<{tag}>{html.escape(str(cell(v)))}</{tag}>" for v in values) + "</tr>"

        head = cells("th", fields)
        body = "".join(cells("td", [r.get(k, "—") for k in fields]) for r in rows)
        (folder / (name + ".html")).write_text(
            f'<!doctype html><html lang="zh-CN"><meta charset="utf-8"><title>{name}</title>'
            "<style>@page{size:A4 landscape;margin:12mm}body{font-family:serif}table{border-collapse:collapse;border-block:2px solid}th,td{padding:.35em;text-align:center}thead{border-bottom:1px solid}caption{padding:1em}@media print{table{width:100%;font-size:8pt}tr{break-inside:avoid}}</style>"
            f"<table><caption>{name}</caption><thead>{head}</thead><tbody>{body}</tbody></table></html>",
            encoding="utf8",
        )


def interval_by_seed(items, statistic, stratified, seeds):
    # 每个编号为一个簇，所有方向、方法共享同一次抽取。
    if len({seed for seed, _ in items}) < 2:
        return np.nan, np.nan
    groups = (
        [[i for i, s in enumerate(seeds) if (s - 5101) % 3 == j] for j in range(3)]
        if stratified
        else [list(range(len(seeds)))]
    )
    rng = np.random.default_rng(5102)
    draws = np.concatenate([rng.choice(g, (5000, len(g))) for g in groups if g], axis=1)
    clusters = [[v for s, v in items if s == seed] for seed in seeds]
    counts = np.array([len(c) for c in clusters])
    nonempty = counts[draws].sum(1) > 0
    draws = draws[nonempty]
    if statistic == "mean":
        sums = np.array([sum(c) for c in clusters])
        estimates = sums[draws].sum(1) / counts[draws].sum(1)
    else:
        values = np.full((len(seeds), max(counts)), np.nan)
        for i, cluster in enumerate(clusters):
            values[i, : len(cluster)] = cluster
        estimates = np.nanmedian(values[draws].reshape(len(draws), -1), axis=1)
    return np.percentile(estimates, [2.5, 97.5])


def comparisons(rows, folder, methods=METHODS):
    counts = []
    pairs = []
    sensitivity = []
    strata = []
    direction_pairs = []
    continuous = []
    pair_details = []
    seeds = sorted({c["seed"] for c in rows})
    main = [c for c in rows if c["main"]]
    for wind, label in WINDS:
        for method in methods:
            group = [c for c in main if c["wind"] == wind and c["method"] == method]
            valid = sum(c["有效"] for c in group)
            totals = {k: sum(c[k] for c in group if c["有效"]) for k in STAGES}
            n = len(group)
            done = totals["完成"]
            ci = interval_by_seed(
                [(c["seed"], int(c["完成"])) for c in group if c["有效"]], "mean", True, seeds
            )
            counts.append(
                dict(
                    海况=label,
                    方法=method,
                    计划数=n,
                    有效数=valid,
                    **totals,
                    缺测数=n - valid,
                    有效样本完成率=done / valid if valid else np.nan,
                    有效样本区间下限=ci[0],
                    有效样本区间上限=ci[1],
                    缺测全失败下界=done / n if n else np.nan,
                    缺测全成功上界=(done + n - valid) / n if n else np.nan,
                )
            )
            for geo in sorted({(c["bearing"], c["offsetAngle"]) for c in group}):
                g = [c for c in group if (c["bearing"], c["offsetAngle"]) == geo]
                row = {
                    "海况": label,
                    "方法": method,
                    "方位角": geo[0],
                    "航迹偏角": geo[1],
                    "计划数": len(g),
                    "有效数": sum(c["有效"] for c in g),
                }
                den = len(g)
                for k in STAGES:
                    count = sum(c[k] for c in g if c["有效"])
                    row[k + "数"] = count
                    row[k + "条件通过率"] = count / den if den else np.nan
                    den = count
                strata.append(row)
        arms = {
            m: {
                (c["bearing"], c["offsetAngle"], c["seed"]): c
                for c in main
                if c["wind"] == wind and c["method"] == m and c["有效"]
            }
            for m in methods
        }
        contrasts = [("A", m) for m in methods if m != "A"]
        if "D" in methods:
            contrasts.extend([("B", "C"), ("B", "D")])
        for ref, m in contrasts:
            common = sorted(arms[ref].keys() & arms[m].keys())
            values = [(k[2], int(arms[ref][k]["完成"]) - int(arms[m][k]["完成"])) for k in common]
            metrics = ("末弧时长", "规划长度", "计划到达", "捕获滞后", "交接耗时")
            by_metric = {name: [] for name in metrics}
            for k in common:
                a, other = arms[ref][k], arms[m][k]
                detail = {
                    "海况": label,
                    "对照": ref + "−" + m,
                    "前者编号": a["id"],
                    "后者编号": other["id"],
                    "前者结局": a["结局"],
                    "后者结局": other["结局"],
                }
                for arm, prefix in [(a, "前者"), (other, "后者")]:
                    detail[prefix + "最后达到阶段"] = next((s for s in reversed(STAGES) if arm[s]), "入场")
                for name in metrics:
                    diff = a.get(name, np.nan) - other.get(name, np.nan)
                    detail[name + "差"] = diff
                    if np.isfinite(diff):
                        by_metric[name].append((k[2], diff))
                pair_details.append(detail)
            for name, diffs in by_metric.items():
                lo, hi = interval_by_seed(diffs, "median", True, seeds)
                continuous.append(
                    {
                        "海况": label,
                        "对照": ref + "−" + m,
                        "指标": name,
                        "有效配对数": len(diffs),
                        "配对差中位数": median([v for _, v in diffs]),
                        "区间下限": lo,
                        "区间上限": hi,
                    }
                )
            for bearing, angle in sorted({(c["bearing"], c["offsetAngle"]) for c in main}):
                sub = [
                    (k[2], int(arms[ref][k]["完成"]) - int(arms[m][k]["完成"]))
                    for k in common
                    if k[:2] == (bearing, angle)
                ]
                lower, upper = interval_by_seed(sub, "mean", True, seeds)
                direction_pairs.append(
                    {
                        "海况": label,
                        "方位角": bearing,
                        "航迹偏角": angle,
                        "对照": ref + "−" + m,
                        "有效配对数": len(sub),
                        "仅前者成功": sum(v == 1 for _, v in sub),
                        "仅后者成功": sum(v == -1 for _, v in sub),
                        "完成率差": np.mean([v for _, v in sub]) if sub else np.nan,
                        "区间下限": lower,
                        "区间上限": upper,
                    }
                )
            lo, hi = interval_by_seed(values, "mean", True, seeds)
            pairs.append(
                {
                    "海况": label,
                    "对照": ref + "−" + m,
                    "有效配对数": len(values),
                    "仅前者成功": sum(v == 1 for _, v in values),
                    "仅后者成功": sum(v == -1 for _, v in values),
                    "完成率差": np.mean([v for _, v in values]) if values else np.nan,
                    "区间下限": lo,
                    "区间上限": hi,
                }
            )
    special = [c for c in rows if c["special"]]
    for wind, label in WINDS:
        for method in methods:
            group = [c for c in special if c["wind"] == wind and c["method"] == method]
            baseline = {c["seed"]: c for c in group if all(c[k] == v for k, v in NOMINAL.items())}
            for param, levels in LEVELS.items():
                for val in levels:
                    selected = [c for c in group if c[param] == val]
                    if not selected:
                        continue
                    matched = [
                        (c, baseline[c["seed"]])
                        for c in selected
                        if c["有效"] and baseline[c["seed"]]["有效"]
                    ]
                    r = {
                        "参数": PARAMETERS[param],
                        "比较水平": val,
                        "名义值": NOMINAL[param],
                        "海况": label,
                        "方法": method,
                        "有效配对数": len(matched),
                    }
                    r["共同完成数"] = sum(c["完成"] and b["完成"] for c, b in matched)
                    for k, unit in [("捕获滞后", "秒"), ("出口余量", "米"), ("交接耗时", "秒")]:
                        differences = [
                            (c["seed"], c[k] - b[k])
                            for c, b in matched
                            if np.isfinite(c.get(k, np.nan)) and np.isfinite(b.get(k, np.nan))
                        ]
                        lo, hi = interval_by_seed(differences, "median", False, seeds)
                        r[k + "配对数"] = len(differences)
                        r[k + "差（" + unit + "）"] = median([v for _, v in differences])
                        r[k + "区间下限"] = lo
                        r[k + "区间上限"] = hi
                    sensitivity.append(r)
    table(folder, "表5.1-1 两档来流下各方法的阶段完成计数", counts, printable=True)
    table(folder, "表5.1-2 参数专项相对名义值的配对变化", sensitivity, printable=True)
    table(folder, "完成率配对差", pairs)
    table(folder, "主试验连续指标配对差", continuous)
    table(folder, "主试验逐对结果", pair_details)
    table(folder, "入场方向分层统计", strata)
    table(folder, "入场方向成对差", direction_pairs)
    return counts, pairs


def plot_results(folder, mode, views, rows, counts, pairs, methods=METHODS):
    setup_font()

    def save(fig, number, title):
        fig.suptitle(f"{mode} · {title}")
        for ax in fig.axes:
            ax.grid(True, alpha=0.18)
            handles, labels = ax.get_legend_handles_labels()
            if handles:
                unique = dict(zip(labels, handles))
                ax.legend(unique.values(), unique.keys(), fontsize=8, loc="best")
        fig.savefig(folder / f"图5.1-{number} {title}.png", dpi=180, bbox_inches="tight")
        plt.close(fig)

    def empty(ax, text):
        ax.text(0.5, 0.45, text, transform=ax.transAxes, ha="center", va="center", color="#684a40")

    fig, axes = plt.subplots(1, 2, figsize=(12, 5), constrained_layout=True)
    for ax, (wind, label) in zip(axes, WINDS):
        for method, color in zip(methods, COLORS):
            view = views.get((wind, method))
            if view is None:
                continue
            p = view["plan"]
            arr = view["arrival"]
            ends = p[5] + np.r_[0, np.cumsum(p[11:14])] / p[6]
            path, _, _ = curve(p, np.unique(np.r_[np.linspace(0, arr, 650), ends]))
            joints, _, _ = curve(p, ends)
            ax.plot(path[:, 1], path[:, 0], "--", color=color, lw=1, label=f"方法{method}规划")
            ax.scatter(
                joints[:, 1],
                joints[:, 0],
                marker="o",
                facecolors="none",
                edgecolors=color,
                s=22,
                label="航段连接点",
            )
            data = view["pos"]
            ax.plot(data[:, 1], data[:, 0], color=color, lw=1.4, label=f"方法{method}实飞")
            i = view["cap"]
            if i is not None:
                ax.scatter(data[i, 1], data[i, 0], c=color, marker="x", label="实测捕获点")
                ax.scatter(0, 30 * KN * view["t"][i], c="k", marker="^", label="捕获时舰位")
        ax.set(
            title=f"{label}（{wind} 米/秒），扰动编号 5102",
            xlabel="东向位置（米）",
            ylabel="北向位置（米）",
            aspect="equal",
        )
        if not ax.lines:
            empty(ax, "该场景缺少有效航迹")
    save(fig, 4, "代表场景的规划路径与实飞航迹")

    fig, axes = plt.subplots(4, 2, figsize=(12, 9), constrained_layout=True, squeeze=False)
    for col, (wind, label) in enumerate(WINDS):
        ax = axes[:, col]
        v = views.get((wind, "A"))
        ax[0].set_title(f"{label} · 方法A · 扰动编号 5102")
        if v is None or v["cap"] is None:
            empty(ax[0], "未捕获或记录缺失")
            continue
        i = v["cap"]
        t = v["t"] - v["t"][i]
        use = t >= -1
        for name, data in [("外部指令", v["cmd"]), ("外部实测", v["v"]), ("原生实测", v["native"])]:
            ax[0].plot(t[use], data[use], label=name)
        ax[1].plot(t[use], v["gain"][use])
        ax[2].plot(t[use], v["gap"][use], label="实测舰后纵距")
        ax[2].axhline(95, color="k", ls=":", label="尾随点")
        ax[3].plot(t[use], (v["integral"] - v["integral"][i])[use], label="北向相对速度积分")
        ax[3].plot(t[use], (v["gap"][i] - v["gap"])[use], "--", label="实测纵距消耗")
        j = v["pursuit"]
        if j is not None:
            for a in ax:
                a.axvline(t[j], color="#738098", ls="--", lw=0.8)
            ax[2].scatter(t[j], v["gap"][j], label=f"追近入口，余量 {v['gap'][j] - 95:.2f} 米")
        for a, y in zip(ax, ["速率（米/秒）", "端口增益", "舰后纵距（米）", "纵距变化（米）"]):
            a.set_ylabel(y)
        ax[-1].set_xlabel("相对捕获时刻（秒）")
    save(fig, 5, "减速指令、端口增益与舰后纵距")

    fig, axes = plt.subplots(5, 2, figsize=(13, 11), constrained_layout=True, squeeze=False)
    for col, (wind, label) in enumerate(WINDS):
        ax = axes[:, col]
        v = views.get((wind, "A"))
        ax[0].set_title(f"{label} · 方法A · 扰动编号 5102")
        if v is None:
            empty(ax[0], "代表场景缺测")
            continue
        t = v["t"]
        stop = v["settled"]
        ent = v["entered"]
        start = max(t[0], t[ent] - 3 if ent is not None else t[-1] - 10)
        cut = t >= start
        ax[0].plot(t[cut], v["err"][cut])
        ax[0].axhline(1, color="k", ls=":")
        ax[1].plot(t[cut], v["relative"][cut])
        ax[1].axhline(0.2, color="k", ls=":")
        for j, name in enumerate(("滚转", "俯仰", "偏航")):
            ax[2].plot(t[cut], v["rates"][cut, j], label=name)
        for value in [-5, 5]:
            ax[2].axhline(value, color="k", ls=":")
        # 分层显示四个布尔量，每一行的高电平表示该角度达标。
        for j, name in enumerate(("航迹", "偏航", "滚转", "俯仰")):
            ax[3].step(t[cut], j + v["gates"][cut, 2 + j] * 0.65, where="post", lw=1)
        ax[3].set_yticks(range(4))
        ax[3].set_yticklabels(["航迹", "偏航", "滚转", "俯仰"])
        ax[4].plot(t[cut], v["dwell"][cut], label="连续驻留")
        ax[4].axhline(3, color="k", ls=":")
        resets = v["resets"][t[v["resets"]] >= start]
        if len(resets):
            ax[4].scatter(t[resets], v["dwell"][resets], marker="x", label="复位")
        if ent is not None:
            ax[0].axvline(t[ent], ls="--", label="首次位置入域")
        if v["first_valid"] is not None:
            ax[4].axvline(t[v["first_valid"]], ls="--", color="#576b87", label="首次联合达标")
        if stop is not None:
            for a in ax:
                a.axvspan(t[stop] - 3, t[stop], color="#80b18c", alpha=0.18)
            ax[4].scatter(t[stop], v["dwell"][stop], label="稳定交接")
        for a, y in zip(
            ax, ["位置误差（米）", "相对速率（米/秒）", "角速率（度/秒）", "角度达标标志", "驻留时间（秒）"]
        ):
            a.set_ylabel(y)
        ax[-1].set_xlabel("入场后时间（秒）")
    save(fig, 6, "目标入域、姿态门限与驻留时间窗")

    fig, axes = plt.subplots(2, 2, figsize=(11, 7), constrained_layout=True)
    for i, (_, label) in enumerate(WINDS):
        left, right = axes[i]
        for m, c in zip(methods, COLORS):
            row = next(r for r in counts if r["海况"] == label and r["方法"] == m)
            left.plot(
                range(4), [row[s] / row["计划数"] if row["计划数"] else np.nan for s in STAGES], marker="o", color=c, label="方法" + m
            )
        left.set(xticks=range(4), xticklabels=STAGES, title=label, ylabel="累计通过比例", ylim=(-0.05, 1.05))
        right.axhline(0, color="k", ls=":")
        right.set(
            xticks=range(len(methods) - 1),
            xticklabels=["A−" + m for m in methods[1:]],
            ylabel="成对完成率差",
            title=label,
            ylim=(-1.25, 1.25),
            xlim=(-0.5, len(methods) - 1.5),
        )
        for j, r in enumerate(g for g in pairs if g["海况"] == label and g["对照"].startswith("A−")):
            d = r["完成率差"]
            if np.isfinite(d):
                right.scatter(j, d, color=COLORS[j])
            lo, hi = r["区间下限"], r["区间上限"]
            if np.isfinite(lo):
                right.vlines(j, lo, hi, color=COLORS[j], lw=3)
            interval = "区间样本不足" if not np.isfinite(lo) else "95%区间"
            note = (
                f"{r['有效配对数']} 对，{interval}\n"
                f"仅前者成功 {r['仅前者成功']}，仅后者成功 {r['仅后者成功']}"
            )
            right.annotate(
                note,
                (j, d if np.isfinite(d) else 0),
                xytext=(0, -24 if np.isfinite(d) and d > 0.7 else 9),
                textcoords="offset points",
                ha="center",
                fontsize=8,
            )
    save(fig, 7, "阶段完成率与成对成功率差")

    fig, axes = plt.subplots(2, 1, figsize=(10, 8), constrained_layout=True)
    special = [r for r in rows if r["special"] and r["有效"]]
    for (wind, label), marker in zip(WINDS, ("o", "s")):
        for m, color in zip(methods, COLORS):
            g = [r for r in special if r["wind"] == wind and r["method"] == m]
            rs = [r for r in g if all(r[k] == NOMINAL[k] for k in ("speed", "ship", "distance"))]
            radii = sorted({r["radius"] for r in rs})
            med = [median([r.get("半径偏差峰值", np.nan) for r in rs if r["radius"] == n]) for n in radii]
            axes[0].plot(
                radii,
                med,
                marker=marker,
                color=color,
                ls="-" if wind == 12 else "--",
                label=label + "·方法" + m,
            )
            usable = [r for r in g if np.isfinite(r.get("出口余量", np.nan))]
            if usable:
                axes[1].scatter(
                    [r["捕获闭合速度"] for r in usable],
                    [r["出口余量"] for r in usable],
                    marker=marker,
                    color=color,
                    s=17,
                    alpha=0.6,
                    label=label + "·方法" + m,
                )
                late = [r for r in usable if "超时" in r["结局"]]
                if late:
                    axes[1].scatter(
                        [r["捕获闭合速度"] for r in late],
                        [r["出口余量"] for r in late],
                        marker="x",
                        color="black",
                        label="超时",
                    )
    axes[0].set(xlabel="设定半径（米）", ylabel="径向误差峰值的中位数（米）")
    axes[1].axhline(0, color="k", ls=":")
    axes[1].set(xlabel="捕获时北向闭合速度（米/秒）", ylabel="减速出口余量（米，舰后为正）")
    absent = sum("超时" in r["结局"] and not np.isfinite(r.get("出口余量", np.nan)) for r in special)
    axes[1].set_title(f"超时且无减速出口记录的算例共 {absent} 个")
    save(fig, 8, "转弯半径、闭合速度与减速余量")


def geometry_comparisons(rows, folder, methods=METHODS):
    groups = {}
    for row in rows:
        if row.get("geometry", False):
            key = (row["wind"], row["bearing"], row["offsetAngle"], row["seed"])
            groups.setdefault(key, {})[row["method"]] = row
    if not groups:
        return
    details = []
    counts = {}
    for (w, b, a, seed), arms in sorted(groups.items()):
        detail = {"来流（米/秒）": w, "方位角（度）": b, "航迹偏角（度）": a, "扰动编号": seed}
        for m in methods:
            arm = arms.get(m, {})
            detail[m + "编号"] = arm.get("id", "—")
            detail[m + "结局"] = arm.get("结局", "缺测")
            detail[m + "曲线族"] = arm.get("曲线族", "—")
            detail[m + "规划长度（米）"] = arm.get("规划长度", np.nan)
            detail[m + "末弧时长（秒）"] = arm.get("末弧时长", np.nan)
            detail[m + "计划到达（秒）"] = arm.get("计划到达", np.nan)
        contrasts = (("A", "B"), ("B", "D")) if "D" in methods else (("A", "C"),)
        for ref, other in contrasts:
            a, b_arm = arms.get(ref, {}), arms.get(other, {})
            for name, unit in (("末弧时长", "秒"), ("规划长度", "米"), ("计划到达", "秒"), ("交接耗时", "秒")):
                detail[f"{ref}−{other}{name}差（{unit}）"] = a.get(name, np.nan) - b_arm.get(name, np.nan)
            kinds = ("同族", "异族", f"仅{ref}获解", f"仅{other}获解", "均未获解",
                     "均完成交接", f"仅{ref}完成交接", f"仅{other}完成交接", "均未完成交接")
            tag = ref + "−" + other
            count = counts.setdefault((w, tag), dict.fromkeys(("计划配对", "可判定配对", *kinds), 0))
            count["计划配对"] += 1
            if not (a.get("有效") and b_arm.get("有效")):
                continue
            count["可判定配对"] += 1
            if a["规划成功"] and b_arm["规划成功"]:
                kind = "同族" if a["曲线族"] == b_arm["曲线族"] else "异族"
            elif a["规划成功"]:
                kind = f"仅{ref}获解"
            elif b_arm["规划成功"]:
                kind = f"仅{other}获解"
            else:
                kind = "均未获解"
            count[kind] += 1
            completion = {(True, True): "均完成交接", (True, False): f"仅{ref}完成交接",
                          (False, True): f"仅{other}完成交接", (False, False): "均未完成交接"}
            count[completion[a["完成"], b_arm["完成"]]] += 1
        details.append(detail)
    table(folder, "近距几何专项逐对结果", details)
    table(folder, "近距几何专项候选族与交接计数", [
        {"来流（米/秒）": w, "对照": tag, **n} for (w, tag), n in counts.items()
    ])


def report(folder, jobs, mode, methods=METHODS):
    folder = Path(folder)
    out = folder / "图表"
    out.mkdir(exist_ok=True)
    rows = []
    views = {}
    tracks = {}
    reset_rows = []
    noise_by_seed = {}
    gust_by_case = {}
    for c in jobs:
        path = folder / "架次" / (c["id"] + ".mat")
        try:
            mat = None
            if path.exists():
                status = archive_status(folder, c)
                if status is None:
                    raise ValueError("原始归档缺少校验记录或摘要不匹配")
                mat = loadmat(path, simplify_cells=True)
                if mat["status"] != status:
                    raise ValueError("原始归档与校验记录的状态不一致")
            if mat is not None and any(mat["caseInfo"].get(k) != v for k, v in c.items()):
                raise ValueError("归档参数与清单不一致")
            if (
                mat is not None
                and str(mat["status"]) in ("已运行", "积分中断")
                and not np.array_equal(mat["environment"], [1, 0.02, c["seed"], c["wind"], 3])
            ):
                raise ValueError("噪声功率、采样周期、种子、风速或强度与计划不一致")
            row, v = measurements(c, mat)
            if v is not None and methods == METHODS:
                if bool(mat["useL1"]) != (c["method"] == "C"):
                    raise ValueError("归档制导模式与方法定义不符")
                if c["method"] == "A" and (abs(v["plan"][10]) != 1 or not row["末弧时长"] > 4):
                    raise ValueError("方法A的计划末段必须为时长严格大于4秒的圆弧")
            if v is not None:
                for bank, key, signal_name in [
                    (noise_by_seed, c["seed"], "noise_input"),
                    (gust_by_case, (c["seed"], c["wind"]), "gust_rad"),
                ]:
                    seq = np.atleast_1d(mat["trace"][signal_name])
                    prev = bank.get(key)
                    overlap = min(len(seq), len(prev)) if prev is not None else 0
                    if overlap and not np.array_equal(prev[:overlap], seq[:overlap]):
                        raise ValueError("同编号扰动在共同时间窗内不相同")
                    if prev is None or len(seq) > len(prev):
                        bank[key] = seq
                tags = np.array(
                    [
                        "位置",
                        "相对速度",
                        "航迹角",
                        "偏航角",
                        "滚转角",
                        "俯仰角",
                        "滚转角速率",
                        "俯仰角速率",
                        "偏航角速率",
                    ]
                )
                for k in v["resets"]:
                    reset_rows.append(
                        {
                            "算例编号": c["id"],
                            "复位时刻（秒）": v["t"][k],
                            "同时越界的判据": "、".join(tags[~v["gates"][k]]),
                        }
                    )
        except (
            OSError,
            ValueError,
            TypeError,
            IndexError,
            KeyError,
            EOFError,
            MatReadError,
            zlib.error,
        ) as exc:
            row, v = measurements(c, None)
            row.update(结局="日志无效", 诊断=str(exc))
            # 下次运行按原始参数补算校验失败的归档。
            path.with_suffix(".json").unlink(missing_ok=True)
        rows.append(row)
        if (c["offsetAngle"] == 0 and c["seed"] == 5102 and c.get("entryRange", 1852) == 1852
                and c["height"] == 75 and c["down"] == .75 and all(c[k] == val for k, val in NOMINAL.items())):
            bearing = c["bearing"] % 360
            if bearing in FIGURE_BEARINGS:
                tracks[c["wind"], bearing, c["method"]] = (row, None if v is None else v["pos"].copy())
        if c["main"] and c["bearing"] == 90 and c["offsetAngle"] == 0 and c["seed"] == 5102 and v is not None:
            views[c["wind"], c["method"]] = v
    table(out, "驻留复位事件", reset_rows, ["算例编号", "复位时刻（秒）", "同时越界的判据"])
    counts, pairs = comparisons(rows, out, methods)
    geometry_comparisons(rows, out, methods)
    table(out, "逐架次评价", [{LABELS.get(k, k): val for k, val in r.items()} for r in rows])
    quality = []
    for wind, label in WINDS:
        for m in methods:
            group = [r for r in rows if r["main"] and r["wind"] == wind and r["method"] == m and r["有效"]]
            error_keys = sorted(
                {
                    k
                    for r in group
                    for k in r
                    if k.endswith(("均方根", "峰值")) or k.startswith("驻留窗最小裕量")
                }
            )
            for key in (
                "末弧时长",
                "捕获误差",
                "捕获滞后",
                "减速历时",
                "出口余量",
                "驻留等待",
                "最小角速率裕量",
                "复位次数",
                *error_keys,
            ):
                vals = finite([r.get(key, np.nan) for r in group])
                quality.append(
                    {
                        "海况": label,
                        "方法": m,
                        "指标": key,
                        "样本数": len(vals),
                        "最小值": min(vals) if len(vals) else np.nan,
                        "中位数": median(vals),
                        "第95百分位数": np.percentile(vals, 95) if len(vals) else np.nan,
                    }
                )
    table(out, "飞行品质与终端驻留统计", quality)
    reasons = []
    for wind, label in WINDS:
        for m in methods:
            group = [r for r in rows if r["main"] and r["wind"] == wind and r["method"] == m]
            for result in sorted({r["结局"] for r in group}):
                reasons.append(
                    {
                        "海况": label,
                        "方法": m,
                        "结局": result,
                        "架次数": sum(r["结局"] == result for r in group),
                    }
                )
    table(out, "主试验结局与失效原因", reasons)
    plot_results(out, mode, views, rows, counts, pairs, methods)
    if len(tracks) == len(WINDS) * len(FIGURE_BEARINGS) * len(methods):
        draw_tracks(out, tracks, methods)
    (out / "批次说明.txt").write_text(
        f"{mode}。清单去重后共 {len(rows)} 个算例，有效 {sum(r['有效'] for r in rows)} 个。\n"
        "五、六级海况对应 CETI 的平均来流速度 12、15 米/秒。舰船匀速北航。\n"
        "图4至图6选取右舷入场、零航迹偏角、扰动编号5102的名义工况。图5和图6展示方法A。\n"
        f"图9在计划含十二个等距方位、两档来流和方法{'、'.join(methods)}时输出，图内标明实绘架次数。\n"
        "表中破折号表示该事件未发生、无可配对记录或独立扰动编号不足。连续指标采用米、秒、米/秒、度及度/秒。\n"
        "三维实飞位置完全重合的组数按各方法的完整有效时段逐采样核对。",
        encoding="utf8",
    )
    return sum(not r["有效"] for r in rows)
