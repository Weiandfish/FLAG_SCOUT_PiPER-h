"""Rebuild the 2026-12-27 hardware benchmark from four local files, offline.

Run with python3 deploy/generate_benchmark_report.py. No SDK or live modules
are loaded. FF is a logged controller command, not a torque sensor reading.
"""
from __future__ import annotations

import json
import math
from pathlib import Path
from statistics import fmean
from typing import NamedTuple
from xml.sax.saxutils import escape

ROOT = Path(__file__).resolve().parents[1]
LIVE = ROOT / "reports/runs/live"
RECORDINGS = ROOT / "deploy/robot_studio/recordings"
BAGS = ("studio_20261227_194607_032688.jsonl", "studio_20261227_200800_039376.jsonl")
TUNE = "piper_h_ee_force_tune_20261227.json"
SCOUT = "scout_mini_live_test_20261227.json"
REPORT = "system_id_crossval_20261227.json"
STATIC = (1, 2, 4)  # zero-based
GAINS = (1., 1., .95, 1., 1.1, 1.)
SCALE = (1., 2.05, 1.65, 1., 1.85, 1.)
CAP = (3.5, 6.5, 6.5, 3.5, 3.5, 3.5)
SLOW, FAST = .08, .15


class Sample(NamedTuple):
    dq: float
    current: float
    ff: float
    old: float
    loaded: float
    gain: float
    friction: float


def payload_gravity(arm, j):
    """Reconstruct the 0.60 kg model using recorded FK (mm), no driver import."""
    g = arm["gravity_comp_nm"][j]
    if j == 4:
        # Only the 0.25 kg terminal link acts on J5, at half the tip lever.
        g *= 1 + .60 / (.25 / 2)
    elif j in (1, 2):
        # J2 and J3 share axis (-sin(q1), cos(q1), 0).
        q1 = math.radians(arm["joints_deg"][0])
        links = arm["fk_links_mm"]
        dx, dy = (links[-1][i] - links[j+1][i] for i in (0, 1))
        g -= .00981 * .60 * (math.cos(q1)*dx + math.sin(q1)*dy)
    else:
        raise ValueError("Payload replay only defined for J2/J3/J5")
    return max(-4., min(4., g))


def read_bag(path):
    axes = [[] for _ in range(6)]
    kd = set()
    with path.open(encoding="utf-8") as stream:
        for count, line in enumerate(stream, 1):
            frame = json.loads(line)
            arm = frame["arms"]["arm_0"]
            if arm["drag_active"] is not True:
                continue
            if arm["simulated"] or not arm["connected"]:
                raise ValueError("Expected live hardware recording")
            t, p = arm["telemetry"], arm["drag_params"]
            kd.add(p["kd"])
            for j, axis in enumerate(axes):
                row = Sample(t["motor_speeds_rad_s"][j], t["motor_currents_a"][j],
                             arm["ff_torques_nm"][j], arm["gravity_comp_nm"][j],
                             payload_gravity(arm, j) if j in STATIC else 0.,
                             p["grav_gain"], p["friction_gain"])
                if not all(map(math.isfinite, row)):
                    raise ValueError(f"Non-finite telemetry at frame {count}")
                axis.append(row)
    if not axes[0]:
        raise ValueError("No active drag frames")
    return dict(file=path.name, frames=count, duration_s=round(frame["t"], 6),
                drag_active=len(axes[0]), kd=sorted(kd)), axes


def fit(x, y):
    """OLS with intercept. A constant response has undefined R²."""
    if len(x) < 2 or min(x) == max(x):
        return dict(slope=None, intercept=None, r2=None)
    mx, my = fmean(x), fmean(y)
    xx = math.fsum((u-mx)**2 for u in x)
    xy = math.fsum((u-mx)*(v-my) for u, v in zip(x, y))
    yy = math.fsum((v-my)**2 for v in y)
    return dict(slope=xy/xx, intercept=my-xy/xx*mx,
                r2=min(1., xy**2/(xx*yy)) if yy else None)


def p95(values):
    ordered = sorted(values)
    pos = .95 * (len(ordered)-1)
    lo = int(pos)
    return ordered[lo] + (pos-lo)*(ordered[math.ceil(pos)]-ordered[lo])


def errors(values):
    e = list(values)
    return dict(n=len(e), mean_nm=fmean(e), rmse_nm=math.sqrt(fmean(v*v for v in e)),
                p95_abs_nm=p95(map(abs, e)), p95_signed_nm=p95(e))


def slow_samples(axis):
    return [s for s in axis if abs(s.dq) < SLOW]


def gravity_check(rows, j):
    # Separate the historical scalar-gain setting from the proposed gains.
    unit = [s for s in rows if s.gain == 1 and s.friction == 0]
    unclipped = [s for s in unit if abs(s.ff) < CAP[j] and abs(s.loaded) < 4.]
    denom = math.fsum(s.loaded**2 for s in unclipped)
    scale = math.fsum(s.ff*s.loaded for s in unclipped)/denom if denom else None

    def replay(multiplier):
        return errors(s.ff - max(-CAP[j], min(CAP[j], s.loaded*multiplier)) for s in unit)

    return dict(n=len(unit), n_scale_fit=len(unclipped), scale_through_origin=scale,
                ff_minus_old=errors(s.ff-s.old for s in unit),
                ff_minus_loaded=replay(1.), ff_minus_scaled=replay(SCALE[j]),
                ff_minus_scaled_gains=replay(SCALE[j]*GAINS[j]))


def current_fit(rows):
    model = fit([s.current for s in rows], [s.ff for s in rows])
    return dict(n=len(rows), Kt_eff_nm_per_a=model["slope"],
                intercept_nm=model["intercept"], r2=model["r2"])


def static_stats(rows, j):
    model = current_fit(rows)
    k = model["Kt_eff_nm_per_a"]
    return dict(**model, zero_grav_gain_n=sum(s.gain == 0 for s in rows),
                positive_gain_only=current_fit([s for s in rows if s.gain > 0]),
                ff_minus_old=errors(s.ff-s.old for s in rows),
                kt_current_minus_old=errors(k*s.current-s.old for s in rows),
                unit_gain_no_friction=gravity_check(rows, j))


def validate(model, test):
    observed = [s.ff for s in test]
    mean = fmean(observed)
    e = [s.ff - (model["Kt_eff_nm_per_a"]*s.current + model["intercept_nm"]) for s in test]
    total = math.fsum((y-mean)**2 for y in observed)
    return dict(**errors(e), r2=1-math.fsum(v*v for v in e)/total if total else None)


def dynamic_stats(axis, kt):
    rows = [s for s in axis if abs(s.dq) > FAST]
    dq, current, ff = ([getattr(s, field) for s in rows] for field in ("dq", "current", "ff"))

    def remove_ff(y):
        m = fit(ff, y)
        if m["slope"] is None:
            return y
        return [v-m["intercept"]-m["slope"]*t for v, t in zip(y, ff)]

    # Partial regression removes FF from both variables (including gravity).
    partial = fit(remove_ff(dq), remove_ff(current))
    b = -partial["slope"] if partial["slope"] is not None else None
    return dict(n=len(rows), n_positive=sum(v > 0 for v in dq),
                current_vs_dq=fit(dq, current), ff_vs_dq=fit(dq, ff),
                partial_r2=partial["r2"], b_eff_a_s_per_rad=b,
                b_eff_nm_s_per_rad=kt*b if kt is not None and b is not None else None)


def analyze(bags):
    results = {}
    for label, (info, axes) in bags.items():
        static, dynamic = {}, {}
        for j, axis in enumerate(axes):
            key = f"J{j+1}"
            k = None
            if j in STATIC:
                static[key] = static_stats(slow_samples(axis), j)
                k = static[key]["Kt_eff_nm_per_a"]
            dynamic[key] = dynamic_stats(axis, k)
        results[label] = dict(**info, quasi_static=static, dynamic=dynamic)
    cv = {}
    for train, test in (("A", "B"), ("B", "A")):
        cv[f"{train}_to_{test}"] = {
            f"J{j+1}": validate(results[train]["quasi_static"][f"J{j+1}"],
                               slow_samples(bags[test][1][j])) for j in STATIC}
    return {
        "date": "2026-12-27", "grav_gains": GAINS, "_GRAV_SCALE": SCALE,
        "effective_multiplier": [round(a*b, 6) for a, b in zip(GAINS, SCALE)],
        "method": {
            "selection": "arm_0.drag_active == true, per-joint abs(motor_speeds_rad_s), including zero gain",
            "quasi_static_lt_rad_s": SLOW, "dynamic_gt_rad_s": FAST,
            "static": "OLS ff_torques_nm = Kt_eff * motor_currents_a + intercept. Old = gravity_comp_nm.",
            "residuals": "First minus second in Nm. Kt*I excludes intercept. P95 linear at 0.95*(n-1).",
            "replay": "grav_gain=1, friction_gain=0. Add 0.60 kg tip load to old via FK, clip to ±4 Nm, "
                      "apply scale then optional gains and axis cap. Fit scale through origin excluding cap hits.",
            "cap_nm": CAP,
            "cross_validation": "Fit slope and intercept on one whole bag, score observed minus predicted FF "
                                "on the other. R² uses the held-out mean. Frames are time-correlated.",
            "dynamic": "OLS y vs dq (rad/s), y=current (A) or ff (Nm). b_eff = -partial slope of current "
                       "vs dq controlling for FF and intercept. Constant FF drops out. Multiply by same-bag Kt "
                       "only on J2/J3/J5. Null means insufficient variation, samples or torque calibration.",
        },
        "recordings": results, "cross_validation": cv,
        "interpretation_zh": [
            "录包前馈为控制指令，电流换算仅作代理。两包增益、摩擦设置和姿态分布不同，不能直接辨识真实负载或持位误差。",
            "在重力增益为 1、摩擦增益为 0 的子集中，A 接近含载荷的未缩放模型，B 接近仅应用 _GRAV_SCALE 的模型。",
            "相对 B 的指令，叠加 grav_gains 将减小 J3 负向补偿幅值并增大 J5 负向补偿幅值。两包均未直接验证这组分轴增益的持位效果。",
            "J3 全样本拟合截距均为正，但只保留正重力增益帧后 A 包截距变负，无法确认固定静差。优先复核电流零点及双向静摩擦，用同载荷、同姿态的松手漂移对照检验 J3 和 J5。J2 应区分限幅帧与非限幅帧。",
            "B 的 J2、J3 速度偏回归解释度低，J6 两包动态样本不足。b_eff 受闭环控制、手动施力与采样时差影响，不能直接作为机械黏性阻尼或驱动 Kd。",
        ],
    }


# Static, standalone SVG. Only fixed labels and formatted numerical data enter the files.
BG, PANEL, EDGE, TRACK = "#0d1117", "#161b22", "#33404f", "#253141"
WHITE, DIM = "#f0f6fc", "#afc0d3"
BLUE, GREEN, GOLD, PURPLE = "#69b8ff", "#4de5bb", "#ffbd69", "#c39aff"
COLORS = (BLUE, GREEN, GOLD)


class Figure:
    def __init__(self, height, index, device, title, subtitle):
        self.height = height
        self.svg = [
            f'<svg xmlns="http://www.w3.org/2000/svg" width="1440" height="{height}" '
            f'viewBox="0 0 1440 {height}" role="img" aria-labelledby="title desc">',
            f'<title id="title">{escape(device)} · {escape(title)}</title><desc id="desc">{escape(subtitle)}</desc>',
            '<g font-family="Arial, Helvetica, PingFang SC, Microsoft YaHei, Noto Sans CJK SC, sans-serif">',
        ]
        self.rect(0, 0, 1440, height, BG)
        self.rect(44, 30, 6, 18, GREEN, 2)
        self.text(62, 45, f"{index:02d}   /   {device}     •     BENCHMARK", 17, GREEN, 700)
        self.text(44, 96, title, 36, WHITE, 700)
        self.text(44, 132, subtitle, 19, DIM)
        self.rect(1180, 26, 216, 38, "#12342f", 8)
        self.text(1288, 51, "[REAL HARDWARE]", 17, GREEN, 700, "middle")
        self.text(1396, 96, "2026-12-27", 19, DIM, 600, "end")

    def text(self, x, y, label, size=18, color=WHITE, weight=400, anchor="start"):
        self.svg.append(f'<text x="{x:g}" y="{y:g}" fill="{color}" font-size="{size}" '
                        f'font-weight="{weight}" text-anchor="{anchor}">{escape(str(label))}</text>')

    def rect(self, x, y, w, h, color, radius=0):
        self.svg.append(f'<rect x="{x:.2f}" y="{y:.2f}" width="{w:.2f}" height="{h:.2f}" '
                        f'rx="{radius}" fill="{color}"/>')

    def line(self, x, y, x2, y2, color=EDGE, width=1):
        self.svg.append(f'<line x1="{x:.2f}" y1="{y:.2f}" x2="{x2:.2f}" y2="{y2:.2f}" '
                        f'stroke="{color}" stroke-width="{width}"/>')

    def dot(self, x, y, radius, color, opacity=1):
        self.svg.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="{radius}" fill="{color}" '
                        f'fill-opacity="{opacity}"/>')

    def bar(self, x, y, width, fraction, color, h=12):
        self.rect(x, y-h/2, width, h, TRACK, h/2)
        if fraction:
            self.rect(x, y-h/2, width*fraction, h, color, h/2)
        else:
            self.dot(x, y, h/2, color)

    def key(self, x, label, color):
        self.dot(x+6, 171, 6, color)
        self.text(x+22, 177, label, 18, color, 600)

    def finish(self, note):
        self.line(44, self.height-61, 1396, self.height-61)
        self.text(44, self.height-24, note, 18, DIM)
        return "\n".join(self.svg + ["</g>", "</svg>", ""])


def ee_plot(steps):
    groups = [(mode, speed, [r for r in steps if (r["mode"], r["speed_pct"]) == (mode, speed)])
              for mode, speed in (("MOVE_P", 30), ("MOVE_P", 60), ("MOVE_L", 50))]
    for mode, _, group in groups:
        axis, dist = ("Z", 40) if mode == "MOVE_P" else ("X", 35)
        if len(group) != 2 or {r["axis"] for r in group} != {axis} or {
                r["delta_xyz"]["XYZ".index(axis)] for r in group} != {-dist, dist}:
            raise ValueError("Expected a pair of opposite steps")
    f = Figure(852, 1, "PiPER-H", "末端阶跃响应    /    End-effector steps",
               "MOVE_P   Z ±40 mm     ·     MOVE_L   X ±35 mm     ·     各取正反向两次均值，方向与行程不同，跨模式仅作描述性比较。")
    f.key(44, "MOVE_P 30%", BLUE)
    f.key(262, "MOVE_P 60% ★", GREEN)
    f.key(505, "MOVE_L 50% ★", GOLD)
    f.text(1396, 177, "★ 推荐预设     /     白线标出两次观测范围", 18, DIM, anchor="end")
    metrics = (
        ("rise_10_90_s", "上升时间", "Rise · 10–90%", "ms", 1000, 900, 1),
        ("settle_1mm_s", "回稳时间", "Settling · ±1 mm", "ms", 1000, 1500, 1),
        ("final_err_3d_mm", "稳态 3D 误差", "Final 3D error", "mm", 1, .9, 3),
        ("off_axis_dev_mm", "最大直线偏离", "Peak cross-track", "mm", 1, 9, 3),
    )
    for i, (key, name, en, unit, factor, limit, digits) in enumerate(metrics):
        x, y = 44+686*(i%2), 204+292*(i//2)
        f.rect(x, y, 666, 272, PANEL, 16)
        f.text(x+24, y+41, name, 24, WHITE, 600)
        f.text(x+225, y+40, en, 18, DIM)
        f.text(x+640, y+40, unit, 20, DIM, 600, "end")
        left, width = x+176, 350
        for tick in range(4):
            xx = left+width*tick/3
            f.line(xx, y+67, xx, y+226)
            f.text(xx, y+250, f"{limit*tick/3:g}", 16, DIM, anchor="middle")
        for idx, (mode, speed, group) in enumerate(groups):
            yy = y+92+54*idx
            values = [r[key]*factor for r in group]
            avg = fmean(values)
            f.text(x+24, yy+6, f"{mode} {speed}%", 18, COLORS[idx], 600)
            f.bar(left, yy, width, avg/limit, COLORS[idx], 18)
            lo, hi = [left+width*v/limit for v in sorted(values)]
            f.line(lo, yy, hi, yy, WHITE, 3)
            for end in (lo, hi):
                f.line(end, yy-6, end, yy+6, WHITE, 2)
            f.text(x+640, yy+7, f"{avg:.{digits}f}", 22, WHITE, 600, "end")
    return f.finish("点到点定位推荐 MOVE_P 60%，本次平均末端误差最小。直线路径可选 MOVE_L 50%，本次平均偏离最小，回稳较慢。")


def mit_plot(steps):
    presets = ("soft", "balanced", "crisp")
    rows = {(r["joint"], r["label"]): r for r in steps}
    f = Figure(952, 2, "PiPER-H", "MIT 关节阶跃    /    Control presets",
               "每种预设、每个关节各一次阶跃     ·     同一指标两轴共用量程     ·     稳态误差按绝对值绘制，数字保留符号。")
    for i, name in enumerate(("soft", "balanced ★", "crisp")):
        f.key((44, 194, 430)[i], name, COLORS[i])
    f.text(1396, 177, "★ 推荐 balanced   /   两轴均无超调", 18, GREEN, 600, "end")
    metrics = (
        ("rise_10_90_s", "上升时间", "Rise 10–90%  ·  ms", 1000, 250, 0),
        ("settle_05deg_s", "回稳时间", "Settling ±0.5°  ·  ms", 1000, 300, 0),
        ("final_err_deg", "稳态误差", "Final error  ·  °", 1, 1.6, 3),
        ("overshoot_deg", "超调", "Overshoot  ·  °", 1, .5, 2),
        ("peak_cur_a", "峰值电流", "Peak current  ·  A", 1, 3, 3),
    )
    for col, (joint, angle) in enumerate((("J5", 8), ("J3", -6))):
        x = 308+554*col
        f.rect(x, 203, 534, 665, PANEL, 16)
        f.text(x+24, 246, f"{joint}  ({angle:+d}°)", 27, WHITE, 700)
        f.text(x+510, 244, "soft   /   balanced   /   crisp", 17, DIM, anchor="end")
        for i, (key, name, en, factor, limit, digits) in enumerate(metrics):
            y = 268+i*119
            if not col:
                f.text(44, y+54, name, 23, WHITE, 600)
                f.text(44, y+83, en, 17, DIM)
            f.line(x+24, y, x+510, y)
            for n, preset in enumerate(presets):
                r = rows[joint, preset]
                if r["step_deg"] != angle:
                    raise ValueError("Unexpected MIT step")
                val, yy = r[key], y+29+n*31
                if val is None:
                    f.text(x+24, yy+6, "N/A   ·   无时间记录", 17, COLORS[n])
                    continue
                val *= factor
                f.bar(x+24, yy, 378, abs(val)/limit, COLORS[n])
                sign = "+" if key == "final_err_deg" and val > 0 else ""
                f.text(x+510, yy+6, f"{sign}{val:.{digits}f}", 19, COLORS[n], 600, "end")
    return f.finish("N/A 表示原始记录缺失，未按零计。J3 的 soft 终值偏差超过 ±0.5°。crisp 回稳较快，两轴均出现超调。")


def scatter_plot(bags, report):
    f = Figure(1016, 3, "PiPER-H", "拖动示教    /    Current to feedforward",
               "逐关节筛选   drag_active = true   ·   |dq| < 0.08 rad/s    /    横轴为电流 I (A)，纵轴为前馈指令 FF (N·m)。")
    for x, label, color in ((44, "A", BLUE), (270, "B", GREEN)):
        f.key(x, f"{label}   /   {bags[label][0]['duration_s']:.1f} s", color)
    f.line(540, 171, 590, 171, GOLD, 3)
    f.text(602, 177, "OLS   ·   FF = Kt_eff × I + c", 18, GOLD, 600)
    f.text(1396, 177, "Kt_eff   /   N·m/A", 18, DIM, 600, "end")
    scales = {
        1: ((0, .4, .8, 1.2, 1.6), (0, 2, 4, 6)),
        2: ((-1.2, -.9, -.6, -.3, 0), (-6, -4, -2, 0)),
        4: ((-.8, -.6, -.4, -.2, 0), (-1.2, -.8, -.4, 0)),
    }
    for row, label in enumerate("AB"):
        color = COLORS[row]
        for col, j in enumerate(STATIC):
            x, y = 44+456*col, 203+376*row
            name = f"J{j+1}"
            data = slow_samples(bags[label][1][j])
            m = report["recordings"][label]["quasi_static"][name]
            k, c = m["Kt_eff_nm_per_a"], m["intercept_nm"]
            f.rect(x, y, 440, 360, PANEL, 16)
            f.text(x+24, y+39, f"{label}   /   {name}", 24, color, 700)
            f.text(x+416, y+39, f"n = {len(data):,}", 19, DIM, 600, "end")
            f.text(x+24, y+74, f"Kt_eff  {k:.4f}", 20, WHITE, 600)
            f.text(x+416, y+74, f"R²  {m['r2']:.4f}", 20, WHITE, 600, "end")
            xt, yt = scales[j]

            def px(v):
                return x+88+301*(v-xt[0])/(xt[-1]-xt[0])

            def py(v):
                return y+286-169*(v-yt[0])/(yt[-1]-yt[0])

            for tick in xt:
                f.line(px(tick), y+96, px(tick), y+311, EDGE if tick else "#65788d")
                f.text(px(tick), y+338, f"{tick:g}", 16, DIM, anchor="middle")
            for tick in yt:
                f.line(x+61, py(tick), x+416, py(tick), EDGE if tick else "#65788d")
                f.text(x+50, py(tick)+5, f"{tick:g}", 16, DIM, anchor="end")
            # Show temporal coverage and the largest deviations. All rows enter the fit.
            outliers = sorted(range(len(data)),
                              key=lambda i: abs(data[i].ff-k*data[i].current-c), reverse=True)[:10]
            indices = {round(i*(len(data)-1)/89) for i in range(90)} | set(outliers)
            for i in sorted(indices):
                s = data[i]
                f.dot(px(s.current), py(s.ff), 3.8, color, .66)
            lo, hi = min(s.current for s in data), max(s.current for s in data)
            f.line(px(lo), py(k*lo+c), px(hi), py(k*hi+c), GOLD, 2.5)
    return f.finish("每格最多 100 点（按时间等距抽取并补入最大残差点）。拟合使用全部 n 帧，含重力增益为零的时段。前馈指令不代表独立测得的负载力矩。")


def scout_plot(data):
    rows = {r["label"]: r for r in data["tests"]}
    start, end = data["initial"], data["final"]
    err = max(start["error_code"], end["error_code"], *(r["max_err_code"] for r in rows.values()))
    if start["vy"] != 0 or end["vy"] != 0 or start["voltage_v"] != end["voltage_v"]:
        raise ValueError("Unexpected base status")
    f = Figure(780, 4, "SCOUT MINI", "四向脉冲响应    /    Drive & turn",
               "标准轮   vy=0（起止）    ·    柱长为速度绝对值，指令数字保留方向。实测峰值为幅值，停稳值取停止段末帧。")
    for x, name, color in zip((44, 262, 518), ("指令  Command", "实测峰值  |Peak|", "停稳  End"), COLORS):
        f.key(x, name, color)
    f.text(1396, 177, f"{start['voltage_v']:.1f} V     /     err=0x{err:04X}", 20, GREEN, 600, "end")
    groups = (
        ("直行  /  Translation", "vx", "m/s", .14, (("forward", "前进  Forward"), ("backward", "后退  Backward"))),
        ("转向  /  Rotation", "wz", "rad/s", .35, (("turn_left", "左转  Left"), ("turn_right", "右转  Right"))),
    )
    for col, (title, axis, unit, limit, directions) in enumerate(groups):
        x = 44+686*col
        f.rect(x, 204, 666, 494, PANEL, 16)
        f.text(x+24, 248, title, 25, WHITE, 600)
        f.text(x+640, 248, f"{axis}   /   {unit}", 20, DIM, 600, "end")
        for idx, (key, name) in enumerate(directions):
            r, y = rows[key], 272+210*idx
            f.line(x+24, y, x+640, y)
            f.text(x+24, y+38, name, 21, WHITE, 600)
            f.text(x+640, y+38, f"{r['duration_s']:.1f} s    ·    n = {r['trace_samples']}", 18, DIM, anchor="end")
            for i, field in enumerate(("cmd", "peak", "end")):
                value, yy = r[f"{field}_{axis}"], y+78+42*i
                f.text(x+24, yy+6, ("CMD", "PEAK", "END")[i], 17, COLORS[i], 600)
                f.bar(x+110, yy, 408, abs(value)/limit, COLORS[i], 16)
                label = f"{value:+.3f}" if i == 0 else f"{value:.3f}"
                f.text(x+640, yy+7, label, 22, COLORS[i], 600, "end")
    return f.finish("四次停止段末帧的 vx 与 wz 均为零。直行和转向分别使用线速度和角速度量程，峰值幅度无法单独验证运动方向。")


def build():
    bags = {label: read_bag(RECORDINGS / filename) for label, filename in zip("AB", BAGS)}
    report = analyze(bags)
    tune = json.loads((LIVE / TUNE).read_text(encoding="utf-8"))
    scout = json.loads((LIVE / SCOUT).read_text(encoding="utf-8"))
    plots = {
        "piper_ee_step_comparison.svg": ee_plot(tune["ee_steps"]),
        "piper_mit_presets.svg": mit_plot(tune["mit_steps"]),
        "piper_drag_residual_fit.svg": scatter_plot(bags, report),
        "scout_mini_4dir_response.svg": scout_plot(scout),
    }
    return report, plots


def main():
    report, plots = build()
    (LIVE / "plots").mkdir(exist_ok=True)
    outputs = {LIVE / REPORT: json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False)+"\n"}
    outputs.update({LIVE / "plots" / filename: svg for filename, svg in plots.items()})
    for path, contents in outputs.items():
        path.write_text(contents, encoding="utf-8")
        print(path.relative_to(ROOT))


if __name__ == "__main__":
    main()
