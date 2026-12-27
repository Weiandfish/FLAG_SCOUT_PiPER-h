"""SIMULATION_ONLY / 离线模型基准. Deterministic synthetic single-joint comparisons.

Run python3 -B -m deploy.agilex_tuning.piper_benchmark [--json].
For one already segmented response, evaluate_log(csv.DictReader(file)) uses
the same SI metrics. No SDK, hardware parameters, or measured traces are used.
"""

from __future__ import annotations

import argparse
import json
import math
from typing import Iterable, Mapping

from .piper_control_modes import (
    ZERO, CommandLimits, JointGainProfile, TrajectoryProfiler,
    compute_external_impedance_torque, compute_mit_command,
)


LABEL = "SIMULATION_ONLY / 离线模型基准"
MODEL = "SYNTHETIC_2ND_ORDER_MODEL"
FIELDS = ("t", "q_des", "q_cur", "dq_cur", "tau_est")
GRID_HZ = 1000
DURATION_S = 3
INERTIA = 0.04
FRICTION = 0.08
STEP_RAD = 0.08
PULSE_NM = 0.12
RELEASE_S = 0.4
SPRING = 5.0
DAMPER = 0.18
LIMITS = CommandLimits()


def evaluate_log(rows: Iterable[Mapping], *, release_s: float | None = None) -> dict:
    """SIMULATION_ONLY / 离线模型基准. Pure metrics, no assumption of sensor provenance.

    Start the window at the step/pulse onset. Time in s, q in rad, dq in
    rad/s, tau_est in N·m. Rise uses interpolated first crossings from
    initial measured position to final target. Settling uses the first sample
    after the last violation with at least one more in-band sample. For a
    return to baseline use 2% of peak displacement and time from release_s
    (absolute log timestamp). Undefined or unobserved times return None.
    Steady error = mean absolute error of last 10% of samples. RMSE uses
    all samples. Jerk = second divided difference of velocity times two.
    """
    try:
        data = [tuple(float(row[key]) for key in FIELDS) for row in rows]
    except (KeyError, TypeError, ValueError, OverflowError) as exc:
        raise ValueError(f"expected numeric CSV columns {FIELDS}") from exc
    if len(data) < 3 or not all(math.isfinite(x) for row in data for x in row):
        raise ValueError("need at least three complete finite samples")
    t, target, q, dq, torque = zip(*data)
    dt = [b - a for a, b in zip(t, t[1:])]
    if min(dt) <= 0:
        raise ValueError("timestamps must increase strictly")
    start = t[0] if release_s is None else release_s
    if not t[0] <= start < t[-1]:
        raise ValueError("release outside log")
    step = target[-1] - q[0]
    peak = max(abs(x - q[0]) for x in q)
    rise = overshoot = settling = None
    if step and release_s is None:
        progress = [(x - q[0]) / step for x in q]

        def crossing(level):
            for i, (a, b) in enumerate(zip(progress, progress[1:])):
                if a < level <= b:
                    return t[i] + dt[i] * (level - a) / (b - a)
            return None

        low, high = crossing(0.1), crossing(0.9)
        if low is not None and high is not None:
            rise = high - low
        overshoot = 100 * max(0.0, max(progress) - 1)
    scale = abs(step) if step and release_s is None else peak
    if scale:
        band = 0.02 * scale
        first = next(i for i, time in enumerate(t) if time >= start)
        for i in range(first, len(t)):
            deviation = abs(q[i] - target[-1])
            if deviation > band and not math.isclose(deviation, band, rel_tol=1e-12):
                first = i + 1
        if first < len(t) - 1:
            settling = t[first] - start

    error = [abs(a - b) for a, b in zip(target, q)]
    tail = error[-math.ceil(len(error) / 10):]
    accel = [(b - a) / h for a, b, h in zip(dq, dq[1:], dt)]
    jerk = max(2 * abs(b - a) / (h + k)
               for a, b, h, k in zip(accel, accel[1:], dt, dt[1:]))
    return dict(
        rise_time_10_90_s=rise,
        settling_time_2pct_s=settling,
        overshoot_pct=overshoot,
        steady_state_err_rad=math.fsum(tail) / len(tail),
        tracking_rmse_rad=math.sqrt(math.fsum(e * e for e in error) / len(error)),
        peak_torque_nm=max(map(abs, torque)),
        max_jerk=jerk,
        peak_displacement_rad=peak,
    )


def _j1(value):
    return (value,) + ZERO[1:]


def _simulate(profile, hz, *, smooth=False, disturbance=False, impedance=False):
    """I*q'' = held controller torque + disturbance - b*q'.

    Semi-implicit Euler, fixed logging grid. One control period from sample
    to actuation, then zero-order hold. Use identical task steps for scoring,
    including planner latency. Only J1 moves, J2..6 stay at zero.
    """
    if hz not in (100, 200):
        raise ValueError("only 100 and 200 Hz comparisons are defined")
    stride = GRID_HZ // hz
    goal = 0.0 if disturbance else STEP_RAD
    planner = TrajectoryProfiler(ZERO, _j1(goal), duration_s=0.35, max_velocity_rad_s=0.5)
    q = dq = applied = pending = 0.0
    previous = ZERO
    for tick in range(GRID_HZ * DURATION_S + 1):
        t = tick / GRID_HZ
        if tick % stride == 0:
            applied = pending
            ref, vel = planner.sample(t) if smooth else (_j1(goal), ZERO)
            ff = ZERO
            if impedance:
                ff = compute_external_impedance_torque(
                    ref, vel, _j1(q), _j1(dq), _j1(SPRING), _j1(DAMPER), LIMITS)
            cmd = compute_mit_command(ref, vel, _j1(q), _j1(dq), ff,
                                      profile, LIMITS, previous_q_des=previous)
            pending = cmd.tau_est[0]
            previous = cmd.q_des
        yield dict(t=t, q_des=goal, q_cur=q, dq_cur=dq, tau_est=applied)
        load = PULSE_NM if disturbance and t < RELEASE_S else 0.0
        dq += (applied + load - FRICTION * dq) / (INERTIA * GRID_HZ)
        q += dq / GRID_HZ


def run_benchmark() -> dict:
    safe = JointGainProfile.safe_bringup()
    precise = JointGainProfile.precision_position()
    compliant = JointGainProfile.compliant_torque()
    cases = (
        ("safe_bringup", safe, 100, {}),
        ("precision_position", precise, 100, {}),
        ("precision_quintic", precise, 100, dict(smooth=True)),
        ("precision_position", precise, 200, {}),
        ("compliant_torque", compliant, 100, dict(disturbance=True)),
        ("external_impedance", compliant, 100, dict(disturbance=True, impedance=True)),
    )
    results = []
    for name, profile, hz, options in cases:
        pulse = options.get("disturbance", False)
        metrics = evaluate_log(_simulate(profile, hz, **options),
                               release_s=RELEASE_S if pulse else None)
        results.append(dict(case=name, hz=hz, delay_ms=1000 / hz,
                            j1_kp=profile.kp[0], j1_kd=profile.kd[0],
                            task="load_pulse" if pulse else "position_step", **metrics))
    return dict(
        label=LABEL, model=MODEL,
        settings=dict(inertia_kg_m2=INERTIA, viscous_nm_s_rad=FRICTION, grid_hz=GRID_HZ,
                      duration_s=DURATION_S, samples_per_case=GRID_HZ * DURATION_S + 1,
                      step_rad=STEP_RAD, pulse_nm=PULSE_NM, release_s=RELEASE_S,
                      spring_nm_rad=SPRING, damper_nm_s_rad=DAMPER,
                      torque_cap_nm=LIMITS.max_torque_nm, step_cap_rad=LIMITS.max_step_rad,
                      delay="one control period, zero-order hold",
                      scoring="common task step, pulse settling measured from release",
                      max_jerk_unit="rad/s^3"),
        results=results,
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--json", action="store_true", help="emit the full table as JSON")
    args = parser.parse_args()
    report = run_benchmark()
    if args.json:
        print(json.dumps(report, ensure_ascii=False, allow_nan=False, indent=2))
        return
    print(LABEL, MODEL)
    print(f"J1 step {STEP_RAD} rad | pulse {PULSE_NM} Nm for {RELEASE_S} s | "
          f"{GRID_HZ} Hz log | settling from step or unload | jerk in rad/s^3")
    columns = ("delay_ms", "rise_time_10_90_s", "settling_time_2pct_s", "overshoot_pct",
               "steady_state_err_rad", "tracking_rmse_rad", "peak_torque_nm", "max_jerk",
               "peak_displacement_rad")
    headers = ("delay_ms", "rise_s", "settle_s", "over_%", "ss_rad", "rmse_rad", "peak_Nm",
               "jerk", "disp_rad")
    print(f"{'case':<20} {'Hz':>4}", " ".join(f"{h:>10}" for h in headers))
    for row in report["results"]:
        values = ["--" if row[key] is None else f"{row[key]:.5g}" for key in columns]
        print(f"{row['case']:<20} {row['hz']:>4}", " ".join(f"{v:>10}" for v in values))


if __name__ == "__main__":
    main()
