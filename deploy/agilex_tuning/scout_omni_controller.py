"""Offline SCOUT MINI Omni body commands and SIMULATION_ONLY step responses.

No device access, publishing or CAN packing. Map vx, vy, wz to Twist.linear.x,
linear.y, angular.z respectively. Future integration must use the verified
scout_mini_omni_base.launch.py / ugv_sdk path and independent safety interlocks.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass, fields
import json
import math
from numbers import Real
from pathlib import Path
import time


AXES = ("vx", "vy", "wz")
ZERO = (0.0, 0.0, 0.0)
IDENTITY = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
FAST_WARNING = "警告！fast_demo 需完成空载与地面打滑实测后解锁"
PRESETS_PATH = Path(__file__).with_name("scout_omni_presets.yaml")


def _finite(value: Real) -> float:
    if isinstance(value, bool) or not isinstance(value, Real):
        raise ValueError("expected a finite real number")
    try:
        result = float(value)
    except OverflowError as exc:
        raise ValueError("number out of range") from exc
    if not math.isfinite(result):
        raise ValueError("expected a finite real number")
    return result or 0.0


@dataclass(frozen=True)
class OmniTuningProfile:
    """SI units. Deceleration fields are positive magnitudes. Matrix order is x,y,yaw."""

    name: str
    max_vx: float
    max_vy: float
    max_wz: float
    max_accel_x: float
    max_accel_y: float
    max_accel_wz: float
    max_decel_x: float
    max_decel_y: float
    max_decel_wz: float
    cmd_hz: float = 50.0
    watchdog_timeout_s: float = 0.5
    host_timeout_s: float = 0.25
    deadzone_comp_vx: float = 0.0
    deadzone_comp_vy: float = 0.0
    deadzone_comp_wz: float = 0.0
    ff_scale_vx: float = 1.0
    ff_scale_vy: float = 1.0
    ff_scale_wz: float = 1.0
    cross_coupling: tuple[tuple[float, ...], ...] = IDENTITY

    def __post_init__(self):
        if not isinstance(self.name, str) or not self.name.strip():
            raise ValueError("profile name required")
        for field in fields(self):
            key = field.name
            if key in ("name", "cross_coupling"):
                continue
            value = _finite(getattr(self, key))
            if value < 0 or (value == 0 and not key.startswith("deadzone_comp_")):
                raise ValueError(f"invalid {key}")
            object.__setattr__(self, key, value)
        if self.cmd_hz <= 10 or self.host_timeout_s + 1 / self.cmd_hz >= self.watchdog_timeout_s:
            raise ValueError("require >10 Hz and a full tick of margin before watchdog")
        try:
            matrix = tuple(tuple(map(_finite, row)) for row in self.cross_coupling)
        except TypeError as exc:
            raise ValueError("expected a 3x3 matrix") from exc
        if len(matrix) != 3 or any(len(row) != 3 for row in matrix):
            raise ValueError("expected a 3x3 matrix")
        object.__setattr__(self, "cross_coupling", matrix)
        if any(d >= limit for d, limit in zip(self.deadzone, self.limits)):
            raise ValueError("deadzone must be smaller than the axis limit")

    @property
    def limits(self):
        return self.max_vx, self.max_vy, self.max_wz

    @property
    def deadzone(self):
        return self.deadzone_comp_vx, self.deadzone_comp_vy, self.deadzone_comp_wz


PRESETS = {
    "safe_bringup": OmniTuningProfile("safe_bringup", 0.15, 0.15, 0.40,
                                      0.30, 0.30, 0.80, 0.50, 0.50, 1.20),
    "agile_omni": OmniTuningProfile("agile_omni", 0.80, 0.65, 1.40,
                                    1.00, 1.20, 2.00, 1.60, 1.80, 3.00),
    "fast_demo": OmniTuningProfile("fast_demo", 1.10, 0.90, 1.75,
                                   1.60, 1.80, 2.80, 2.20, 2.40, 4.00),
}


def load_presets(path=PRESETS_PATH) -> dict[str, OmniTuningProfile]:
    """Read the JSON flow mapping under 'presets' in the supplied YAML format."""
    raw = Path(path).read_text(encoding="utf-8")
    _, marker, body = ("\n" + raw).partition("\npresets:\n")
    if not marker:
        raise ValueError("missing presets mapping")
    data = json.loads(body)
    profiles = {key: OmniTuningProfile(**values) for key, values in data.items()}
    if any(key != profile.name for key, profile in profiles.items()):
        raise ValueError("preset key/name mismatch")
    return profiles


DIRECTIONS = {
    "forward": (1, 0, 0), "backward": (-1, 0, 0),
    "strafe_left": (0, 1, 0), "strafe_right": (0, -1, 0),
    "turn_left": (0, 0, 1), "turn_right": (0, 0, -1),
    "diag_fl": (1, 1, 0), "diag_fr": (1, -1, 0),
    "diag_bl": (-1, 1, 0), "diag_br": (-1, -1, 0),
    "stop": ZERO,
}


def _limit(velocity, limits):
    """Radial projection onto the XY speed ellipse. Yaw has independent units."""
    x, y, w = velocity
    mx, my, mw = limits
    # Normalize first so even finite requests near DBL_MAX retain their bearing.
    scale = max(abs(x), abs(y), 1.0)
    divisor = max(1 / scale, math.hypot(x / scale / mx, y / scale / my))
    return x / scale / divisor, y / scale / divisor, max(-mw, min(mw, w))


def _ramp(current, target, accel, decel, dt):
    if current * target < 0:
        target = 0.0  # brake to rest before reversing
    delta = target - current
    bound = (accel if abs(target) > abs(current) else decel) * dt
    if abs(delta) <= bound:
        return target
    return current + math.copysign(bound, delta)


class OmniResponseController:
    """Single-threaded. Tick once per period using one monotonic clock in seconds.

    Nominal ticks use 1/cmd_hz. Early ticks can only use the elapsed time, and
    late ticks never catch up in bursts. Software zeroing affects commands only.
    """

    def __init__(self, profile: OmniTuningProfile | str = "safe_bringup", *,
                 simulation_only=False, fast_demo_calibrated=False):
        self.profile = p = PRESETS[profile] if isinstance(profile, str) else profile
        if p.name == "fast_demo" and simulation_only is not True and fast_demo_calibrated is not True:
            raise ValueError(FAST_WARNING)
        self.dt = 1.0 / p.cmd_hz
        self._accel = (p.max_accel_x, p.max_accel_y, p.max_accel_wz)
        self._decel = (p.max_decel_x, p.max_decel_y, p.max_decel_wz)
        self._estop = False
        self._last_step = None
        self._reset()

    def _reset(self):
        self._heartbeat = None
        self._target = self._output = ZERO

    def trigger_estop(self) -> dict[str, float]:
        self._estop = True
        self._reset()
        return dict(zip(AXES, ZERO))

    def clear_estop(self):
        if self._estop:
            self._reset()
            self._estop = False

    def _check_time(self, now):
        now = _finite(now)
        if any(t is not None and now < t for t in (self._last_step, self._heartbeat)):
            raise ValueError("clock went backwards")
        return now

    def set_command(self, vx, vy, wz, *, now):
        """Validate, compensate and re-limit the target before the final slew limiter."""
        p = self.profile
        try:
            now = self._check_time(now)
            x, y, w = _limit(tuple(map(_finite, (vx, vy, wz))), p.limits)
            if self._estop:
                return
            feed = (x * p.ff_scale_vx, y * p.ff_scale_vy, w * p.ff_scale_wz)
            adjusted = []
            for row, dz, limit in zip(p.cross_coupling, p.deadzone, p.limits):
                value = _finite(sum(a * b for a, b in zip(row, feed)))
                # Signed breakaway bias tapers to zero at the axis limit.
                if value and abs(value) < limit:
                    value += math.copysign(dz * (1 - abs(value) / limit), value)
                adjusted.append(value)
            if self._heartbeat is not None and now - self._heartbeat >= p.host_timeout_s:
                self._reset()
            self._target = _limit(adjusted, p.limits)
            self._heartbeat = now
        except ValueError:
            self._reset()
            raise

    def command_direction(self, action, speed, *, now=None):
        """Magnitude in m/s (diagonals included) or rad/s. 'stop' brakes normally."""
        try:
            speed = _finite(speed)
            if action not in DIRECTIONS or speed < 0:
                raise ValueError("unknown direction or negative speed")
            x, y, w = DIRECTIONS[action]
            magnitude = speed / max(1.0, math.hypot(x, y))
            self.set_command(x * magnitude, y * magnitude, w * speed,
                             now=time.monotonic() if now is None else now)
        except ValueError:
            self._reset()
            raise

    def step(self, now) -> dict[str, float]:
        try:
            now = self._check_time(now)
        except ValueError:
            self._reset()
            raise
        p = self.profile
        if self._estop or self._heartbeat is None or now - self._heartbeat >= p.host_timeout_s:
            self._reset()
        elif now != self._last_step:
            dt = self.dt if self._last_step is None else min(self.dt, now - self._last_step)
            next_v = tuple(_ramp(v, t, a, d, dt) for v, t, a, d in
                           zip(self._output, self._target, self._accel, self._decel))
            x, y, w = next_v
            if math.hypot(x / p.max_vx, y / p.max_vy) > 1.0 + 1e-14:
                # During a turn, independent ramps can leave the ellipse. Interpolate
                # along the chord so the correction cannot exceed braking limits.
                old, goal = self._output[:2], self._target[:2]
                fraction = min((n - v) / (t - v) for v, t, n in zip(old, goal, next_v)
                               if t != v)
                x, y = (v + fraction * (t - v) for v, t in zip(old, goal))
            self._output = (x, y, w)
        self._last_step = now
        return dict(zip(AXES, self._output))


# Synthetic, deterministic plant parameters, never fitted to a vehicle.
_GAIN = (0.98, 0.88, 0.97)
_TAU_S = (0.08, 0.14, 0.09)
_SLIP_REFERENCE = (1.0, 1.0, 2.0)


def _simulate(profile, action, speed):
    """2 s step, or 2 s diagonal run-up followed by 2 s of latched E-stop."""
    control = OmniResponseController(profile, simulation_only=True)
    dt = control.dt
    ticks = round(2 / dt)
    alpha = tuple(-math.expm1(-dt / tau) for tau in _TAU_S)
    measured = ZERO
    samples = []
    peak = 0.0
    stop = action == "estop"
    latency = None
    for i in range(-ticks if stop else 0, ticks):
        now = (i + ticks) * dt
        if not stop or i < 0:
            control.command_direction("diag_fl" if stop else action, speed, now=now)
        if stop and i == 0:
            immediate = control.trigger_estop()
        command = control.step(now)
        if stop and i >= 0 and latency is None and not any(command.values()):
            if i > 0 or not any(immediate.values()):
                latency = round(i * dt, 6)
        u = tuple(command[k] for k in AXES)
        # Dimensionless command/tracking discrepancy just before integration.
        if i >= 0:
            slip = math.hypot(*((c - v) / ref for c, v, ref in
                                zip(u, measured, _SLIP_REFERENCE)))
            peak = max(peak, slip)
        measured = tuple(v + a * (g * c - v) for v, a, g, c in
                         zip(measured, alpha, _GAIN, u))
        if i == -1:
            before_stop = math.hypot(*measured)
        if i >= 0:
            samples.append(math.hypot(*measured))

    # Runs are pure translation or pure yaw, so these norms never mix SI units.
    steady = 0.0 if stop else math.hypot(*(g * c for g, c in zip(_GAIN, u)))
    tolerance = 0.05 * (before_stop if stop else steady)
    last_out = max((i for i, v in enumerate(samples) if abs(v - steady) > tolerance),
                   default=-1)
    settling = round((last_out + 2) * dt, 6) if last_out + 1 < ticks else None
    row = {"input_speed": round(speed, 6), "steady_speed": round(steady, 6),
           "settling_time_s": settling, "peak_slip_index": round(peak, 6)}
    if stop:
        row["estop_zero_latency_s"] = latency
    else:
        def crossing(ratio):
            return next((i + 1) * dt for i, v in enumerate(samples) if v >= ratio * steady)

        row["t90_s"] = round(crossing(0.9), 6)
        row["rise_time_10_90_s"] = round(crossing(0.9) - crossing(0.1), 6)
    return row


def run_omni_benchmark() -> dict:
    """One noise-free simulation per case. Compare common steps separately from limits."""
    report = {
        "mode": "SIMULATION_ONLY",
        "warning": FAST_WARNING,
        "model": {"axes": AXES, "gain": _GAIN, "tau_s": _TAU_S,
                  "slip_reference": _SLIP_REFERENCE, "cmd_hz": 50.0,
                  "step_duration_s": 2.0, "runs_per_case": 1},
        "metrics": {
            "speed": "m/s XY norm or rad/s for pure yaw",
            "rise_time_10_90_s": "10% to 90% of simulated steady speed",
            "settling_time_s": "within 5% through end, relative to pre-stop speed for estop",
            "lateral_lag_vs_forward_s": "strafe t90 minus forward t90",
            "estop_zero_latency_s": "command only, simulated time after 2 s diagonal run-up",
            "peak_slip_index": "max norm((command - plant speed) / slip_reference), synthetic",
        },
        "common_step": {},
        "profile_limits": {},
    }
    for name, p in PRESETS.items():
        for group in ("common_step", "profile_limits"):
            x, y, w = PRESETS["safe_bringup"].limits if group == "common_step" else p.limits
            diagonal = math.sqrt(2) / math.hypot(1 / x, 1 / y)
            speeds = {"forward": x, "strafe_left": y, "turn_left": w,
                      "diag_fl": diagonal, "estop": diagonal}
            cases = {action: _simulate(p, action, speed) for action, speed in speeds.items()}
            cases["lateral_lag_vs_forward_s"] = round(
                cases["strafe_left"]["t90_s"] - cases["forward"]["t90_s"], 6)
            report[group][name] = cases
    return report


def main():
    parser = argparse.ArgumentParser(description="SCOUT MINI Omni — SIMULATION_ONLY")
    parser.add_argument("--benchmark", action="store_true", required=True)
    parser.parse_args()
    print(json.dumps(run_omni_benchmark(), ensure_ascii=False, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
