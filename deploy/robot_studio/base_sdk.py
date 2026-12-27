"""SCOUT MINI preview, driven exclusively by the hub's simulation clock.

Each slot owns its controller and pose. Live 0x211 samples are display data
only. Even a connected, CAN-ready slot has no transport or execution path.
"""

from __future__ import annotations

from collections import deque
import math

from deploy.agilex_tuning.scout_omni_controller import (
    AXES, DIRECTIONS, PRESETS as OMNI_PRESETS, ZERO, OmniResponseController,
)


BASE_DRIVE_MODES = (
    "omni_direct", "crab_walk", "pivot_turn", "ackermann_sim",
    "orbit_target", "figure8_demo", "square_patrol",
)
_AUTOMATIC = ("orbit_target", "figure8_demo", "square_patrol")
_MECANUM_ONLY = ("crab_walk", "orbit_target")
WHEELBASE_M = 0.32  # Virtual steering geometry, not a measured chassis dimension.
_FAULT_NAMES = (
    "低压故障", "低压警告", "遥控信号丢失保护", "驱动器1通信故障",
    "驱动器2通信故障", "驱动器3通信故障", "驱动器4通信故障",
)


def _number(value):
    if type(value) not in (float, int):
        raise ValueError("参数须为有限数值")
    try:
        value = float(value)
    except OverflowError as exc:
        raise ValueError("数值超出范围") from exc
    if not math.isfinite(value):
        raise ValueError("参数须为有限数值")
    return value


def _pulse(distance, speed, acceleration, dt):
    """Raised-cosine ramps with exact discrete integral, including short legs."""
    ramp = math.ceil(math.pi * speed / (2 * acceleration * dt))
    area = max(ramp, math.ceil(distance / (speed * dt)))
    peak = distance / (area * dt)
    for i in range(area + ramp):
        phase = min(i + 0.5, area + ramp - i - 0.5, ramp) / ramp
        yield peak * (1 - math.cos(math.pi * phase)) / 2
    yield 0.0  # Reach rest before changing curvature or beginning a pivot.


class _PreviewController(OmniResponseController):
    """Keep coupled axes on the same ramp without exceeding either slew limit.

    The upstream controller stores the limited target and ramp history as
    tuples. Keep access to those internal fields confined to this adapter.
    """

    @property
    def target(self):
        return dict(zip(AXES, self._target))

    def step(self, now, *, coupled=False):
        if not coupled:
            return super().step(now)
        previous = self._output
        # Brake both axes before reversing, even if the steer angle also flips.
        reversing = previous[0] * self._target[0] < 0
        requested = self._target
        if reversing:
            self._target = ZERO
        super().step(now)
        goal = self._target
        if reversing and self._heartbeat is not None:
            self._target = requested
        if self._output != goal:
            fraction = min((v - a) / (b - a)
                           for a, b, v in zip(previous, goal, self._output) if a != b)
            self._output = tuple(a + fraction * (b - a) for a, b in zip(previous, goal))
        return dict(zip(AXES, self._output))


class ScoutBaseSDK:
    """Single-threaded preview. Mutators return detached JSON snapshots."""

    def __init__(self, base_id: str, *, serial: str | None = None,
                 simulated: bool = True, wheels: str = "standard",
                 preset: str = "safe_bringup"):
        self.base_id = base_id
        self.serial = serial
        self.simulated = simulated
        self.connected = simulated
        self.can_ready = False
        self.fault_code = 0
        self.fault_bits = []
        self.battery_voltage_v = None
        self.estop_active = False
        self.drive_mode = "omni_direct"
        self.orbit_params = dict(radius_m=0.8, speed_mps=0.25, direction=1, angle_rad=0.0)
        self._trail = deque(maxlen=120)
        self._x = self._y = self._yaw = 0.0
        self._now_ns = 0
        self.wheels = self._check_wheels(wheels)
        self.set_preset(preset)

    @staticmethod
    def _check_wheels(wheels):
        if wheels not in ("standard", "mecanum"):
            raise ValueError("轮型须为 standard 或 mecanum")
        return wheels

    def _halt(self, message):
        """Drop queued motion and controller history across safety boundaries."""
        if self.drive_mode in _AUTOMATIC:
            self.drive_mode = "omni_direct"
        self._macro = None
        self._controller = _PreviewController(self.preset, simulation_only=True)
        if self.estop_active:
            self._controller.trigger_estop()
        self._period_ns = round(self._controller.dt * 1e9)
        self._next_ns = self._now_ns + self._period_ns
        self._deadline_ns = None
        self._cmd = dict(zip(AXES, ZERO))
        self.last_message = message

    def get_state(self) -> dict:
        return dict(
            base_id=self.base_id, model="SCOUT MINI", serial=self.serial,
            simulated=self.simulated, connected=self.connected, wheels=self.wheels,
            preset=self.preset, drive_mode=self.drive_mode, can_ready=self.can_ready,
            fault_code=self.fault_code, fault_bits=self.fault_bits.copy(),
            battery_voltage_v=self.battery_voltage_v, estop_active=self.estop_active,
            cmd_vel=self._cmd.copy(), target_vel=self._controller.target,
            pose=dict(x=self._x, y=self._y, yaw=self._yaw),
            orbit_params=self.orbit_params.copy(),
            macro_name=self.drive_mode if self._macro is not None else None,
            macro_running=self._macro is not None, last_message=self.last_message,
            trail=[list(point) for point in self._trail],
        )

    def set_wheels(self, wheels: str) -> dict:
        if self._check_wheels(wheels) != self.wheels:
            self.wheels = wheels
            self._halt(f"预览轮型已切换为 {wheels}，速度已清零")
            if wheels == "standard" and self.drive_mode == "crab_walk":
                self.drive_mode = "omni_direct"
        return self.get_state()

    def set_preset(self, preset: str, *, unlock_fast: bool = False) -> dict:
        if not isinstance(preset, str) or preset not in OMNI_PRESETS:
            raise ValueError("未知底盘速度预设")
        if preset == "fast_demo" and unlock_fast is not True:
            raise ValueError("fast_demo 需显式解锁 unlock_fast=True，仅供预览")
        self.preset = preset
        self._halt(f"预览速度预设 {preset}")
        return self.get_state()

    def set_drive_mode(self, mode: str, *, radius_m: float = 0.8,
                       speed_mps: float = 0.25, direction: int = 1) -> dict:
        if mode not in BASE_DRIVE_MODES:
            raise ValueError("未知底盘驾驶模式")
        if self.wheels == "standard" and mode in _MECANUM_ONLY:
            raise ValueError(f"普通轮不支持 {mode}，请先换装麦轮 (mecanum)")
        if self.estop_active and mode in _AUTOMATIC:
            raise ValueError("急停中，无法启动自动预览")
        if mode in _AUTOMATIC:
            radius_m, speed_mps = _number(radius_m), _number(speed_mps)
            if (radius_m <= 0 or speed_mps <= 0
                    or type(direction) is not int or direction not in (-1, 1)):
                raise ValueError("半径、速度须为正，方向须为 1 或 -1")
            # Reject unrepresentable durations before replacing a running macro.
            p = self._controller.profile
            step = min(speed_mps, p.max_vx, radius_m * p.max_wz) * self._controller.dt
            if step == 0 or not math.isfinite(math.tau * radius_m / step):
                raise ValueError("轨迹参数超出数值范围")
            self.orbit_params = dict(radius_m=radius_m, speed_mps=speed_mps,
                                     direction=direction, angle_rad=0.0)
        self._halt(f"预览模式 {mode}")
        self.drive_mode = mode
        if mode in _AUTOMATIC:
            self._macro = self._trajectory(radius_m, speed_mps, direction)
            self._controller.set_command(*next(self._macro), now=self._now_ns / 1e9)
        return self.get_state()

    def _trajectory(self, radius, speed, direction):
        p = self._controller.profile
        dt = self._controller.dt
        if self.drive_mode == "orbit_target":
            lateral = direction * min(speed, p.max_vy, radius * p.max_wz)
            while True:
                yield 0.0, lateral, -lateral / radius

        speed = min(speed, p.max_vx)
        accel = min(p.max_accel_x, p.max_decel_x)
        angular_accel = min(p.max_accel_wz, p.max_decel_wz)
        if self.drive_mode == "figure8_demo":
            # Two tangent circles, reversing curvature at rest at the crossing.
            speed = min(speed, radius * p.max_wz)
            accel = min(accel, radius * angular_accel)
            while True:
                for v in _pulse(math.tau * radius, speed, accel, dt):
                    yield v, 0.0, direction * v / radius
                direction = -direction
        # For a square, radius specifies the side length. Pivot at each corner.
        while True:
            for v in _pulse(radius, speed, accel, dt):
                yield v, 0.0, 0.0
            for w in _pulse(math.pi / 2, p.max_wz, angular_accel, dt):
                yield 0.0, 0.0, direction * w

    def command_vel(self, vx: float, vy: float, wz: float, *,
                    steer_rad: float = 0.0, execute: bool = False) -> dict:
        if execute is not False:
            raise PermissionError("底盘仅支持离线预览，禁止实车执行")
        vx, vy, wz, steer_rad = map(_number, (vx, vy, wz, steer_rad))
        if self.estop_active:
            raise ValueError("急停中，无法接受速度指令")
        if self.wheels == "standard" and vy:
            raise ValueError("普通轮禁止横移 vy，请先换装麦轮 (mecanum)")
        if self._macro is not None:
            if not (vx or vy or wz):
                return self.stop_macro()
            raise ValueError("请先停止自动预览再手动控制")
        if self.drive_mode == "crab_walk":
            wz = 0.0
        elif self.drive_mode == "pivot_turn":
            vx = vy = 0.0
        elif self.drive_mode == "ackermann_sim":
            if abs(steer_rad) >= math.pi / 2:
                raise ValueError("模拟转向角绝对值须小于 π/2")
            curvature = math.tan(steer_rad) / WHEELBASE_M
            p = self._controller.profile
            limit = min(p.max_vx, p.max_wz / abs(curvature)) if curvature else p.max_vx
            vx = max(-limit, min(limit, vx))
            vy, wz = 0.0, vx * curvature
        self._controller.set_command(vx, vy, wz, now=self._now_ns / 1e9)
        self._deadline_ns = self._now_ns + round(self._controller.profile.host_timeout_s * 1e9)
        self.last_message = "速度预览"
        return self.get_state()

    def command_direction(self, action: str, speed: float | None = None, *,
                          execute: bool = False) -> dict:
        if not isinstance(action, str) or action not in DIRECTIONS:
            raise ValueError("未知底盘方向")
        x, y, w = DIRECTIONS[action]
        if speed is None:
            speed = 0.3 if w else 0.1
        speed = _number(speed)
        if speed < 0:
            raise ValueError("速度大小不能为负")
        linear = speed / max(1.0, math.hypot(x, y))
        return self.command_vel(x * linear, y * linear, w * speed, execute=execute)

    def update_live_status(self, status: dict) -> None:
        """Accept both decoded 0x211 error_code and the hub's fault_code."""
        code = status.get("fault_code", status.get("error_code", self.fault_code))
        if type(code) is not int or not 0 <= code <= 0xffff:
            raise ValueError("故障码须为 16 位无符号整数")
        bits = status.get("fault_bits")
        if bits is None:
            bits = [_FAULT_NAMES[i] if i < len(_FAULT_NAMES) else f"bit_{i}"
                    for i in range(16) if code & (1 << i)]
        if not isinstance(bits, (tuple, list)) or not all(isinstance(b, str) for b in bits):
            raise ValueError("fault_bits 须为故障名称列表")
        if "battery_voltage_v" in status:
            self.battery_voltage_v = _number(status["battery_voltage_v"])
        self.fault_code, self.fault_bits = code, list(bits)
        self.connected = status.get("connected", True) is True
        ready = status.get("can_ready")
        if "vehicle_state" in status or "control_mode" in status:
            ready = (ready is None or ready is True) and (
                type(status.get("vehicle_state")) is int and status["vehicle_state"] == 0
                and type(status.get("control_mode")) is int and status["control_mode"] == 1
            )
        self.can_ready = self.connected and ready is True and not code and not bits

    def stop_macro(self) -> dict:
        self._halt("底盘预览已停止")
        return self.get_state()

    def reset_pose(self) -> dict:
        self._x = self._y = self._yaw = 0.0
        self.orbit_params["angle_rad"] = 0.0
        self._trail.clear()
        return self.get_state()

    def estop(self) -> dict:
        self.estop_active = True
        self._halt("预览急停，速度已清零")
        return self.get_state()

    def clear_estop(self) -> dict:
        if self.estop_active:
            self.estop_active = False
            self._controller.clear_estop()
            self.last_message = "预览急停已解除，等待新指令"
        return self.get_state()

    def _integrate(self):
        vx, vy, wz = (self._cmd[k] for k in AXES)
        dt = self._controller.dt
        if self.drive_mode == "orbit_target":
            self.orbit_params["angle_rad"] += wz * dt
        # Exact body-twist integral over one constant-velocity tick.
        half = wz * dt / 2
        heading = self._yaw + half
        scale = dt * math.sin(half) / half if half else dt
        c, s = math.cos(heading), math.sin(heading)
        self._x += scale * (vx * c - vy * s)
        self._y += scale * (vx * s + vy * c)
        self._yaw = math.remainder(self._yaw + 2 * half, math.tau)

    def step_sim(self, dt: float = 0.05) -> None:
        dt = _number(dt)
        if dt < 0 or not math.isfinite(dt * 1e9):
            raise ValueError("仿真步长超出范围")
        end_ns = self._now_ns + round(dt * 1e9)
        start = self._x, self._y
        # Avoid iterating through idle ticks after an expired heartbeat.
        if self._macro is None and self._deadline_ns is None:
            self._now_ns = end_ns
            self._next_ns = end_ns + self._period_ns
            return
        last_tick = min(end_ns, self._deadline_ns - 1) if self._deadline_ns else end_ns
        while self._next_ns <= last_tick:
            self._now_ns = self._next_ns
            self._next_ns += self._period_ns
            now = self._now_ns / 1e9
            coupled = self.drive_mode in ("ackermann_sim", "orbit_target")
            self._cmd = self._controller.step(now, coupled=coupled)
            self._integrate()
            if self._macro is not None:
                self._controller.set_command(*next(self._macro), now=now)
        self._now_ns = end_ns
        # 250 ms can fall between 20 ms ticks. Never expose a stale command.
        if self._deadline_ns is not None and end_ns >= self._deadline_ns:
            self._halt("速度指令心跳超时，已清零")
        if (self._x, self._y) != start:
            self._trail.append((self._x, self._y))
