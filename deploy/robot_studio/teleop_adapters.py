"""Offline, single-consumer teleop inputs. No device discovery or transport.

Call update(...) with a fresh snapshot each control tick, then read_sample()
once. None means hold, including on release or a missed update. All four
sources require a positive deadman even if the generic gate is optional.
The adapter owns its config copy and starts disabled unless explicitly enabled.
"""
from __future__ import annotations

from collections.abc import Mapping
from dataclasses import replace
import struct

from .kinematics import PIPER_H_LIMITS_DEG, _clip, _decode_pairs, _finite, _vector
from .teleop import NullTeleopAdapter, TeleopConfig, TeleopInputAdapter, TeleopSample


def _width(value):
    value = _finite(value)
    if not 0 <= value <= 100:
        raise ValueError("gripper width outside 0..100 mm")
    return value


class _SnapshotAdapter(TeleopInputAdapter):
    source: str

    def __init__(self, config: TeleopConfig | None = None):
        config = config or TeleopConfig()
        if config.source not in ("none", self.source):
            raise ValueError(f"expected source {self.source}")
        super().__init__(replace(config, source=self.source))
        self._pending: TeleopSample | None = None
        self._previous: TeleopSample | None = None
        self._grip_reference = None

    def _release(self):
        self._pending = self._previous = None
        self._grip_reference = None
        self._active = False

    def _stage(self, *, grip_reference=None, **fields):
        if not self.config.enabled or self.config.source != self.source:
            self._release()
            return
        self._grip_reference = grip_reference
        self._pending = TeleopSample(source=self.source, deadman=True, **fields)

    def _filter(self, raw):
        prev = self._previous
        if self._grip_reference is not None:
            # Absolute widths must also respect max_step_mm on the first tick.
            prev = replace(prev or TeleopSample(source=self.source, deadman=True),
                           gripper_mm=self._grip_reference)
        return self.filter_sample(raw, prev)

    def read_sample(self) -> TeleopSample | None:
        raw, self._pending = self._pending, None
        result = self._filter(raw) if raw is not None else None
        if result is None:
            self._release()
        else:
            self._previous = result
            if result.gripper_mm is not None:
                self._grip_reference = result.gripper_mm
        return result


class KeyboardTeleopAdapter(_SnapshotAdapter):
    """Positive/negative keys: W/S D/A E/Q for XYZ, U/O I/K J/L for RPY.

    ]/[ opens/closes from the supplied current width or last commanded width.
    Without a width reference after release, grip keys leave the gripper alone.
    """

    source = "keyboard"

    def __init__(self, config=None, *, deadman_key: str = "Shift"):
        super().__init__(config)
        if not isinstance(deadman_key, str) or not deadman_key:
            raise ValueError("expected a deadman key")
        self.deadman_key = deadman_key.casefold()

    def update(self, keys: set[str], *, gripper_mm: float | None = None) -> None:
        if (not isinstance(keys, (set, frozenset, tuple, list))
                or not all(isinstance(key, str) for key in keys)):
            return self._release()
        held = {key.casefold() for key in keys}
        if self.deadman_key not in held:
            return self._release()

        def axis(pair):
            return (pair[0] in held) - (pair[1] in held)

        try:
            width = _width(gripper_mm) if gripper_mm is not None else self._grip_reference
        except ValueError:
            return self._release()
        cfg = self.config
        change = axis("][")
        target = None if width is None or not change else width + change * cfg.max_step_mm
        self._stage(delta_xyz_mm=[axis(p) * cfg.max_step_mm for p in ("ws", "da", "eq")],
                    delta_rpy_deg=[axis(p) * cfg.max_step_deg for p in ("uo", "ik", "jl")],
                    gripper_mm=target, grip_reference=width)


def _axis(data, key, low=-1.):
    value = _finite(data.get(key, 0.))
    if not low <= value <= 1:
        raise ValueError(f"invalid normalized axis {key}")
    return value


class GamepadTeleopAdapter(_SnapshotAdapter):
    """LB holds control. Left stick XY, RT-LT Z, right stick pitch/yaw.

    Sticks use [-1, 1] with Y down. Triggers use [0, 1]. The response
    exponent applies after removing and rescaling the normalized deadzone.
    """

    source = "gamepad"

    def __init__(self, config=None, *, curve: float = 2.):
        super().__init__(config)
        self.curve = _finite(curve)
        if self.curve <= 0:
            raise ValueError("curve must be positive")

    def update(self, axes: Mapping[str, float]) -> None:
        if not isinstance(axes, Mapping):
            return self._release()
        lb = axes.get("lb")
        if lb is not True and not (type(lb) in (int, float) and lb == 1):
            return self._release()
        cfg = self.config

        def shape(value):
            if abs(value) <= cfg.deadzone:
                return 0.
            magnitude = ((abs(value) - cfg.deadzone) / (1 - cfg.deadzone)) ** self.curve
            return magnitude if value > 0 else -magnitude

        try:
            x, y, rx, ry = (shape(_axis(axes, key)) for key in ("lx", "ly", "rx", "ry"))
            z = shape(_axis(axes, "rt", 0.) - _axis(axes, "lt", 0.))
        except ValueError:
            return self._release()
        self._stage(delta_xyz_mm=[v * cfg.max_step_mm for v in (x, -y, z)],
                    delta_rpy_deg=[v * cfg.max_step_deg for v in (0., -ry, rx)])


class WebJoystickTeleopAdapter(_SnapshotAdapter):
    """Browser snapshot: deadman (bool), left/right {x,y} or lx/ly/rx/ry,
    z and roll sliders (all axes normalized, Y down), optional gripper_mm.
    """

    source = "web_joystick"

    def update(self, controls: Mapping) -> None:
        if not isinstance(controls, Mapping) or controls.get("deadman") is not True:
            return self._release()

        def stick(name):
            if name not in controls:
                return _axis(controls, name[0] + "x"), _axis(controls, name[0] + "y")
            data = controls[name]
            if not isinstance(data, Mapping):
                raise ValueError("expected joystick coordinates")
            return _axis(data, "x"), _axis(data, "y")

        try:
            x, y = stick("left")
            rx, ry = stick("right")
            z, roll = _axis(controls, "z"), _axis(controls, "roll")
            grip = _width(controls["gripper_mm"]) if "gripper_mm" in controls else None
        except ValueError:
            return self._release()
        cfg = self.config

        def scale(values, step):
            return [0. if abs(v) <= cfg.deadzone else v * step for v in values]

        self._stage(delta_xyz_mm=scale((x, -y, z), cfg.max_step_mm),
                    delta_rpy_deg=scale((roll, -ry, rx), cfg.max_step_deg),
                    gripper_mm=grip)


def _checked_joints(values):
    joints = _vector(values, 6)
    if any(not lo <= q <= hi for q, (lo, hi) in zip(joints, PIPER_H_LIMITS_DEG)):
        raise ValueError("joint outside PiPER-H limits")
    return joints


class MasterSlaveCanTeleopAdapter(_SnapshotAdapter):
    """Consume one complete PiPER feedback cycle and measured slave pose.

    First aligned read latches both poses with zero motion. joint_scale maps
    subsequent master displacements about that origin. TeleopConfig.scale_rot
    controls the correction gain. Supply slave_gripper_mm to follow the grip.
    Snapshot freshness and synchronization are the caller's responsibility.
    """

    source = "master_arm"

    def __init__(self, config=None, *, max_align_err_deg: float = 5., joint_scale: float = 1.):
        super().__init__(config)
        self.max_align_err_deg = _finite(max_align_err_deg)
        self.joint_scale = _finite(joint_scale)
        if self.max_align_err_deg < 0 or self.joint_scale < 0:
            raise ValueError("negative alignment tolerance or joint scale")
        self._origin = None

    def _release(self):
        super()._release()
        self._origin = None

    def update(self, frames: Mapping[int, bytes], *, slave_joints_deg: list[float] | tuple[float, ...],
               deadman: bool = False, slave_gripper_mm: float | None = None) -> None:
        if (deadman is not True or not isinstance(frames, Mapping)
                or any(type(i) is not int or not 0 <= i <= 0x7FF for i in frames)):
            return self._release()
        grip = frames.get(0x2A8)
        if not isinstance(grip, (bytes, bytearray)) or len(grip) != 8 or grip[6] & 0x3F:
            return self._release()
        try:
            master = _checked_joints(_decode_pairs(frames, 0x2A5))
            slave = _checked_joints(slave_joints_deg)
            width = _width(struct.unpack_from(">i", grip)[0] / 1000)
            reference = _width(slave_gripper_mm) if slave_gripper_mm is not None else None
        except ValueError:
            return self._release()

        if self._origin is None:
            if max(abs(m - s) for m, s in zip(master, slave)) > self.max_align_err_deg:
                return self._release()
            self._candidate = master, slave
            self._stage(gripper_mm=reference)
            return

        master0, slave0 = self._origin
        errors = []
        try:
            for m, m0, s, s0, bounds in zip(master, master0, slave, slave0, PIPER_H_LIMITS_DEG):
                target = _finite(s0 + (m - m0) * self.joint_scale)
                errors.append(_clip(target, *bounds) - s)
        except ValueError:
            return self._release()
        self._stage(delta_joints_deg=errors, grip_reference=reference,
                    gripper_mm=width if reference is not None else None)

    def _filter(self, raw):
        result = super()._filter(raw)
        if result is not None:
            if self._origin is None:
                self._origin = self._candidate
            # Momentum from the LPF must never cross a target or a joint stop.
            result.delta_joints_deg = [
                _clip(step, min(0., error), max(0., error))
                for step, error in zip(result.delta_joints_deg, raw.delta_joints_deg)
            ]
        return result


def create_teleop_adapter(source: str, config: TeleopConfig | None = None) -> TeleopInputAdapter:
    """Use TeleopConfig source names. Refuse unsupported sources explicitly."""
    if source == "none":
        return NullTeleopAdapter(replace(config, source="none") if config else None)
    adapters = {cls.source: cls for cls in (KeyboardTeleopAdapter, GamepadTeleopAdapter,
                                           WebJoystickTeleopAdapter, MasterSlaveCanTeleopAdapter)}
    if source not in adapters:
        raise ValueError(f"unsupported teleop source: {source!r}")
    return adapters[source](config)
