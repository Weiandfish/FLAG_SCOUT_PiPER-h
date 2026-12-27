"""Device-independent teleoperation. A rejected sample returns None (release/hold)."""
from __future__ import annotations

from dataclasses import asdict, dataclass, field
import time

from .kinematics import _clip, _finite, _vector

SOURCES = ("none", "master_arm", "spacemouse", "gamepad", "keyboard", "web_joystick", "vr")


@dataclass
class TeleopConfig:
    enabled: bool = False
    source: str = "none"
    scale_pos: float = 1.0
    scale_rot: float = 1.0
    deadzone: float = 0.05
    lpf_alpha: float = 0.35
    require_deadman: bool = True
    max_step_deg: float = 3.0
    max_step_mm: float = 10.0

    def __post_init__(self):
        self.validate()

    def validate(self):
        if (type(self.enabled) is not bool or type(self.require_deadman) is not bool
                or self.source not in SOURCES or not 0 < _finite(self.lpf_alpha) <= 1
                or min(map(_finite, (self.scale_pos, self.scale_rot, self.deadzone))) < 0
                or min(map(_finite, (self.max_step_deg, self.max_step_mm))) <= 0):
            raise ValueError("invalid teleop configuration")


@dataclass
class TeleopSample:
    ts: float = field(default_factory=time.monotonic)
    deadman: bool = False
    delta_xyz_mm: list[float] = field(default_factory=lambda: [0.] * 3)
    delta_rpy_deg: list[float] = field(default_factory=lambda: [0.] * 3)
    delta_joints_deg: list[float] = field(default_factory=lambda: [0.] * 6)
    gripper_mm: float | None = None
    source: str = "none"


class TeleopInputAdapter:
    """Pass the previous filtered output (including None) as prev_sample."""

    def __init__(self, config: TeleopConfig | None = None):
        self.config = config or TeleopConfig()
        self._last_ts = None
        self._active = False

    def read_sample(self) -> TeleopSample | None:
        raise NotImplementedError

    def status_dict(self) -> dict:
        return dict(asdict(self.config), active=self._active, last_ts=self._last_ts)

    def filter_sample(self, sample: TeleopSample | None,
                      prev_sample: TeleopSample | None = None) -> TeleopSample | None:
        cfg = self.config
        self._active = False
        cfg.validate()
        if (not cfg.enabled or cfg.source == "none" or sample is None or sample.source != cfg.source
                or type(sample.deadman) is not bool or (cfg.require_deadman and not sample.deadman)):
            return None
        prev = prev_sample
        if prev and (prev.source != sample.source or (cfg.require_deadman and prev.deadman is not True)):
            prev = None

        def filtered(name, n, scale, cap):
            raw = _vector(getattr(sample, name), n)
            old = _vector(getattr(prev, name), n) if prev else [0.] * n
            result = []
            for x, y in zip(raw, old):
                # Neutral input stops immediately, even after a large prior sample.
                value = 0. if abs(x) <= cfg.deadzone else (
                    cfg.lpf_alpha * _finite(scale*x) + (1-cfg.lpf_alpha)*y)
                result.append(_clip(_finite(value), -cap, cap))
            return result

        try:
            grip = sample.gripper_mm
            if grip is not None:
                grip = _clip(_finite(grip), 0., 100.)
                # Absolute width. A first sample has no previous width reference.
                if prev and prev.gripper_mm is not None:
                    old = _clip(_finite(prev.gripper_mm), 0., 100.)
                    grip = old + _clip((grip-old)*cfg.lpf_alpha, -cfg.max_step_mm, cfg.max_step_mm)
            result = TeleopSample(
                ts=_finite(sample.ts), deadman=sample.deadman, source=cfg.source, gripper_mm=grip,
                delta_xyz_mm=filtered("delta_xyz_mm", 3, cfg.scale_pos, cfg.max_step_mm),
                delta_rpy_deg=filtered("delta_rpy_deg", 3, cfg.scale_rot, cfg.max_step_deg),
                delta_joints_deg=filtered("delta_joints_deg", 6, cfg.scale_rot, cfg.max_step_deg))
        except (ValueError, OverflowError):
            return None
        self._active = True
        self._last_ts = result.ts
        return result


class NullTeleopAdapter(TeleopInputAdapter):
    def read_sample(self) -> None:
        return None
