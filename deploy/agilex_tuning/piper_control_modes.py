"""PiPER offline control math and symbolic V3 previews. No SDK or transport.

SI units, J1..J6. Gains and limits are simulation choices, not arm ratings.
Protocol reference: agilexrobotics/piper_sdk, assets/V3/INTERFACE_V3.MD.
实车使能前需对本机 S-V1.9-1 安装 piper_sdk >= 0.7.0a1 实核。
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math
from typing import Callable, NamedTuple, Sequence


class ControlMode(str, Enum):
    STANDBY = "standby"
    POSITION_J = "position_j"
    POSITION_P = "position_p"
    POSITION_L = "position_l"
    MIT_HYBRID = "mit_hybrid"
    TORQUE_WITH_DAMPING = "torque_with_damping"
    IMPEDANCE_EXTERNAL = "impedance_external"
    GRIPPER_POS_FORCE = "gripper_pos_force"


@dataclass(frozen=True)
class FirmwareProfile:
    version: str = "S-V1.9-1"
    sdk_interface: str = "C_PiperInterface_V3"
    mit_encoding: str = "12bit_no_crc_verify_on_rig"
    feedback_hz: float = 200.0
    recommended_cmd_hz: float = 100.0
    # V1.8-8+ candidate, never fall back to legacy 0x04. 需对照本机 SDK 实核。
    move_mode_mit: int = 0x06

    def check_preview(self) -> None:
        # Intentionally only model the requested snapshot, even for dry runs.
        if self != FirmwareProfile():
            raise ValueError("Unsupported firmware/SDK profile, refuse V3 preview")


Vector = tuple[float, ...]
ZERO = (0.0,) * 6


def _number(value: float) -> float:
    if type(value) not in (int, float):
        raise ValueError("expected a finite number")
    try:
        value = float(value)
    except OverflowError as exc:
        raise ValueError("number outside floating-point range") from exc
    if not math.isfinite(value):
        raise ValueError("expected a finite number")
    return value


def _six(values: Sequence[float]) -> Vector:
    result = tuple(_number(v) for v in values)
    if len(result) != 6:
        raise ValueError("expected six joint values, J1..J6")
    return result


def _clip(value: float, bound: float) -> float:
    return max(-bound, min(bound, _number(value)))


@dataclass(frozen=True)
class JointGainProfile:
    name: str
    kp: Vector
    kd: Vector
    mode: ControlMode = ControlMode.MIT_HYBRID

    def __post_init__(self):
        object.__setattr__(self, "kp", _six(self.kp))
        object.__setattr__(self, "kd", _six(self.kd))
        if not all(0 <= p <= 500 for p in self.kp) or not all(0 < d <= 5 for d in self.kd):
            raise ValueError("require Kp in [0,500] and positive Kd <= 5")
        if self.mode not in (ControlMode.MIT_HYBRID, ControlMode.TORQUE_WITH_DAMPING,
                             ControlMode.IMPEDANCE_EXTERNAL):
            raise ValueError("not an MIT inner loop")
        if self.mode != ControlMode.MIT_HYBRID or self.name == "compliant_torque":
            if any(self.kp):
                raise ValueError("torque/impedance inner loop requires Kp=0")

    @classmethod
    def safe_bringup(cls):
        return cls("safe_bringup", (6, 6, 5, 3, 3, 2), (0.8, 0.8, 0.7, 0.6, 0.6, 0.5))

    @classmethod
    def precision_position(cls):
        return cls("precision_position", (24, 24, 20, 12, 12, 8),
                   (1.35, 1.35, 1.2, 0.9, 0.9, 0.8))

    @classmethod
    def compliant_torque(cls):
        return cls("compliant_torque", ZERO, (0.7, 0.8, 0.7, 0.6, 0.6, 0.5),
                   ControlMode.TORQUE_WITH_DAMPING)


@dataclass(frozen=True)
class CommandLimits:
    """Local conservative ceilings. Encoding bounds are not joint travel limits."""

    max_step_rad: float = 0.02
    max_velocity_rad_s: float = 1.0
    max_torque_nm: float = 0.5

    def __post_init__(self):
        if not (0 < _number(self.max_step_rad) <= 12.5
                and 0 < _number(self.max_velocity_rad_s) <= 45
                and 0 < _number(self.max_torque_nm) <= 0.5):
            raise ValueError("invalid offline limits or unverified torque increase")


class MITCommand(NamedTuple):
    q_des: Vector
    dq_des: Vector
    kp: Vector
    kd: Vector
    tau_ff: Vector
    tau_est: Vector


def compute_mit_command(q_des, dq_des, q_cur, dq_cur, tau_ff,
                        profile: JointGainProfile, limits: CommandLimits = CommandLimits(),
                        *, previous_q_des=None) -> MITCommand:
    """Bound the reference relative to feedback and optionally the previous command.

    Saturation rescales the actual command terms together, not just the estimate.
    The estimate is instantaneous at the supplied feedback, before quantization.
    """
    q, v, x, dx, ff = map(_six, (q_des, dq_des, q_cur, dq_cur, tau_ff))
    prev = x if previous_q_des is None else _six(previous_q_des)
    result = []
    for i in range(6):
        if abs(x[i]) > 12.5 or abs(prev[i]) > 12.5 or abs(dx[i]) > 45:
            raise ValueError("feedback or previous reference outside modeled range")
        step = limits.max_step_rad
        lo = max(-12.5, x[i] - step, prev[i] - step)
        hi = min(12.5, x[i] + step, prev[i] + step)
        if lo > hi:
            raise ValueError("feedback and previous reference have disjoint step limits")
        pos = min(hi, max(lo, q[i]))
        kp, kd = profile.kp[i], profile.kd[i]
        # A damped force loop must not drive towards a nonzero velocity.
        vel = _clip(v[i], limits.max_velocity_rad_s) if profile.mode == ControlMode.MIT_HYBRID else 0.0
        cap = limits.max_torque_nm
        feed = _clip(ff[i], cap)
        total = feed + kp * (pos - x[i]) + kd * (vel - dx[i])
        if abs(total) > cap:
            scale = cap / abs(total)
            kp, kd, feed = kp * scale, kd * scale, feed * scale
            if kd <= 0:
                raise ValueError("damping underflow")
        result.append((pos, vel, kp, kd, feed, _clip(total, cap)))
    return MITCommand(*zip(*result))


def compute_external_impedance_torque(
    q_des, dq_des, q_cur, dq_cur, stiffness, damping,
    limits: CommandLimits = CommandLimits(),
    gravity_fn: Callable[[Vector], Sequence[float]] | None = None,
) -> Vector:
    """Joint-space virtual spring and damper plus optional g(q) in N·m.

    Use with a damped zero-Kp MIT loop. Outer damping adds to inner damping.
    """
    q, v, x, dx, k, d = map(_six, (q_des, dq_des, q_cur, dq_cur, stiffness, damping))
    if min(k + d) < 0:
        raise ValueError("negative stiffness/damping")
    gravity = ZERO if gravity_fn is None else _six(gravity_fn(x))
    return tuple(_clip(k[i] * (q[i] - x[i]) + d[i] * (v[i] - dx[i]) + gravity[i],
                       limits.max_torque_nm) for i in range(6))


@dataclass(frozen=True)
class TrajectoryProfiler:
    """Synchronized rest-to-rest quintic. duration_s is extended to meet peak speed."""

    start: Vector
    goal: Vector
    duration_s: float
    max_velocity_rad_s: float = 1.0

    def __post_init__(self):
        object.__setattr__(self, "start", _six(self.start))
        object.__setattr__(self, "goal", _six(self.goal))
        if _number(self.duration_s) <= 0 or _number(self.max_velocity_rad_s) <= 0:
            raise ValueError("duration and speed must be positive")
        distance = max(abs(b - a) for a, b in zip(self.start, self.goal))
        # max 30*u^2*(1-u)^2 = 15/8 at u=1/2.
        required = _number(1.875 * distance / self.max_velocity_rad_s)
        object.__setattr__(self, "duration_s", max(self.duration_s, required))

    def sample(self, t: float) -> tuple[Vector, Vector]:
        if _number(t) <= 0:
            return self.start, ZERO
        if t >= self.duration_s:
            return self.goal, ZERO
        u = t / self.duration_s
        s = u**3 * (10 + u * (-15 + 6 * u))
        ds = 30 * u**2 * (1 - u)**2 / self.duration_s
        delta = tuple(b - a for a, b in zip(self.start, self.goal))
        return tuple(a + d * s for a, d in zip(self.start, delta)), tuple(d * ds for d in delta)


_POSITION = {
    ControlMode.POSITION_J: (0x01, "JointCtrl"),
    ControlMode.POSITION_P: (0x00, "EndPoseCtrl"),
    ControlMode.POSITION_L: (0x02, "EndPoseCtrl"),
}


class PiperModeAdapterStub:
    """Symbolic plan only. Checks are required conditions, never hardware attestations."""

    ORDER = ("Standby", "ZeroCheck", "EnableCheck", "ModeSwitch", "Stream")

    def __init__(self, firmware: FirmwareProfile = FirmwareProfile()):
        self.firmware = firmware

    def preview(self, mode: ControlMode, *, move_spd_rate_ctrl: int = 5,
                sequence: Sequence[str] | None = None, profile: JointGainProfile | None = None,
                zero_ok: bool | None = None, enable_ok: bool | None = None) -> dict:
        """None leaves a symbolic prerequisite pending. A failed simulated check aborts."""
        self.firmware.check_preview()
        mode = ControlMode(mode)
        expected = self.ORDER[:1] if mode == ControlMode.STANDBY else self.ORDER
        if sequence is not None and tuple(sequence) != expected:
            raise ValueError(f"unsafe state sequence, expected {expected}")
        if type(move_spd_rate_ctrl) is not int or not 0 <= move_spd_rate_ctrl <= 100:
            raise ValueError("speed percentage must be an integer in [0,100]")
        steps = []

        def add(state, *calls, **fields):
            if state != expected[len(steps)]:
                raise ValueError("invalid transition")
            steps.append(dict(state=state, calls=calls, **fields))

        add("Standby", "ModeCtrl", ctrl_mode=0x00)
        if mode != ControlMode.STANDBY:
            gripper = mode == ControlMode.GRIPPER_POS_FORCE
            feedback = "GetArmGripperMsgs_V3" if gripper else "GetArmJointMsgs"
            add("ZeroCheck", "GetArmStatus", feedback, require="fresh, fault-free, calibrated zero",
                simulated_ok=zero_ok)
            if zero_ok is not None and zero_ok is not True:
                raise ValueError("ZeroCheck failed")
            add("EnableCheck", feedback if gripper else "GetArmEnableStatus",
                require="confirmed enabled externally, otherwise abort", simulated_ok=enable_ok)
            if enable_ok is not None and enable_ok is not True:
                raise ValueError("EnableCheck failed")
            if gripper:
                add("ModeSwitch", "GripperCtrl_V3", width_mode=True, can_id="0x159")
                add("Stream", "GripperCtrl_V3", width_unit_mm=0.001, effort_limit_unit_nm=0.001,
                    gripper_code="verify enable/disable/clear-fault codes", set_zero="blocked")
            elif mode in _POSITION:
                move, call = _POSITION[mode]
                add("ModeSwitch", "ModeCtrl", ctrl_mode=0x01, move_mode=move,
                    move_spd_rate_ctrl=move_spd_rate_ctrl, is_mit_mode=0x00)
                add("Stream", call)
            elif mode in (ControlMode.MIT_HYBRID, ControlMode.TORQUE_WITH_DAMPING,
                          ControlMode.IMPEDANCE_EXTERNAL):
                if mode != ControlMode.MIT_HYBRID:
                    profile = profile or JointGainProfile.compliant_torque()
                    if any(profile.kp) or min(profile.kd) <= 0:
                        raise ValueError("requires damped zero-Kp inner loop")
                profile = profile or JointGainProfile.safe_bringup()
                add("ModeSwitch", "ModeCtrl", ctrl_mode=0x01, move_mode=self.firmware.move_mode_mit,
                    move_spd_rate_ctrl=move_spd_rate_ctrl, is_mit_mode=0xAD,
                    require="verify piper_sdk >= 0.7.0a1, MOVE M, 12-bit no CRC and t_ref on rig")
                add("Stream", "JointMitCtrl", motor_num=tuple(range(1, 7)), kp=profile.kp,
                    kd=profile.kd, external_impedance=mode == ControlMode.IMPEDANCE_EXTERNAL,
                    encoding=self.firmware.mit_encoding, cmd_hz=self.firmware.recommended_cmd_hz)
            else:
                raise ValueError("unmapped control mode")
        return dict(preview_only=True, interface=self.firmware.sdk_interface,
                    firmware=self.firmware.version, mode=mode.value, steps=steps)

    def execute(self, *args, **kwargs):
        raise RuntimeError("Offline preview only. Physical execution is forbidden.")
