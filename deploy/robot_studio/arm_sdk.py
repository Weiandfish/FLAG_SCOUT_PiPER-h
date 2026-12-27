"""One independent PiPER-H preview per arm. All transport belongs to hardware_hub.

Simulated commands animate even in dry-run mode. Live execution is never performed
here. Auto-home flags express policy for the hub, without constructor side effects.
"""
from __future__ import annotations

import math
import struct

from .kinematics import (
    PIPER_H_LIMITS_DEG, _clip, _decode_pairs, _finite, _pack_pairs, _vector,
    decode_native_end_pose, decode_native_ik_joints, estimate_gravity_compensation_nm,
    fk_piper_h, ik_piper_h, pack_cartesian_ctrl_frames, pack_mit_v3_frame,
)
from .teleop import NullTeleopAdapter

ARM_MODES = ("standby", "move_j", "move_p", "move_l", "mit", "torque", "drag_gravity", "gripper_only")
_MIT_MODES = ("mit", "torque", "drag_gravity")
_MOVE = {"move_p": 0, "move_j": 1, "move_l": 2, **dict.fromkeys(_MIT_MODES, 6)}
_HOME = [0.] * 6


def _speed(value):
    if type(value) is not int or not 1 <= value <= 100:
        raise ValueError("speed_pct must be an integer in 1..100")
    return value


def _bool(value):
    if type(value) is not bool:
        raise ValueError("expected boolean")
    return value


def _joints(values, *, measured=False):
    q = _vector(values, 6)
    for i, (value, (lo, hi)) in enumerate(zip(q, PIPER_H_LIMITS_DEG)):
        if measured and i == 1:
            lo = -5.
        if measured and i == 2:
            hi = 5.
        if not lo <= value <= hi:
            raise ValueError(f"J{i+1} outside [{lo}, {hi}] deg")
    return q


def _motion(mode, speed):
    if mode == "standby":
        return 0x151, bytes(8)
    return 0x151, bytes([1, _MOVE[mode], speed, 0xAD if mode in _MIT_MODES else 0, 0, 0, 0, 0])


def _preview(frames):
    return [{"id": f"0x{can_id:03X}", "data": data.hex(" ")} for can_id, data in frames]


def _quintic(start, target, u):
    if u >= 1:
        return target[:]
    s = u**3 * (10 + u * (-15 + 6*u))
    return [x + (y-x)*s for x, y in zip(start, target)]


def _duration(start, target, speed):
    # Preview heuristic from the observed J6 26 deg/s at 15%. Peak quintic slope = 15/8.
    distance = max(abs(x-y) for x, y in zip(start, target))
    return max(.1, 1.875 * distance / (26 * speed / 15))


class PiPERArmSDK:
    def __init__(self, arm_id: str, *, serial: str | None = None, simulated: bool = True,
                 auto_home_on_start: bool = False, auto_home_on_task_end: bool = False):
        self.arm_id, self.serial = arm_id, serial
        self.simulated = _bool(simulated)
        self.connected = self.simulated
        self.armed = self.enabled = False
        self.mode, self.speed_pct = "standby", 20
        self.joints_deg, self.target_joints_deg = _HOME[:], _HOME[:]
        self.gripper_mm = self.target_gripper_mm = 0.
        self.native_ik_joints_deg = None
        self._native_pose = None
        self.mit_params = dict(kp=6., kd=.8, torque_ff_nm=0., dq_des=0.)
        self.error_code = 0
        self.auto_home_on_start = _bool(auto_home_on_start)
        self.auto_home_on_task_end = _bool(auto_home_on_task_end)
        self.teleop = NullTeleopAdapter()
        self.last_message = "仿真预览" if simulated else "等待硬件反馈"
        self._frames = []
        self._trajectory = None
        self._stopped = False

    def _gravity(self):
        if self.mode == "drag_gravity":
            return estimate_gravity_compensation_nm(self.joints_deg)
        return [0.] * 6

    def get_state(self) -> dict:
        fk = fk_piper_h(self.joints_deg)
        pose = self._native_pose or fk
        return dict(
            arm_id=self.arm_id, model="PiPER-H", serial=self.serial, simulated=self.simulated,
            connected=self.connected, armed=self.armed, enabled=self.enabled, mode=self.mode,
            speed_pct=self.speed_pct, joints_deg=self.joints_deg[:],
            target_joints_deg=self.target_joints_deg[:],
            end_pose=dict(xyz_mm=pose["xyz_mm"][:], rpy_deg=pose["rpy_deg"][:], source=pose["source"]),
            native_ik_joints_deg=None if self.native_ik_joints_deg is None else self.native_ik_joints_deg[:],
            gripper_mm=self.gripper_mm, target_gripper_mm=self.target_gripper_mm,
            mit_params=self.mit_params.copy(), gravity_comp_nm=self._gravity(),
            gravity_source="approximate_model_uncalibrated", error_code=self.error_code,
            limits_deg=[list(pair) for pair in PIPER_H_LIMITS_DEG], gripper_range_mm=[0., 100.],
            auto_home_on_start=self.auto_home_on_start, auto_home_on_task_end=self.auto_home_on_task_end,
            teleop=self.teleop.status_dict(), fk_links_mm=fk["link_positions_mm"],
            last_message=self.last_message, stopped=self._stopped)

    def update_feedback(self, frames: dict[int, bytes]) -> dict:
        """Consume a single hub snapshot. Never combine partial native poses across cycles."""
        if self.simulated:
            raise ValueError("native feedback requires a non-simulated arm")
        # Invalidate the last cycle first, including on rejected out-of-range feedback.
        self.connected = False
        self._native_pose = self.native_ik_joints_deg = None
        joints = _decode_pairs(frames, 0x2A5)
        if joints is not None:
            self.joints_deg = _joints(joints, measured=True)
        self._native_pose = decode_native_end_pose(frames)
        self.native_ik_joints_deg = decode_native_ik_joints(frames)
        status = frames.get(0x2A1, b"")
        self.connected = len(status) == 8 and joints is not None
        if len(status) == 8:
            self.error_code = int.from_bytes(status[6:8], "big")
        grip = frames.get(0x2A8, b"")
        if len(grip) == 8:
            self.gripper_mm = struct.unpack_from(">i", grip)[0] / 1000
        self.last_message = "已更新反馈" if self.connected else "反馈不完整"
        return self.get_state()

    def _guard(self, execute):
        if _bool(execute) and not self.simulated:
            raise PermissionError("真机发送仅允许由 hardware_hub 独占执行")
        if self._stopped:
            raise PermissionError("已停止，请先显式使能")

    def _hold(self):
        self._trajectory = None
        self.target_joints_deg = self.joints_deg[:]
        self.target_gripper_mm = self.gripper_mm

    def _mit_frames(self):
        params = self.mit_params
        frames = [_motion(self.mode, self.speed_pct)]
        kd = params["kd"]
        if self.mode in ("torque", "drag_gravity"):
            # First V3 code at or above 0.2. Truncating 0.2 directly would give ~0.199.
            kd = max(kd, math.ceil(5.2 * 4095 / 10) * 10 / 4095 - 5)
        for i, (q, gravity) in enumerate(zip(self.target_joints_deg, self._gravity()), 1):
            # An unpowered J2/J3 sag measurement is never a valid motor setpoint.
            reference = _clip(q, *PIPER_H_LIMITS_DEG[i-1])
            frames.append(pack_mit_v3_frame(i, math.radians(reference), params["dq_des"],
                                            params["kp"], kd, params["torque_ff_nm"] + gravity))
        return frames

    def set_mode(self, mode: str, *, allow_live: bool = False) -> dict:
        if mode not in ARM_MODES:
            raise ValueError("unknown PiPER-H mode")
        if not self.simulated and mode != "standby" and not _bool(allow_live):
            raise PermissionError("live mode change requires allow_live")
        if mode != "standby":
            self._guard(False)
        if mode != self.mode or mode == "standby":
            self._hold()
        self.mode = mode
        if mode in ("torque", "drag_gravity"):
            self.mit_params.update(kp=0., kd=max(.2, self.mit_params["kd"]), dq_des=0.)
        if mode in _MIT_MODES:
            self._frames = self._mit_frames()
        elif mode == "gripper_only":
            self._frames = []
        else:
            self._frames = [_motion(mode, self.speed_pct)]
        self.last_message = f"模式预览 {mode}"
        return self.get_state()

    def set_auto_home(self, *, on_start: bool | None = None, on_task_end: bool | None = None) -> dict:
        start = self.auto_home_on_start if on_start is None else _bool(on_start)
        end = self.auto_home_on_task_end if on_task_end is None else _bool(on_task_end)
        self.auto_home_on_start, self.auto_home_on_task_end = start, end
        return self.get_state()

    def set_mit_params(self, *, kp: float, kd: float, torque_ff_nm: float, dq_des: float = 0.0) -> dict:
        self._guard(False)
        kp, kd, ff, dq = map(_finite, (kp, kd, torque_ff_nm, dq_des))
        if not (0 <= kp <= 500 and 0 <= kd <= 5 and abs(dq) <= 45):
            raise ValueError("invalid MIT gains or velocity")
        if self.mode in ("torque", "drag_gravity"):
            kp, kd, dq = 0., max(.2, kd), 0.
        self.mit_params = dict(kp=kp, kd=kd, torque_ff_nm=_clip(ff, -4., 4.), dq_des=dq)
        self._frames = self._mit_frames() if self.mode in _MIT_MODES else []
        self.last_message = "MIT 参数预览"
        return self.get_state()

    def _move(self, q, speed, duration=None):
        self.speed_pct = speed
        self.target_joints_deg = q[:]
        duration = duration or _duration(self.joints_deg, q, speed)
        self._trajectory = (self.joints_deg[:], duration, 0.)

    def command_joints(self, joints_deg: list[float], *, speed_pct: int = 20, execute: bool = False) -> dict:
        self._guard(execute)
        q, speed = _joints(joints_deg), _speed(speed_pct)
        self._move(q, speed)
        if self.mode == "mit":
            self._frames = self._mit_frames()
        else:
            self.mode = "move_j"
            self._frames = [_motion(self.mode, speed), *_pack_pairs(0x155, q)]
        self.last_message = "关节目标预览"
        return self.get_state()

    def command_cartesian(self, xyz_mm: list[float], rpy_deg: list[float], *, linear: bool = False,
                          use_native_ik: bool = True, speed_pct: int = 20, execute: bool = False) -> dict:
        """Preview endpoint interpolation only. MOVE_L path planning belongs to firmware."""
        self._guard(execute)
        speed = _speed(speed_pct)
        native_mode = "move_l" if _bool(linear) else "move_p"
        native = [_motion(native_mode, speed), *pack_cartesian_ctrl_frames(xyz_mm, rpy_deg)]
        ik = ik_piper_h(xyz_mm, rpy_deg, seed_deg=self.joints_deg)
        if _bool(use_native_ik):
            self._frames = native
            self.mode = native_mode
            self.speed_pct = speed
        elif ik["ok"]:
            self.mode = "move_j"
            self._frames = [_motion(self.mode, speed), *_pack_pairs(0x155, ik["joints_deg"])]
        else:
            self._frames = []
        if ik["ok"]:
            self._move(ik["joints_deg"], speed)
            self.last_message = "笛卡尔终点预览"
        else:
            self._hold()
            self.last_message = "离线 IK 未收敛，保持当前位置"
        return dict(self.get_state(), offline_ik=ik, native_frames=_preview(native), use_native_ik=use_native_ik)

    def command_gripper(self, stroke_mm: float, effort_nm: float = 1.0, *, execute: bool = False) -> dict:
        self._guard(execute)
        mm, effort = _finite(stroke_mm), _finite(effort_nm)
        if not (0 <= mm <= 100 and 0 <= effort <= 5):
            raise ValueError("gripper stroke 0..100 mm, effort 0..5 Nm")
        self.target_gripper_mm = mm
        self._frames = [(0x159, struct.pack(">iHBB", round(mm*1000), round(effort*1000), 1, 0))]
        self.last_message = "夹爪目标预览"
        return self.get_state()

    def _home_duration(self, duration_s, speed_pct):
        duration = _finite(duration_s)
        if not 0 < duration <= 600:
            raise ValueError("preview duration must be in (0, 600] seconds")
        return max(duration, _duration(self.joints_deg, _HOME, _speed(speed_pct)))

    def plan_home(self, duration_s: float = 8.0, speed_pct: int = 15) -> list[list[float]]:
        """20 Hz preview including both endpoints, stretched to respect peak speed."""
        n = math.ceil(20*self._home_duration(duration_s, speed_pct))
        return [_quintic(self.joints_deg, _HOME, i/n) for i in range(n+1)]

    def home(self, *, execute: bool = False, duration_s: float = 8.0, speed_pct: int = 15) -> dict:
        self._guard(execute)
        duration = self._home_duration(duration_s, speed_pct)
        self.mode = "move_j"
        self._move(_HOME, speed_pct, duration)
        self._frames = [_motion(self.mode, speed_pct), *_pack_pairs(0x155, _HOME)]
        self.last_message = "五次插值回零预览"
        return dict(self.get_state(), duration_s=duration, waypoints=self.plan_home(duration, speed_pct))

    def step_sim(self, dt: float = 0.05) -> None:
        dt = _finite(dt)
        if dt < 0:
            raise ValueError("negative time step")
        if not self.simulated or self._stopped or dt == 0:
            return
        if self._trajectory:
            start, duration, elapsed = self._trajectory
            elapsed += dt
            self.joints_deg = _quintic(start, self.target_joints_deg, elapsed/duration)
            self._trajectory = None if elapsed >= duration else (start, duration, elapsed)
        distance = self.target_gripper_mm - self.gripper_mm
        self.gripper_mm += _clip(distance, -40*dt, 40*dt)

    def enable(self, flag: bool, *, execute: bool = False) -> dict:
        if _bool(execute) and not self.simulated:
            raise PermissionError("真机使能仅允许由 hardware_hub 独占执行")
        flag = _bool(flag)
        if not flag:
            self._hold()
            self.mode = "standby"
            self.armed = False
        self._stopped = not flag
        if self.simulated:
            self.enabled = flag
        self._frames = [(0x471, bytes([7, 2 if flag else 1]) + bytes(6))]
        self.last_message = "使能预览" if flag else "失能预览"
        return self.get_state()

    def estop(self) -> dict:
        """Latch a local stop. The hub is responsible for physical emergency handling."""
        self.enable(False)
        self._frames = [_motion("standby", 0), *self._frames]
        self.last_message = "本地急停，已撤销目标"
        return self.get_state()

    def build_can_preview(self) -> list[dict]:
        return _preview(self._frames)
