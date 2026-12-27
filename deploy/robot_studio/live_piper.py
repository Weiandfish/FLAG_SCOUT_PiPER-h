"""Persistent PiPER-H V3 feedback and explicit, interruptible live commands."""

import logging
import math
import struct
import threading
import time

from deploy import piper_go_home as home
from deploy.agilex_status import decode_piper_frame
from .arm_sdk import _duration as _joint_duration
from .kinematics import (
    _clip, _decode_pairs, _finite, _vector, decode_native_end_pose, decode_native_ik_joints,
    estimate_gravity_compensation_nm, pack_cartesian_ctrl_frames, pack_mit_v3_frame,
)

# Shared by all hubs, including discovery, SCOUT reads and background control.
_USB_LOCK = threading.RLock()
_STATUS = (0x2A1, 0x2A5, 0x2A6, 0x2A7)
_DRIVERS = range(0x261, 0x267)
_MOTORS = range(0x251, 0x257)
_FEEDBACK = {*_DRIVERS, *_MOTORS, *range(0x2A1, 0x2A9), *range(0x2AA, 0x2AD)}
_TIMEOUT = 0.3
_MIT = (0x151, bytes.fromhex("01 06 00 ad 00 00 00 00"))
LIVE_EE_DEFAULTS = {"move_p_speed_pct": 60, "move_l_speed_pct": 50}
# S-V1.9-1 step tests. Kd is already in wire units, unlike the drag slider.
LIVE_MIT_PRESETS = {
    "soft": dict(kp=[.5]*3 + [5.]*3, kd=[.04]*3 + [.40]*3),
    "balanced": dict(kp=[1.5]*3 + [14.]*3, kd=[.08]*3 + [.65]*3),
    "crisp": dict(kp=[3.]*3 + [26.]*3, kd=[.12]*3 + [.90]*3),
}
_EE_MODES = ("move_p", "move_l", "mit")
_TIMED_MODES = (*_EE_MODES, "move_j")
DEFAULT_DRAG_PARAMS = dict(
    kp=0.,
    kd=.10,
    grav_gain=sum((1., 1., .95, 1., 1.10, 1.)) / 6.,
    grav_gains=[1., 1., .95, 1., 1.10, 1.],
    friction_gain=sum((1.20, 1., 1., 1., 1., 1.)) / 6.,
    friction_gains=[1.20, 1., 1., 1., 1., 1.],
)
# Empirically measured on PiPER-H S-V1.9-1 (3,933 live frames, 2026-12-27):
# - J1-J3 have ~26x higher effective damping per Kd unit than J4-J6 (~2x).
# - Default analytical gravity model underestimates J2/J3/J5 static holding torque.
_KD_SCALE = (0.04, 0.04, 0.04, 0.40, 0.40, 0.40)
_GRAV_SCALE = (1.0, 2.05, 1.65, 1.0, 1.85, 1.0)
_JOINT_TORQUE_CAP_NM = (3.5, 6.5, 6.5, 3.5, 3.5, 3.5)
_DEFAULT_COULOMB_NM = (0.18, 0.25, 0.25, 0.08, 0.10, 0.05)
_DEFAULT_VISCOUS_NM_S = (0.04, 0.06, 0.06, 0.02, 0.025, 0.015)
# The V3 signed 12-bit Kd field truncates 0 to code 2047 (slightly negative).
_MIN_WIRE_KD = 5. / 4095


def pack_gripper_v3_frame(stroke_mm, effort_nm=1.0, *, enable=True):
    stroke, effort = _finite(stroke_mm), _finite(effort_nm)
    if not 0 <= stroke <= 100:
        raise ValueError("夹爪行程必须为 0~100 mm")
    if not .5 <= effort <= 3:
        raise ValueError("夹爪力矩必须为 0.5~3.0 N·m")
    if type(enable) is not bool:
        raise ValueError("enable 必须为布尔值")
    return 0x159, struct.pack(">iHBB", round(stroke * 1000), round(effort * 1000), int(enable), 0)


def _mit_hold_frames(measured, target, preset):
    gains = LIVE_MIT_PRESETS[preset]
    gravity = estimate_gravity_compensation_nm(measured, payload_kg=.60)
    for j, angle in enumerate(target):
        cap = _JOINT_TORQUE_CAP_NM[j]
        torque = _clip(gravity[j] * _GRAV_SCALE[j] * DEFAULT_DRAG_PARAMS["grav_gains"][j], -cap, cap)
        frame = pack_mit_v3_frame(j + 1, math.radians(angle), 0., gains["kp"][j],
                                  gains["kd"][j], torque, max_abs_torque_nm=cap)
        yield frame, torque


def _friction_coefficients():
    """Use only the Coulomb and viscous terms in live drag."""
    try:
        from .friction_comp import default_piper_h_friction_params
    except ImportError:
        return ((.060, .070, .060, .025, .020, .015), (.020, .025, .020, .010, .008, .006))
    params = default_piper_h_friction_params()
    return params.coulomb_nm, params.viscous_nm_s_per_rad


class CandleLight:
    """Raw classic CAN, one registered adapter per session. Call under _USB_LOCK."""

    def __init__(self, device, timeout=TimeoutError, release=None):
        self.device, self.timeout = device, timeout
        self.release = release or getattr(device, "close", None)

    @classmethod
    def connect(cls, serial, bitrate, *, silent):
        from gs_usb.gs_usb import GsUsb
        from usb.core import USBTimeoutError
        from usb.util import claim_interface, dispose_resources

        matches = [a for a in GsUsb.scan() if a.serial_number == serial]
        if len(matches) != 1:
            raise RuntimeError(f"未找到唯一的 USB-CAN 适配器 {serial}")
        adapter, = matches
        if silent and not adapter.device_capability.feature & 1:
            raise RuntimeError("适配器不支持静默监听")
        device = adapter.gs_usb
        reset = struct.pack("<II", 0, 0)

        def release():
            try:
                device.ctrl_transfer(0x41, 2, 0, 0, reset)
            finally:
                dispose_resources(device)

        claim_interface(device, 0)
        try:
            device.ctrl_transfer(0x41, 2, 0, 0, reset)
            device.ctrl_transfer(0x41, 0, 0, 0, struct.pack("<I", 0xBEEF))
            if not adapter.set_bitrate(bitrate):
                raise RuntimeError(f"适配器不支持 {bitrate} bps")
            device.ctrl_transfer(0x41, 2, 0, 0, struct.pack("<II", 1, int(silent)))
            return cls(device, USBTimeoutError, release)
        except Exception:
            release()
            raise

    def drain(self, consume, budget=.002):
        # Bound each batch even on a saturated bus. Never count a TX echo as RX.
        end = time.monotonic() + budget
        while True:
            try:
                raw = bytes(self.device.read(0x81, 64, timeout=1))
            except self.timeout:
                return
            if len(raw) >= 20:
                echo, ident, dlc, channel = struct.unpack_from("<IIBB", raw)
                if echo == 0xFFFFFFFF and ident <= 0x7FF and dlc == 8 and channel == 0:
                    consume(ident, raw[12:20])
            if time.monotonic() >= end:
                return

    def close(self):
        if self.release:
            release, self.release = self.release, None
            release()


class LivePiPERBridge:
    """transport_factory(serial, bitrate) supplies a PyUSB-like read/write/close device.

    One receive worker also clocks motion. Starting a command returns immediately;
    stop, close and the watchdog cancel both enabling and active trajectories.
    """

    def __init__(self, serial=home.PIPER_SERIAL, bitrate=home.PIPER_BITRATE, transport_factory=None):
        self.serial, self.bitrate = serial, bitrate
        self._factory = transport_factory
        self._bus = None
        self._closed = threading.Event()
        self._worker = None
        self._frames, self._seen = {}, {}
        self._params = DEFAULT_DRAG_PARAMS.copy()
        self._coulomb, self._viscous = _friction_coefficients()
        self._ff = [0.] * 6
        self._grav_calib = dict(loaded=False, model_type=None, cv_rmse_nm=None)
        self._predict_gravity = None
        self._motion = None
        self._grip_left = 0
        self._mit_preset = "balanced"
        self._enabling = False
        self._fault = self._alarm = None
        self._last_pose = None
        self._status_count = 0

    def connect(self):
        with _USB_LOCK:
            if self._closed.is_set():
                raise RuntimeError("连接已关闭")
            if self._bus:
                return self
            if self._factory:
                self._bus = CandleLight(self._factory(self.serial, self.bitrate))
            else:
                if (self.serial, self.bitrate) != (home.PIPER_SERIAL, home.PIPER_BITRATE):
                    raise ValueError("仅可连接已登记的 PiPER-H 适配器")
                # Normal CAN ACK on the dedicated PiPER bus. No data writes on connect.
                self._bus = CandleLight.connect(self.serial, self.bitrate, silent=False)
            try:
                self._bus.drain(self._receive, .01)
                self._worker = threading.Thread(target=self._run, name="piper-rx", daemon=True)
                self._worker.start()
            except Exception:
                self._bus.close()
                self._bus = None
                raise
        return self

    def _receive(self, ident, data):
        if ident not in _FEEDBACK:
            return
        self._frames[ident] = data
        self._seen[ident] = time.monotonic()
        if ident == 0x2A1:
            self._status_count += 1
            if (self._motion or self._grip_left) and any(data[6:]):
                # A later good frame in the same USB batch must not erase a fault.
                self._fault = f"机械臂故障 0x{data[6:].hex()}"
            elif (self._motion in _TIMED_MODES or self._grip_left) and data[1]:
                self._fault = f"机械臂状态异常 0x{data[1]:02x}"
        if 0x2A5 <= ident <= 0x2A7:
            q = _decode_pairs(self._frames, 0x2A5)
            if q and self._fresh(_STATUS[1:]):
                if all(lo <= x <= hi for x, (lo, hi) in zip(q, home.PIPER_H_SOFT_RANGE_DEG)):
                    self._last_pose = q
                    if self._motion == "move_j":
                        error = max(abs(a - b) for a, b in zip(self._joint_reference, q))
                        if error > 35:
                            self._fault = f"MOVE_J 跟踪误差过大（{error:.2f}°）"
                elif self._motion or self._grip_left:
                    self._fault = "关节反馈越界"

    def _fresh(self, ids):
        cutoff = time.monotonic() - _TIMEOUT
        return all(self._seen.get(i, -math.inf) >= cutoff for i in ids)

    def _enabled(self):
        return [i - 0x260 for i in _DRIVERS if self._fresh((i,)) and self._frames[i][5] & 0x40]

    def ready_for_control(self):
        """All required streams present. Motion still requires the fault/limit checks."""
        with _USB_LOCK:
            return bool(self._bus and self._worker.is_alive() and self._fresh(_STATUS)
                        and self._fresh(_DRIVERS))

    def snapshot(self):
        with _USB_LOCK:
            cutoff = time.monotonic() - _TIMEOUT
            frames = {i: data for i, data in self._frames.items() if self._seen.get(i, -math.inf) >= cutoff}
            status = self._frames.get(0x2A1, bytes(8))
            motors = [struct.unpack(">hhi", frames[i]) if i in frames else None for i in _MOTORS]
            grip = struct.unpack_from(">i", frames[0x2A8])[0] / 1000 if 0x2A8 in frames else None
            decoded = {f"0x{i:X}": (decode_piper_frame(i, data) if i in _DRIVERS or 0x2A1 <= i <= 0x2A8
                                     else {"raw_hex": data.hex(" ")}) for i, data in frames.items()}
            for i, motor in zip(_MOTORS, motors):
                if motor:
                    decoded[f"0x{i:X}"].update(spd_rad_s=motor[0] / 1000, current_a=motor[1] / 1000,
                                               pos_rad=motor[2] / 1000)

            def values(index):
                return [m[index] / 1000 if m else None for m in motors]

            return dict(
                connected=bool(self._bus and self._fresh(_STATUS)),
                ctrl_mode=status[0], arm_status=status[1], move_mode=status[2],
                error_code=int.from_bytes(status[6:], "big"), enabled_joints=self._enabled(),
                angles_deg=_decode_pairs(frames, 0x2A5),
                gripper_mm=grip, stroke_mm=grip,
                end_pose=decode_native_end_pose(frames), native_ik_joints_deg=decode_native_ik_joints(frames),
                motor_speeds_rad_s=values(0), motor_currents_a=values(1), motor_positions_rad=values(2),
                drag_active=self._motion == "drag" and not self._enabling,
                joints_active=self._motion == "move_j", live_motion=self._motion,
                ee_active=self._motion in _EE_MODES, mit_preset=self._mit_preset,
                ee_mode=self._motion if self._motion in _EE_MODES else None,
                home_active=self._motion == "home", enabling=self._enabling,
                drag_params=self._params.copy(), ff_torques_nm=self._ff[:],
                grav_calib=self._grav_calib.copy(), alarm=self._alarm,
                serial=self.serial, control_mode=status[0], status=status[1], count_2a1=self._status_count,
                raw_hex=status.hex(" "), frames=decoded,
                sample_end_unix_s=time.time() if self._fresh(_STATUS) else 0,
            )

    def _check(self):
        if self._fault:
            raise RuntimeError(self._fault)
        if not self._bus or not self._worker.is_alive() or not self._fresh(_STATUS):
            raise RuntimeError("机械臂状态或关节反馈不完整或超时（0.3 秒）")
        status = self._frames[0x2A1]
        if any(status[6:]):
            raise RuntimeError(f"机械臂故障 0x{status[6:].hex()}")
        if status[3]:
            raise RuntimeError("机械臂处于示教状态")
        if self._last_pose != _decode_pairs(self._frames, 0x2A5):
            raise RuntimeError("关节反馈越界")
        if not self._fresh(_DRIVERS):
            raise RuntimeError("电机使能反馈不完整或超时")
        if self._motion and not self._enabling and len(self._enabled()) != 6:
            raise RuntimeError("未保持六轴使能")
        if self._motion in ("move_p", "move_l") and not self._fresh(range(0x2A2, 0x2A5)):
            raise RuntimeError("末端位置反馈超时")

    def _send(self, frame, *, holding=False):
        if not holding:
            self._check()
        ident, data = frame
        packet = struct.pack("<IIB3x8s", 0, ident, 8, data)
        try:
            n = self._bus.device.write(0x02, packet, timeout=150)
            if n is not None and n != len(packet):
                raise OSError("USB-CAN 写入不完整")
        finally:
            try:
                self._bus.drain(self._receive, .003)
            except OSError as exc:
                if not holding:
                    raise
                # A failed RX endpoint must not truncate the three hold targets.
                self._report(f"无法读取锁定反馈，请托稳机械臂：{exc}")

    def _report(self, message):
        self._alarm = message
        logging.error("PiPER-H %s", message)

    def _hold(self, *, cancel_gripper=True):
        if cancel_gripper:
            self._grip_left = 0
        self._fault = None
        if not self._motion:
            return
        self._motion = None
        self._ff = [0.] * 6
        self._enabling = False
        # On RX loss only the last valid measurement is available. Never substitute
        # the last target, a simulation pose or zeros, and never send disable.
        for attempt in range(2):
            try:
                self._send(home.pack_motion_ctrl_2(15), holding=True)
                for frame in home.pack_joint_ctrl_frames(self._last_pose):
                    self._send(frame, holding=True)
                return
            except Exception as exc:
                if attempt == 1:
                    self._report(f"当前位置锁定发送失败，请立即托稳机械臂：{exc}")
                    raise RuntimeError(self._alarm) from exc

    def _abort(self, exc):
        if not self._motion:
            self._grip_left = 0
            self._fault = None
            self._report(f"夹爪指令中止：{exc}")
            return
        try:
            self._hold()
        except RuntimeError:
            logging.error("PiPER-H 中止动作：%s", exc)
        else:
            self._report(f"已中止动作，尝试锁定最后实测位置：{exc}")

    def stop_drag(self, lock_hold=True):
        with _USB_LOCK:
            # A caller cannot leave an uncontrolled MIT session by passing False.
            self._hold()

    def _begin(self, motion, *, hold_s=None, preset=None):
        if self._bus:
            self._bus.drain(self._receive)
        self._check()
        previous_preset = self._mit_preset
        if motion in _TIMED_MODES:
            if self._frames[0x2A1][1]:
                raise RuntimeError("机械臂状态异常")
            if len(self._enabled()) != 6:
                raise RuntimeError("请先使能六轴")
            if motion == "mit":
                self._mit_preset = preset
            elif motion in ("move_p", "move_l"):
                pose = decode_native_end_pose(self._frames)
                if not pose or not self._fresh(range(0x2A2, 0x2A5)):
                    raise RuntimeError("缺少有效的末端位置反馈")
                if math.dist(pose["xyz_mm"], self._xyz) > 150:
                    raise ValueError("末端目标距当前位置超过 150 mm")
            if motion == "move_j":
                self._start = self._joint_reference = self._last_pose[:]
                self._duration = _clip(_joint_duration(self._start, self._joint_target, self._speed), 1., 15.)
                self._t0 = time.monotonic()
                self._hold_s, self._deadline = hold_s, None
            else:
                self._deadline = time.monotonic() + hold_s
        self._motion = motion
        self._alarm = None
        self._enabling = motion not in _TIMED_MODES and len(self._enabled()) != 6
        self._enable_deadline = time.monotonic() + 2.5
        self._next = 0
        self._step = 0
        try:
            self._advance()
        except Exception as exc:
            self._mit_preset = previous_preset
            self._abort(exc)
            raise RuntimeError(str(exc)) from exc

    @staticmethod
    def _gains(kp, kd, grav_gain, friction_gain=0., friction_gains=None, grav_gains=None):
        if grav_gains is not None:
            if not isinstance(grav_gains, (list, tuple)) or len(grav_gains) != 6:
                raise ValueError("grav_gains 需要 6 个数值")
            gg_6 = [_clip(_finite(x), 0., 1.5) for x in grav_gains]
            gg_avg = sum(gg_6) / 6.0
        else:
            gg_scalar = _clip(_finite(grav_gain), 0., 1.5)
            gg_6 = [gg_scalar] * 6
            gg_avg = gg_scalar
        if friction_gains is not None:
            if not isinstance(friction_gains, (list, tuple)) or len(friction_gains) != 6:
                raise ValueError("friction_gains 需要 6 个数值")
            gains_6 = [_clip(_finite(x), 0., 1.5) for x in friction_gains]
            avg = sum(gains_6) / 6.0
        else:
            scalar = _clip(_finite(friction_gain), 0., 1.5)
            gains_6 = [scalar] * 6
            avg = scalar
        return dict(kp=_clip(_finite(kp), 0., 8.), kd=_clip(_finite(kd), .0, 2.5),
                    grav_gain=gg_avg, grav_gains=gg_6,
                    friction_gain=avg, friction_gains=gains_6)

    def set_grav_calib(self, grav_calib=None):
        """Atomically swap an in-memory model between batches. Never load code via HTTP."""
        if grav_calib is not None and not isinstance(grav_calib, dict):
            raise ValueError("grav_calib 必须为字典")
        model = grav_calib or {}
        loaded = model.get("loaded", False)
        if type(loaded) is not bool:
            raise ValueError("loaded 必须为布尔值")
        kind = model.get("model_type") if loaded else None
        error = model.get("cv_rmse_nm") if loaded else None
        predict = model.get("predict") if loaded else None
        if loaded and (not isinstance(kind, str) or not kind):
            raise ValueError("缺少标定模型类型")
        if error is not None and _finite(error) < 0:
            raise ValueError("标定误差不能为负")
        if predict is not None and not callable(predict):
            raise ValueError("无效的重力预测器")
        with _USB_LOCK:
            self._grav_calib = dict(loaded=loaded, model_type=kind, cv_rmse_nm=error)
            self._predict_gravity = predict

    def start_drag(self, kp=0.0, kd=0.10, grav_gain=None, friction_gain=None,
                   friction_gains=None, grav_gains=None, grav_calib=None):
        with _USB_LOCK:
            if self._motion:
                raise RuntimeError("请先停止当前拖动或回零")
            params = self._gains(
                kp,
                kd,
                DEFAULT_DRAG_PARAMS["grav_gain"] if grav_gain is None else grav_gain,
                DEFAULT_DRAG_PARAMS["friction_gain"] if friction_gain is None else friction_gain,
                DEFAULT_DRAG_PARAMS["friction_gains"][:] if (friction_gains is None and friction_gain is None) else friction_gains,
                DEFAULT_DRAG_PARAMS["grav_gains"][:] if (grav_gains is None and grav_gain is None) else grav_gains,
            )
            if grav_calib is not None:
                self.set_grav_calib(grav_calib)
            self._params = params
            self._begin("drag")

    def update_drag_params(self, kp=None, kd=None, grav_gain=None, friction_gain=None,
                           friction_gains=None, grav_gains=None, grav_calib=None):
        with _USB_LOCK:
            if self._motion != "drag" or self._enabling:
                raise RuntimeError("请先启动拖动并确认六轴使能")
            if grav_gains is None and grav_gain is None:
                next_gg = self._params.get("grav_gains", [self._params["grav_gain"]] * 6)
                next_g = self._params["grav_gain"]
            elif grav_gains is not None:
                next_gg = grav_gains
                next_g = self._params["grav_gain"]
            else:
                next_gg = None
                next_g = grav_gain
            if friction_gains is None and friction_gain is None:
                next_fg = self._params.get("friction_gains", [self._params["friction_gain"]] * 6)
                next_f = self._params["friction_gain"]
            elif friction_gains is not None:
                next_fg = friction_gains
                next_f = self._params["friction_gain"]
            else:
                next_fg = None
                next_f = friction_gain
            params = self._gains(
                kp if kp is not None else self._params["kp"],
                kd if kd is not None else self._params["kd"],
                next_g,
                next_f,
                next_fg,
                next_gg,
            )
            if grav_calib is not None:
                self.set_grav_calib(grav_calib)
            self._params = params

    def run_home(self, duration_s=8.0, speed_pct=15):
        if not 2 <= _finite(duration_s) <= 30:
            raise ValueError("回零时长必须为 2~30 秒")
        if type(speed_pct) is not int or not 1 <= speed_pct <= 30:
            raise ValueError("回零速度必须为 1~30 的整数")
        with _USB_LOCK:
            if self._motion:
                raise RuntimeError("请先停止当前拖动或回零")
            self._duration, self._speed = duration_s, speed_pct
            self._begin("home")

    def move_joints(self, target_joints_deg, *, speed_pct=20, hold_s=2.0):
        target = _vector(target_joints_deg, 6)
        if any(not lo <= q <= hi for q, (lo, hi) in zip(target, home.PIPER_H_SOFT_RANGE_DEG)):
            raise ValueError("MOVE_J 目标关节角越界")
        if type(speed_pct) is not int or not 1 <= speed_pct <= 60:
            raise ValueError("speed_pct 必须为 1~60 的整数")
        if _finite(hold_s) <= 0:
            raise ValueError("hold_s 必须大于 0")
        with _USB_LOCK:
            if self._motion:
                raise RuntimeError("请先停止当前动作")
            self._joint_target, self._speed = target, speed_pct
            self._begin("move_j", hold_s=hold_s)

    def command_gripper(self, stroke_mm, effort_nm=1.0):
        frame = pack_gripper_v3_frame(stroke_mm, effort_nm)
        with _USB_LOCK:
            if self._bus:
                self._bus.drain(self._receive)
            self._check()
            if self._frames[0x2A1][1]:
                raise RuntimeError("机械臂状态异常")
            # A new stroke supersedes pending repeats. Never sleep under the bus lock.
            self._grip_frame, self._grip_left = frame, 3
            self._grip_until = time.monotonic() + .3
            try:
                self._send_gripper()
            except Exception as exc:
                self._abort(exc)
                raise RuntimeError(str(exc)) from exc

    def _send_gripper(self):
        self._send(self._grip_frame)
        self._check()
        self._grip_left -= 1
        self._grip_next = time.monotonic() + .020

    def move_cartesian(self, xyz_mm, rpy_deg, *, linear=False, speed_pct=None, hold_s=2.5):
        if type(linear) is not bool:
            raise ValueError("linear 必须为布尔值")
        mode = "move_l" if linear else "move_p"
        if speed_pct is None:
            speed_pct = LIVE_EE_DEFAULTS[mode + "_speed_pct"]
        if type(speed_pct) is not int or not 1 <= speed_pct <= 100:
            raise ValueError("speed_pct 必须为 1~100 的整数")
        if _finite(hold_s) <= 0:
            raise ValueError("hold_s 必须大于 0")
        xyz = _vector(xyz_mm, 3)
        frames = pack_cartesian_ctrl_frames(xyz, rpy_deg)
        with _USB_LOCK:
            if self._motion:
                raise RuntimeError("请先停止当前动作")
            self._xyz, self._ee_frames, self._speed = xyz, frames, speed_pct
            self._begin(mode, hold_s=hold_s)

    def move_mit_hold(self, target_joints_deg, *, preset="balanced", hold_s=2.0):
        if not isinstance(preset, str) or preset not in LIVE_MIT_PRESETS:
            raise ValueError("未知 MIT 档位")
        if _finite(hold_s) <= 0:
            raise ValueError("hold_s 必须大于 0")
        target = _vector(target_joints_deg, 6)
        if any(not lo <= q <= hi for q, (lo, hi) in zip(target, home.PIPER_H_SOFT_RANGE_DEG)):
            raise ValueError("MIT 目标关节角越界")
        with _USB_LOCK:
            if self._motion:
                raise RuntimeError("请先停止当前动作")
            self._mit_target = target
            self._begin("mit", hold_s=hold_s, preset=preset)

    def _drag_batch(self):
        q, p = self._last_pose, self._params
        gg_6 = p.get("grav_gains", [p["grav_gain"]] * 6)
        gravity = [0.] * 6
        if any(gg_6):
            if self._predict_gravity:
                gravity = _vector(self._predict_gravity(q[:]), 6)
            else:
                raw_g = estimate_gravity_compensation_nm(q, payload_kg=.60)
                gravity = [g * s for g, s in zip(raw_g, _GRAV_SCALE)]
        for j, angle in enumerate(q):
            axis_cap = _JOINT_TORQUE_CAP_NM[j]
            torque = gg_6[j] * gravity[j]
            cap = axis_cap
            # Each write drains RX. Read the latest fresh speed for this axis.
            motor = _MOTORS[j]
            fg = p.get("friction_gains", [p["friction_gain"]] * 6)[j]
            if fg > 0 and self._fresh((motor,)):
                dq = struct.unpack_from(">h", self._frames[motor])[0] / 1000
                if abs(dq) > 0.03:
                    friction = _DEFAULT_COULOMB_NM[j] * math.tanh(20 * dq) + _DEFAULT_VISCOUS_NM_S[j] * dq
                    torque += _clip(fg * friction, -.65, .65)
            torque = _clip(torque, -axis_cap, axis_cap)
            kd_wire = max(p["kd"] * _KD_SCALE[j], _MIN_WIRE_KD)
            self._send(pack_mit_v3_frame(j + 1, math.radians(angle), 0., p["kp"],
                                         kd_wire, torque, max_abs_torque_nm=cap))
            self._ff[j] = torque

    def _advance_joints(self, now):
        progress = (now - self._t0) / self._duration
        target = home.interpolate_joints(self._start, self._joint_target, progress)
        error = max(abs(a - b) for a, b in zip(target, self._last_pose))
        if error > 35:
            raise RuntimeError(f"MOVE_J 跟踪误差过大（{error:.2f}°）")
        if self._deadline is None:
            if progress >= 1 and error < 1:
                self._deadline = now + self._hold_s
            elif now > self._t0 + self._duration + 2.5:
                raise RuntimeError(f"MOVE_J 收敛超时（{error:.2f}°）")
        elif now >= self._deadline:
            self._hold(cancel_gripper=False)
            return
        self._joint_reference = target
        if self._step % 12 == 0:
            self._send((0x151, bytes([1, 1, self._speed, 0, 0, 0, 0, 0])))
        for frame in home.pack_joint_ctrl_frames(target):
            self._send(frame)
        self._check()
        self._next = min(now + .04, self._deadline) if self._deadline else now + .04

    def _advance(self):
        self._check()
        now = time.monotonic()
        if self._enabling:
            if len(self._enabled()) == 6:
                self._enabling = False
            elif now >= self._enable_deadline:
                raise RuntimeError("六轴使能超时")
            else:
                if now >= self._next:
                    self._send(home.pack_enable_frame(True))
                    self._next = now + .05
                return
        elif now < self._next:
            return

        if self._motion == "move_j":
            self._advance_joints(now)
        elif self._motion in _EE_MODES:
            if self._step and now >= self._deadline:
                self._hold(cancel_gripper=False)
                return
            if self._motion == "mit":
                if self._step == 0:
                    self._send(_MIT)
                batch = _mit_hold_frames(self._last_pose, self._mit_target, self._mit_preset)
                for j, (frame, torque) in enumerate(batch):
                    self._send(frame)
                    self._ff[j] = torque
            else:
                # Let the firmware plan the path. Refresh the same endpoint at 40 Hz.
                if self._step == 0:
                    mode = 2 if self._motion == "move_l" else 0
                    self._send((0x151, bytes([1, mode, self._speed, 0, 0, 0, 0, 0])))
                for frame in self._ee_frames:
                    self._send(frame)
            self._next = min(now + .025, self._deadline)
        elif self._motion == "drag":
            if self._step == 0:
                self._send(_MIT)
            self._drag_batch()
            self._next = now + .033
        else:
            if self._step == 0:
                self._start = self._last_pose
                self._t0 = now + .3
            progress = (now - self._t0) / self._duration
            target = home.interpolate_joints(self._start, home.HOME_DEG, progress)
            error = max(abs(a - b) for a, b in zip(target, self._last_pose))
            if error > 35 or now > self._t0 + self._duration + 2.5:
                raise RuntimeError(f"回零跟踪误差过大或收敛超时（{error:.2f}°）")
            if self._step % 12 == 0:
                self._send(home.pack_motion_ctrl_2(self._speed))
            for frame in home.pack_joint_ctrl_frames(target):
                self._send(frame)
            self._check()
            if progress >= 1 and error < 1:
                self._motion = None
            self._next = now + .04
        self._step += 1

    def _run(self):
        while not self._closed.is_set():
            with _USB_LOCK:
                if self._closed.is_set():
                    return
                try:
                    if self._motion or self._grip_left:
                        self._check()  # Detect a long scheduling gap before draining queued frames.
                    self._bus.drain(self._receive)
                    if self._motion:
                        self._advance()
                    if self._grip_left:
                        self._check()
                        now = time.monotonic()
                        if now >= self._grip_until:
                            self._grip_left = 0
                        elif now >= self._grip_next:
                            self._send_gripper()
                except Exception as exc:
                    if self._motion or self._grip_left:
                        self._abort(exc)
                    else:
                        self._report(f"USB-CAN 读取失败：{exc}")
                        self._seen.clear()
                        return
            self._closed.wait(.0005)

    def close(self):
        with _USB_LOCK:
            if self._closed.is_set():
                return
            self._closed.set()
            try:
                self._hold()
            finally:
                bus, self._bus = self._bus, None
                if bus:
                    bus.close()
        if self._worker:
            self._worker.join(timeout=1)
