"""Offline PiPER feedback and previews. No transport or command encoder.

Wire layout checked against piper_sdk 0.6.2, protocol/protocol_v2/piper_protocol_v2.py
and piper_msgs/msg_v2/feedback/arm_feedback_{status,joint_states,gripper,low_spd}.py.
Fixed-ID decoders assume the documented ID unless the caller supplies can_id.

python3 -m deploy.piper_arm decode-status "00 00 00 00 00 00 00 00"
python3 -m deploy.piper_arm preview-joints 1 2 -2 0 0 0 --current-deg 0 2 -2 0 0 0
python3 -m deploy.piper_arm preview-gripper 20
"""

from __future__ import annotations

import argparse
from collections.abc import Mapping, Sequence
import json
import math
import struct


PIPER_ADAPTER_SERIAL = "002D00194548570320353731"
PIPER_CAN_BITRATE = 1_000_000
# 2026-12-26 实测快照。主控标识不能确定整臂子型号，不能替代铭牌。
PIPER_CONTROLLER = "Piper_H_MC"
PIPER_HARDWARE_VERSION = "H-V1.2-1"
PIPER_SOFTWARE_VERSION = "S-V1.9-1"

JOINT_IDS = range(0x2A5, 0x2A8)
MOTOR_IDS = range(0x261, 0x267)
REQUIRED_IDS = (*range(0x2A1, 0x2A9), *MOTOR_IDS)

# 调试占位范围，取 SDK 0.6.2 piper_param/piper_param_manager.py 默认范围
# 与 ±30° 的交集。单步 5° 为本地预览策略。均不代表实车完整工作空间。
# 实测 J2、J3、J6 和夹爪均超出该版 SDK 默认范围，禁止据此放宽限位。
JOINT_LIMITS_DEG = ((-30, 30), (0, 30), (-30, 0), (-30, 30), (-30, 30), (-30, 30))
MAX_STEP_DEG = 5.0
MAX_STROKE_MM = 70.0
MANUAL_CHECK = "仍需人工确认周围净空与铭牌限位，并结合官方 SDK 实车核实子型号、零位和反馈时效。"
STROKE_CHECK = "夹爪实测 89.1 mm，真实满行程待核实。"
EXECUTION_BLOCKED = ("当前阶段尚未完成 Linux SocketCAN / piper_sdk 实车安全验收，"
                     "禁止在 macOS 或此骨架下发运动/使能指令")


def _payload(can_id: int, data: bytes, expected: Sequence[int]) -> bytes:
    if type(can_id) is not int or can_id not in expected:
        ids = ", ".join(f"0x{i:03X}" for i in expected)
        raise ValueError(f"CAN ID {can_id!r} 不匹配，需要 {ids}")
    if not isinstance(data, (bytes, bytearray)) or len(data) != 8:
        raise ValueError(f"0x{can_id:03X} 需要恰好 8 字节的 bytes 或 bytearray")
    return bytes(data)


def _check_frame_ids(frames: Mapping[int, bytes]) -> None:
    # A float key equal to an integer would otherwise pass a dict lookup.
    if not isinstance(frames, Mapping) or any(type(i) is not int or not 0 <= i <= 0x7FF for i in frames):
        raise ValueError("frames 需要以 11 位标准 CAN ID 整数为键的映射")


def decode_arm_status(data: bytes, *, can_id: int = 0x2A1) -> dict:
    """Keep raw status codes, including both fault bytes in wire order."""
    data = _payload(can_id, data, (0x2A1,))
    return dict(ctrl_mode=data[0], arm_status=data[1], mode_feed=data[2],
                teach_status=data[3], motion_status=data[4], trajectory_num=data[5],
                fault_bytes=list(data[6:]), fault_code=int.from_bytes(data[6:], "big"))


def _angles(degrees: Sequence[float]) -> dict:
    return dict(joints_deg=list(degrees), joints_rad=[math.radians(v) for v in degrees])


def decode_joint_pair(can_id: int, data: bytes) -> dict:
    """0x2A5/6/7 carry J1–2, J3–4 and J5–6 as signed millidegrees."""
    raw = struct.unpack(">ii", _payload(can_id, data, JOINT_IDS))
    first = 1 + 2 * (can_id - 0x2A5)
    return dict(joint_ids=[first, first + 1], **_angles([v / 1000 for v in raw]))


def decode_joints(frames: Mapping[int, bytes]) -> dict:
    """Return J1–J6 in order. Never substitute zero for a missing pair."""
    _check_frame_ids(frames)
    degrees = []
    for i in JOINT_IDS:
        if i not in frames:
            raise ValueError(f"缺少关节反馈 0x{i:03X}")
        degrees.extend(decode_joint_pair(i, frames[i])["joints_deg"])
    return _angles(degrees)


def decode_gripper_feedback(data: bytes, *, can_id: int = 0x2A8) -> dict:
    """SDK English table gives 0.001 N·m per count (Chinese text says N/m).

    Keep raw effort for verification. Status bits 0–5 are faults, 6 enabled,
    7 homed. Byte 7 is reserved.
    """
    stroke, effort, status, reserved = struct.unpack(">ihBB", _payload(can_id, data, (0x2A8,)))
    return dict(stroke_mm=stroke / 1000, effort_raw=effort, torque_nm=effort / 1000,
                status=status, enabled=bool(status & 0x40), fault_bits=status & 0x3F,
                reserved=reserved)


def decode_motor_feedback(can_id: int, data: bytes) -> dict:
    """Low-speed feedback. Unsampled bus current can also be reported as zero."""
    voltage, driver, motor, status, current = struct.unpack(">HhbBH", _payload(can_id, data, MOTOR_IDS))
    return dict(joint=can_id - 0x260, voltage_v=voltage / 10, driver_temp_c=driver,
                motor_temp_c=motor, status=status, enabled=bool(status & 0x40),
                fault_bits=status & 0xBF, bus_current_a=current / 1000)


def decode_firmware_response(data: bytes, *, can_id: int = 0x4AF) -> str:
    """Printable ASCII fragment only. Preserve internal separators across fields."""
    raw = _payload(can_id, data, (0x4AF,))
    return "".join(chr(b) if 32 <= b <= 126 else " " for b in raw).strip()


def summarize_piper_snapshot(frames: Mapping[int, bytes]) -> dict:
    """Screen one offline snapshot. ready_for_enable never authorizes execution.

    Match agilex_status.inspect_piper's periodic IDs, including pose 0x2A2–4.
    Only presence and length are checked for pose. A mapping cannot establish
    repeated reception, freshness or synchrony. Firmware fragments are optional.
    """
    _check_frame_ids(frames)
    missing = [i for i in REQUIRED_IDS if i not in frames]
    # Validate pose and partial joint groups even when a peer frame is missing.
    for i in range(0x2A2, 0x2A8):
        if i in frames:
            _payload(i, frames[i], (i,))
    status = decode_arm_status(frames[0x2A1]) if 0x2A1 in frames else None
    joints = decode_joints(frames) if all(i in frames for i in JOINT_IDS) else None
    gripper = decode_gripper_feedback(frames[0x2A8]) if 0x2A8 in frames else None
    motors = [decode_motor_feedback(i, frames[i]) for i in MOTOR_IDS if i in frames]
    enabled = [m["joint"] for m in motors if m["enabled"]]
    blockers = []
    if missing:
        blockers.append("缺帧 " + ", ".join(f"0x{i:03X}" for i in missing))
    if status:
        if status["fault_code"]:
            blockers.append(f"故障码 0x{status['fault_code']:04X}")
        # Compare against the observed standby baseline. A different mode or
        # trajectory index is a reason to recheck, not an inferred fault code.
        if any(frames[0x2A1][:6]):
            blockers.append("0x2A1 状态与实测待机基线不符")
    if enabled:
        blockers.append(f"已有使能关节 {enabled}")
    for motor in motors:
        if motor["fault_bits"]:
            blockers.append(f"J{motor['joint']} 驱动器故障或保护")
        if motor["voltage_v"] == 0:
            blockers.append(f"J{motor['joint']} 驱动器电压反馈为零，需复核")
    if joints:
        for i, (v, (lo, hi)) in enumerate(zip(joints["joints_deg"], JOINT_LIMITS_DEG), 1):
            if not lo <= v <= hi:
                blockers.append(f"J{i} 反馈超出调试占位限位")
    if gripper:
        if gripper["enabled"] or gripper["fault_bits"]:
            blockers.append("夹爪已经使能或存在故障")
        if not 0 <= gripper["stroke_mm"] <= MAX_STROKE_MM:
            blockers.append("夹爪反馈超出调试占位范围")
    return dict(status=status, joints=joints, gripper=gripper, motors=motors,
                enabled_joints=enabled, missing_ids=missing, complete=not missing,
                firmware_fragment=decode_firmware_response(frames[0x4AF]) if 0x4AF in frames else None,
                ready_for_enable=not blockers, blockers=blockers,
                warnings=["仅供离线初筛，不能授权使能。", MANUAL_CHECK, STROKE_CHECK])


def _finite(value: float, label: str) -> float:
    if type(value) in (int, float):
        try:
            if math.isfinite(value):
                return float(value)
        except OverflowError:
            pass
    raise ValueError(f"{label} 必须是有限数值")


def _require_size(values: Sequence, size: int, label: str) -> None:
    if (not isinstance(values, Sequence) or isinstance(values, (str, bytes, bytearray))
            or len(values) != size):
        raise ValueError(f"{label} 需要 {size} 项")


def validate_joint_target(joints_deg: Sequence[float], *, current_deg: Sequence[float] = (),
                          limits_deg: Sequence[Sequence[float]] = JOINT_LIMITS_DEG,
                          max_step_deg: float = MAX_STEP_DEG) -> list[float]:
    """Check both poses and absolute per-axis changes, without wrapping or clipping."""
    _require_size(joints_deg, 6, "目标角度")
    _require_size(current_deg, 6, "当前角度 current_deg")
    _require_size(limits_deg, 6, "关节限位")
    step = _finite(max_step_deg, "单步上限")
    if not 0 < step <= MAX_STEP_DEG:
        raise ValueError(f"单步上限须大于 0 且不超过 {MAX_STEP_DEG:g}°")
    target = []
    for i, (goal, now, bounds) in enumerate(zip(joints_deg, current_deg, limits_deg), 1):
        _require_size(bounds, 2, f"J{i} 限位")
        lo, hi = (_finite(v, f"J{i} 限位") for v in bounds)
        goal = _finite(goal, f"J{i} 目标角度")
        now = _finite(now, f"J{i} 当前角度")
        if lo > hi or not (lo <= now <= hi and lo <= goal <= hi):
            raise ValueError(f"J{i} 当前与目标角度都须满足软限位 [{lo}, {hi}]°")
        if abs(goal - now) > step:
            raise ValueError(f"J{i} 单步跳变超过 {step:g}°")
        target.append(goal)
    return target


def validate_gripper_target(stroke_mm: float, *, max_stroke_mm: float = MAX_STROKE_MM) -> float:
    """Allow a tighter commissioning cap. The observed 89.1 mm is feedback only."""
    stroke = _finite(stroke_mm, "夹爪行程")
    cap = _finite(max_stroke_mm, "行程上限")
    if not 0 < cap <= MAX_STROKE_MM or not 0 <= stroke <= cap:
        raise ValueError(f"夹爪行程须在 0 至 {cap:g} mm，上限不得超过 {MAX_STROKE_MM:g} mm。{STROKE_CHECK}")
    return stroke


def _preview_only(execute: bool) -> None:
    if execute is True:
        raise RuntimeError(EXECUTION_BLOCKED)
    if execute is not False:
        raise ValueError("execute 必须是布尔值")


def preview_joint_command(joints_deg: Sequence[float], *, current_deg: Sequence[float] = (),
                          max_step_deg: float = MAX_STEP_DEG, execute: bool = False) -> dict:
    _preview_only(execute)
    target = validate_joint_target(joints_deg, current_deg=current_deg, max_step_deg=max_step_deg)
    return dict(preview_only=True, execute=False, current_deg=list(current_deg),
                max_step_deg=max_step_deg, **_angles(target),
                warnings=["仅预览，使用保守调试占位限位。", MANUAL_CHECK])


def preview_gripper_command(stroke_mm: float, *, execute: bool = False) -> dict:
    _preview_only(execute)
    return dict(preview_only=True, execute=False, stroke_mm=validate_gripper_target(stroke_mm),
                warnings=["仅预览。", STROKE_CHECK, MANUAL_CHECK])


def main() -> None:
    parser = argparse.ArgumentParser(description="PiPER 离线反馈解析与目标预览，无硬件接口")
    commands = parser.add_subparsers(dest="command", required=True)
    status = commands.add_parser("decode-status", help="解析 0x2A1 十六进制数据")
    status.add_argument("data", nargs="+")
    joints = commands.add_parser("preview-joints", help="按 J1 至 J6 顺序填写角度")
    joints.add_argument("joints_deg", type=float, nargs=6)
    joints.add_argument("--current-deg", type=float, nargs=6, required=True, help="当前六轴角度（度）")
    gripper = commands.add_parser("preview-gripper", help="夹爪行程（mm）")
    gripper.add_argument("stroke_mm", type=float)
    for sub in (joints, gripper):
        sub.add_argument("--execute", action="store_true", help="禁止执行，指定此参数将报错")
    args = parser.parse_args()
    try:
        if args.command == "decode-status":
            result = decode_arm_status(bytes.fromhex(" ".join(args.data)))
        elif args.command == "preview-joints":
            result = preview_joint_command(args.joints_deg, current_deg=args.current_deg,
                                           execute=args.execute)
        else:
            result = preview_gripper_command(args.stroke_mm, execute=args.execute)
    except (ValueError, RuntimeError) as exc:
        parser.error(str(exc))
    print(json.dumps(result, ensure_ascii=False, allow_nan=False))


if __name__ == "__main__":
    main()
