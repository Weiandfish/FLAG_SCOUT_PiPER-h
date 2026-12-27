"""Slow, interpolated home routine for AgileX PiPER-H (S-V1.9-1 / V3 protocol) over macOS gs_usb.

Protocol verified directly against official agilexrobotics/piper_sdk
(piper_msgs/msg_v3 + protocol_v3/piper_protocol_v3.py + demo/V3/piper_ctrl_go_zero.py):
  - 0x471 Enable/Disable: [motor_num (7=all), flag (0x02=enable, 0x01=disable), 0,0,0,0,0,0]
  - 0x151 MotionCtrl_2:   [ctrl_mode (0x01=CAN), move_mode (0x01=MOVE_J), spd_pct, is_mit (0x00), res, install, 0, 0]
  - 0x155 JointCtrl 1-2:  big-endian signed int32, unit 0.001 deg
  - 0x156 JointCtrl 3-4:  big-endian signed int32, unit 0.001 deg
  - 0x157 JointCtrl 5-6:  big-endian signed int32, unit 0.001 deg

Does NOT touch the gripper (0x159) to avoid accidental pinching or dropping.
Default is --dry-run (strictly read-only preview). Pass --execute to move.
"""

from __future__ import annotations

import argparse
from collections import Counter
import math
import struct
import time

PIPER_SERIAL = "002D00194548570320353731"
PIPER_BITRATE = 1_000_000
HOME_DEG = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

# Official PiPER-H motion envelope (verified from manufacturer specs; keep conservative margins).
PIPER_H_SOFT_RANGE_DEG = [
    (-154.0, 154.0),  # J1
    (-5.0, 195.0),    # J2 (slight negative tolerance for unpowered gravity sag near 0)
    (-175.0, 5.0),    # J3 (slight positive tolerance for unpowered gravity sag near 0)
    (-127.0, 127.0),  # J4
    (-90.0, 90.0),    # J5
    (-170.0, 170.0),  # J6
]


def pack_enable_frame(enable: bool, motor_num: int = 7) -> tuple[int, bytes]:
    flag = 0x02 if enable else 0x01
    return 0x471, bytes([motor_num, flag, 0, 0, 0, 0, 0, 0])


def pack_motion_ctrl_2(speed_pct: int, *, ctrl_mode: int = 0x01, move_mode: int = 0x01) -> tuple[int, bytes]:
    if not (1 <= speed_pct <= 30):
        raise ValueError("慢速回零 speed_pct 限制在 1~30 之间")
    return 0x151, bytes([ctrl_mode, move_mode, speed_pct, 0x00, 0x00, 0x00, 0x00, 0x00])


def pack_joint_ctrl_frames(angles_deg: list[float]) -> list[tuple[int, bytes]]:
    if len(angles_deg) != 6 or not all(math.isfinite(a) for a in angles_deg):
        raise ValueError("需要 6 个有限关节角度（度）")
    mdeg = [round(a * 1000.0) for a in angles_deg]
    return [
        (0x155, struct.pack(">ii", mdeg[0], mdeg[1])),
        (0x156, struct.pack(">ii", mdeg[2], mdeg[3])),
        (0x157, struct.pack(">ii", mdeg[4], mdeg[5])),
    ]


def smoothstep(t: float) -> float:
    """Minimum-jerk quintic smoothstep on [0, 1]."""
    x = max(0.0, min(1.0, t))
    return x * x * x * (x * (x * 6.0 - 15.0) + 10.0)


def interpolate_joints(start_deg: list[float], target_deg: list[float], progress: float) -> list[float]:
    s = smoothstep(progress)
    return [a + (b - a) * s for a, b in zip(start_deg, target_deg)]


def _send_frame(device, can_id: int, data: bytes) -> None:
    if len(data) != 8:
        raise ValueError("CAN 数据长度必须为 8")
    pkt = struct.pack("<2I12B", 0, can_id, 8, 0, 0, 0, *data)
    device.write(0x02, pkt, timeout=200)


def _drain_frames(device, frames: dict[int, bytes], counts: Counter, duration_s: float) -> None:
    """Drain RX + TX-echo frames continuously to prevent candleLight TX FIFO stall."""
    from usb.core import USBTimeoutError

    end = time.monotonic() + duration_s
    while True:
        try:
            raw = bytes(device.read(0x81, 64, timeout=5))
        except USBTimeoutError:
            if time.monotonic() >= end:
                break
            continue
        if len(raw) >= 20:
            echo, ident, length, channel = struct.unpack_from("<IIBB", raw)
            if echo == 0xFFFFFFFF and ident <= 0x7FF and length == 8 and channel == 0:
                frames[ident] = raw[12:20]
                counts[ident] += 1
        if time.monotonic() >= end:
            # One extra quick flush pass for any queued TX echoes.
            for _ in range(16):
                try:
                    raw = bytes(device.read(0x81, 64, timeout=1))
                except USBTimeoutError:
                    break
                if len(raw) >= 20:
                    echo, ident, length, channel = struct.unpack_from("<IIBB", raw)
                    if echo == 0xFFFFFFFF and ident <= 0x7FF and length == 8 and channel == 0:
                        frames[ident] = raw[12:20]
                        counts[ident] += 1
            break


def _parse_snapshot(frames: dict[int, bytes]) -> tuple[dict, list[float], list[int]]:
    status = frames[0x2A1]
    angles = [v / 1000.0 for i in (0x2A5, 0x2A6, 0x2A7) for v in struct.unpack(">ii", frames[i])]
    enabled = [i - 0x260 for i in range(0x261, 0x267) if frames[i][5] & 0x40]
    info = {
        "ctrl_mode": status[0],
        "arm_status": status[1],
        "move_mode": status[2],
        "teach_status": status[3],
        "error_code": int.from_bytes(status[6:8], "big"),
        "stroke_mm": struct.unpack_from(">i", frames[0x2A8])[0] / 1000.0,
    }
    return info, angles, enabled


def run_go_home(
    *,
    target_deg: list[float],
    duration_s: float,
    speed_pct: int,
    execute: bool,
    max_track_err_deg: float,
    disable_at_end: bool,
) -> int:
    from gs_usb.gs_usb import GsUsb
    from usb.util import claim_interface, dispose_resources

    if not (2.0 <= duration_s <= 30.0):
        raise ValueError("duration_s 必须在 2.0~30.0 秒之间")
    if not (1 <= speed_pct <= 30):
        raise ValueError("speed_pct 必须在 1~30 之间")
    for idx, (val, (lo, hi)) in enumerate(zip(target_deg, PIPER_H_SOFT_RANGE_DEG), start=1):
        if not (lo <= val <= hi):
            raise ValueError(f"目标 J{idx}={val}° 超出 PiPER-H 范围 [{lo}, {hi}]")

    adapters = {a.serial_number: a for a in GsUsb.scan()}
    if PIPER_SERIAL not in adapters:
        raise RuntimeError(f"未找到 PiPER USB-CAN 适配器 {PIPER_SERIAL}")

    adapter = adapters[PIPER_SERIAL]
    device = adapter.gs_usb
    claim_interface(device, 0)
    reset = struct.pack("<II", 0, 0)
    frames: dict[int, bytes] = {}
    counts: Counter = Counter()

    try:
        device.ctrl_transfer(0x41, 2, 0, 0, reset)
        device.ctrl_transfer(0x41, 0, 0, 0, struct.pack("<I", 0xBEEF))
        if not adapter.set_bitrate(PIPER_BITRATE):
            raise RuntimeError("适配器不支持 1 Mbit/s")
        # Normal mode (listen + ACK; only send data frames if --execute is set).
        device.ctrl_transfer(0x41, 2, 0, 0, struct.pack("<II", 1, 0))
        _drain_frames(device, frames, counts, 0.5)

        required = [0x2A1, 0x2A5, 0x2A6, 0x2A7, 0x2A8, *range(0x261, 0x267)]
        missing = [hex(i) for i in required if i not in frames]
        if missing:
            raise RuntimeError(f"PiPER 反馈不完整，缺少: {missing}")

        info, start_deg, enabled = _parse_snapshot(frames)
        print(f"当前状态: ctrl_mode=0x{info['ctrl_mode']:02X} status=0x{info['arm_status']:02X} "
              f"err=0x{info['error_code']:04X} enabled={enabled} gripper={info['stroke_mm']:.1f} mm")
        print(f"当前角度(°): {[round(x, 3) for x in start_deg]}")
        print(f"目标角度(°): {[round(x, 3) for x in target_deg]}  时长={duration_s:.1f}s  速度={speed_pct}%")

        if info["error_code"] != 0:
            raise RuntimeError(f"机械臂存在故障 0x{info['error_code']:04X}，已中止")
        if info["teach_status"] != 0:
            raise RuntimeError(f"机械臂处于示教状态 0x{info['teach_status']:02X}，已中止")

        for idx, (val, (lo, hi)) in enumerate(zip(start_deg, PIPER_H_SOFT_RANGE_DEG), start=1):
            if not (lo <= val <= hi):
                raise RuntimeError(f"当前 J{idx}={val:.3f}° 超出允许范围 [{lo}, {hi}]，已中止")

        if not execute:
            print("[DRY-RUN] 未使能、未发送任何运动帧。示例命令预览：")
            en_id, en_data = pack_enable_frame(True)
            md_id, md_data = pack_motion_ctrl_2(speed_pct)
            print(f"  0x{en_id:03X}: {en_data.hex(' ')}")
            print(f"  0x{md_id:03X}: {md_data.hex(' ')}")
            for cid, data in pack_joint_ctrl_frames(target_deg):
                print(f"  0x{cid:03X}: {data.hex(' ')}")
            return 0

        # Step 1: Enable all joints (motor_num=7, flag=0x02) and confirm 6 joints enabled.
        print("Step 1/4: 使能 6 轴电机...")
        en_id, en_data = pack_enable_frame(True)
        deadline = time.monotonic() + 2.5
        while True:
            _send_frame(device, en_id, en_data)
            _drain_frames(device, frames, counts, 0.05)
            info, cur_deg, enabled = _parse_snapshot(frames)
            if info["error_code"] != 0:
                raise RuntimeError(f"使能期间出现故障 0x{info['error_code']:04X}")
            if len(enabled) == 6:
                break
            if time.monotonic() > deadline:
                raise RuntimeError(f"使能超时，当前已使能关节: {enabled}")
        print(f"  已使能全部 6 轴 {enabled}，当前角度={[round(x, 3) for x in cur_deg]}")

        # Refresh start position to actual post-enable pose (avoid any step jump).
        start_deg = list(cur_deg)

        # Step 2: Switch to CAN MOVE_J at slow speed and hold current pose for 0.3 s.
        print(f"Step 2/4: 切换 CAN MOVE_J（速度 {speed_pct}%）并锁定当前位置...")
        md_id, md_data = pack_motion_ctrl_2(speed_pct)
        _send_frame(device, md_id, md_data)
        _drain_frames(device, frames, counts, 0.005)
        for _ in range(6):
            for cid, data in pack_joint_ctrl_frames(start_deg):
                _send_frame(device, cid, data)
                _drain_frames(device, frames, counts, 0.002)
            _drain_frames(device, frames, counts, 0.04)

        # Step 3: Smoothly interpolate over duration_s at ~25 Hz (drain echoes between frames).
        print(f"Step 3/4: 平滑插值缓慢回零（{duration_s:.1f}s）...")
        t0 = time.monotonic()
        next_log = 0.0
        step_idx = 0
        while True:
            elapsed = time.monotonic() - t0
            progress = min(1.0, elapsed / duration_s)
            cmd_deg = interpolate_joints(start_deg, target_deg, progress)
            # Refresh mode frame periodically so controller stays synced.
            if step_idx % 12 == 0:
                _send_frame(device, md_id, md_data)
                _drain_frames(device, frames, counts, 0.003)
            for cid, data in pack_joint_ctrl_frames(cmd_deg):
                _send_frame(device, cid, data)
                _drain_frames(device, frames, counts, 0.002)
            _drain_frames(device, frames, counts, 0.030)
            step_idx += 1

            info, cur_deg, enabled = _parse_snapshot(frames)
            if info["error_code"] != 0:
                raise RuntimeError(f"回零途中出现故障 0x{info['error_code']:04X}，立即停止发令")
            errs = [abs(c - t) for c, t in zip(cur_deg, cmd_deg)]
            max_err = max(errs)
            if elapsed >= next_log or progress >= 1.0:
                print(f"  t={elapsed:4.1f}s ({progress*100:5.1f}%) "
                      f"cmd={[round(x, 1) for x in cmd_deg]} "
                      f"cur={[round(x, 1) for x in cur_deg]} max_err={max_err:.1f}°")
                next_log += 1.0
            if max_err > max_track_err_deg:
                raise RuntimeError(f"跟踪误差 {max_err:.1f}° 超过阈值 {max_track_err_deg:.1f}°，立即停止发令")
            if progress >= 1.0:
                break

        # Step 4: Settle at target for up to 2.0 s.
        print("Step 4/4: 到达目标位保持并等待收敛...")
        settle_end = time.monotonic() + 2.5
        final_err = 999.0
        while time.monotonic() < settle_end:
            for cid, data in pack_joint_ctrl_frames(target_deg):
                _send_frame(device, cid, data)
                _drain_frames(device, frames, counts, 0.002)
            _drain_frames(device, frames, counts, 0.035)
            info, cur_deg, enabled = _parse_snapshot(frames)
            if info["error_code"] != 0:
                raise RuntimeError(f"收敛阶段故障 0x{info['error_code']:04X}")
            final_err = max(abs(c - t) for c, t in zip(cur_deg, target_deg))
            if final_err < 1.0:
                break

        print(f"完成! 最终角度(°): {[round(x, 3) for x in cur_deg]}  最大偏差: {final_err:.3f}°  故障: 0x{info['error_code']:04X}")
        if disable_at_end:
            dis_id, dis_data = pack_enable_frame(False)
            _send_frame(device, dis_id, dis_data)
            _drain_frames(device, frames, counts, 0.2)
            print("已按参数请求失能。")
        return 0
    except KeyboardInterrupt:
        print("\n收到 Ctrl+C：已停止继续发令（保留使能避免突然坠落；如需泄力请人工托住后失能）。")
        return 130
    finally:
        try:
            device.ctrl_transfer(0x41, 2, 0, 0, reset)
        finally:
            dispose_resources(device)


def main() -> None:
    parser = argparse.ArgumentParser(description="PiPER-H (S-V1.9-1) 缓慢平滑回零（默认仅预览）")
    parser.add_argument("--duration", type=float, default=8.0, help="插值时长（秒，2~30）")
    parser.add_argument("--speed", type=int, default=15, help="MOVE_J 速度百分比（1~30）")
    parser.add_argument("--max-err", type=float, default=35.0, help="允许最大实时跟踪偏差（度）")
    parser.add_argument("--target", type=str, default="0,0,0,0,0,0", help="逗号分隔 6 个目标角度（度）")
    parser.add_argument("--disable-at-end", action="store_true", help="完成后失能（默认保持使能悬停）")
    parser.add_argument("--execute", action="store_true", help="真正使能并缓慢运动")
    args = parser.parse_args()

    target_deg = [float(x.strip()) for x in args.target.split(",")]
    raise SystemExit(
        run_go_home(
            target_deg=target_deg,
            duration_s=args.duration,
            speed_pct=args.speed,
            execute=args.execute,
            max_track_err_deg=args.max_err,
            disable_at_end=args.disable_at_end,
        )
    )


if __name__ == "__main__":
    main()
