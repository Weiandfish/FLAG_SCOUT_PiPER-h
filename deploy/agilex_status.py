"""Inspect this rig's candleLight adapters on macOS. No outgoing CAN data frames."""

import argparse
from collections import Counter
import json
import math
import struct
import time

if __package__:
    from .scout_mini import can_ready
else:
    from scout_mini import can_ready


# Adapter serial numbers, not robot serial numbers. Never select by enumeration order.
SCOUT = "0049003E4548570120353731"
PIPER = "002D00194548570320353731"
SCOUT_MOTORS = (*range(0x251, 0x255), *range(0x261, 0x265))
PIPER_MOTORS = range(0x261, 0x267)
PIPER_STATUS = range(0x2A1, 0x2A9)

# AgileX SCOUT MINI User Manual V2.0.1 (2023.08), tables 3.1–3.3, 3.7–3.9.
# https://www.agilex-italia.it/wp-content/uploads/2024/02/SCOUT_MINI_E-BOOK.pdf#page=19
FAULT_NAMES = (
    "低压故障", "低压警告", "遥控信号丢失保护", "驱动器1通信故障",
    "驱动器2通信故障", "驱动器3通信故障", "驱动器4通信故障",
)


def _payload(data):
    if not isinstance(data, (bytes, bytearray, memoryview)) or memoryview(data).nbytes != 8:
        raise ValueError("反馈帧须为 8 字节")
    return bytes(data)


def decode_scout_status(data):
    """0x211. Byte 4 is reserved. Keep it in the legacy 16-bit error
    word so unexpected high bits block readiness without assigning meanings.
    """
    state, mode, voltage, fault, _, count = struct.unpack(">BBHHBB", _payload(data))
    return {
        "vehicle_state": state, "control_mode": mode,
        "battery_voltage_v": voltage / 10, "error_code": fault,
        "fault_bits": [FAULT_NAMES[i] if i < len(FAULT_NAMES) else f"bit_{i}"
                       for i in range(16) if fault & (1 << i)],
        "counter": count,
    }


def decode_scout_motion(data):
    """0x221, m/s and rad/s. Table 3.3 reserves bytes 4–7, no confirmed Omni vy."""
    vx, wz, tail = struct.unpack(">hh4s", _payload(data))
    return {"vx": vx / 1000, "wz": wz / 1000, "reserved_hex": tail.hex(" ")}


def decode_scout_motor_frame(can_id, data):
    """SCOUT only. Big-endian per tables 3.7/3.8, no assumed encoder or wheel mapping."""
    if type(can_id) is not int:
        raise ValueError("CAN ID 必须为整数")
    data = _payload(data)
    if can_id in range(0x251, 0x255):
        rpm, current, tail = struct.unpack(">hh4s", data)
        return {"motor_id": can_id - 0x250, "rpm": rpm, "current_a": current / 10,
                "reserved_hex": tail.hex(" ")}
    if can_id in range(0x261, 0x265):
        voltage, driver, motor, flags, tail = struct.unpack(">HhbB2s", data)
        return {"motor_id": can_id - 0x260, "driver_voltage_v": voltage / 10,
                "driver_temperature_c": driver, "motor_temperature_c": motor,
                "driver_status": flags, "reserved_hex": tail.hex(" ")}
    raise ValueError("未知 SCOUT MINI 电机反馈 ID")


def decode_piper_frame(can_id, data):
    """PiPER bus only. Preserve raw bytes for fields outside the original diagnostics."""
    if type(can_id) is not int:
        raise ValueError("CAN ID 必须为整数")
    data = _payload(data)
    result = {"raw_hex": data.hex(" ")}
    if can_id in PIPER_MOTORS:
        result.update(joint=can_id - 0x260, enabled=bool(data[5] & 0x40))
    elif can_id == 0x2A1:
        result.update(control_mode=data[0], status=data[1], error_code=int.from_bytes(data[6:], "big"))
    elif can_id in range(0x2A5, 0x2A8):
        result["angles_deg"] = [v / 1000 for v in struct.unpack(">ii", data)]
    elif can_id == 0x2A8:
        result["stroke_mm"] = struct.unpack_from(">i", data)[0] / 1000
    elif can_id not in PIPER_STATUS:
        raise ValueError("未知 PiPER 反馈 ID")
    return result


def receive(adapter, bitrate, duration, *, silent=True):
    """Configure only the USB adapter. Read classic CAN frames without timestamps."""
    from usb.core import USBTimeoutError
    from usb.util import claim_interface, dispose_resources

    if not silent and (bitrate != 1_000_000 or adapter.serial_number != PIPER):
        raise RuntimeError("仅允许已登记的 PiPER 适配器使用 CAN 应答")
    device = adapter.gs_usb
    caps = adapter.device_capability
    if not caps.feature & 1 or caps.fclk_can != 48_000_000:
        raise RuntimeError("适配器与已验证的 candleLight 配置不符")
    claim_interface(device, 0)
    reset = struct.pack("<II", 0, 0)
    frames, counts, last = {}, Counter(), {}
    try:
        device.ctrl_transfer(0x41, 2, 0, 0, reset)
        device.ctrl_transfer(0x41, 0, 0, 0, struct.pack("<I", 0xBEEF))
        if not adapter.set_bitrate(bitrate):
            raise RuntimeError("适配器不支持所需速率")
        device.ctrl_transfer(0x41, 2, 0, 0, struct.pack("<II", 1, int(silent)))
        end = time.monotonic() + duration
        while time.monotonic() < end:
            try:
                raw = bytes(device.read(0x81, 64, timeout=40))
            except USBTimeoutError:
                continue
            if len(raw) < 20:
                continue
            echo, ident, length, channel = struct.unpack_from("<IIBB", raw)
            if echo == 0xFFFFFFFF and ident <= 0x7FF and length == 8 and channel == 0:
                frames[ident] = raw[12:20]
                counts[ident] += 1
                last[ident] = time.monotonic()
        # A burst at the start of a sample must not look current after a disconnect.
        if bitrate == 500_000:
            now = time.monotonic()
            for ident, age_limit in ((0x211, 0.45), (0x221, 0.1)):
                if ident in last and now - last[ident] > age_limit:
                    raise RuntimeError(f"SCOUT 0x{ident:X} 反馈已过期")
    finally:
        try:
            device.ctrl_transfer(0x41, 2, 0, 0, reset)
        finally:
            dispose_resources(device)
    return frames, counts


def inspect_scout(adapter):
    frames, counts = receive(adapter, 500_000, 1.2, silent=True)
    if counts[0x211] < 2 or counts[0x221] < 2:
        raise RuntimeError("未收到连续 SCOUT 状态与速度帧，请核对供电、接线和适配器")
    status = decode_scout_status(frames[0x211])
    return {
        **status, "can_ready": can_ready(status),
        "motion": decode_scout_motion(frames[0x221]),
        "motors": {f"0x{i:X}": decode_scout_motor_frame(i, frames[i])
                   for i in SCOUT_MOTORS if i in frames},
        "raw_211": frames[0x211].hex(" "), "count_211": counts[0x211],
        "count_221": counts[0x221],
    }


def inspect_piper(adapter, *, ack=False):
    # On an isolated bus the arm may repeat a single frame until acknowledged.
    # Only enable the legacy ACK after explicit opt-in and silent identification.
    if ack:
        _, probe = receive(adapter, 1_000_000, 0.15, silent=True)
        if not any(probe[i] >= 3 for i in PIPER_STATUS):
            raise RuntimeError("未识别到 PiPER 周期帧，未开启 CAN 应答")
    frames, counts = receive(adapter, 1_000_000, 0.7, silent=not ack)
    ids = (*PIPER_MOTORS, *PIPER_STATUS)
    if any(counts[i] < 2 for i in ids):
        raise RuntimeError("PiPER 反馈不完整，暂不能判断各轴状态" +
                           ("，静默监听时可能缺少 CAN 应答，原应答模式需显式 --piper-ack"
                            if not ack else ""))
    decoded = {i: decode_piper_frame(i, frames[i]) for i in ids}
    return {
        **decoded[0x2A1], "count_2a1": counts[0x2A1],
        "enabled_joints": [decoded[i]["joint"] for i in PIPER_MOTORS if decoded[i]["enabled"]],
        "angles_deg": [a for i in range(0x2A5, 0x2A8) for a in decoded[i]["angles_deg"]],
        "stroke_mm": decoded[0x2A8]["stroke_mm"],
        "frames": {f"0x{i:X}": decoded[i] for i in ids},
    }


def _print_result(name, result):
    print(name, result["serial"])
    if "error" in result:
        print("读取失败，" + result["error"])
        return
    mode, fault = result["control_mode"], result["error_code"]
    if name == "piper":
        print(f"0x2A1 × {result['count_2a1']}  {result['raw_hex']}")
        print(f"控制模式 0x{mode:02X}，状态 0x{result['status']:02X}，故障 0x{fault:04x}，"
              f"已使能关节 {result['enabled_joints']}，夹爪行程 {result['stroke_mm']:g} mm")
        print(f"J1 至 J6 角度（°） {result['angles_deg']}")
        return
    mode_name = {0: "待机", 1: "CAN", 3: "遥控"}.get(mode, "未知")
    motion = result["motion"]
    print(f"0x211 × {result['count_211']}  {result['raw_211']}")
    print(f"状态 0x{result['vehicle_state']:02X}，{mode_name}模式 0x{mode:02X}，"
          f"故障 0x{fault:04X}，{result['battery_voltage_v']:.1f} V，"
          f"前向 {motion['vx']:g} m/s，角速度 {motion['wz']:g} rad/s")
    if fault:
        print("、".join(result["fault_bits"]) + ("，检查遥控器开机与对频状态" if fault & 4 else ""))
    if not result["can_ready"]:
        print("当前不满足 CAN 运动条件")


def _scan():
    from gs_usb.gs_usb import GsUsb

    return list(GsUsb.scan())


def _sample(args):
    results = {}
    try:
        adapters = [(a.serial_number, a) for a in _scan()]
    except (ImportError, OSError, RuntimeError, ValueError) as exc:
        return {"error": f"USB-CAN 扫描失败，{exc}"}
    for name, serial in (("scout", SCOUT), ("piper", PIPER)):
        if args.target not in ("both", name):
            continue
        result = results[name] = {"serial": serial}
        matches = [a for s, a in adapters if s == serial]
        if len(matches) != 1:
            result["error"] = "适配器序列号重复" if matches else "找不到已登记的 USB-CAN 适配器"
            continue
        try:
            if name == "scout":
                result.update(inspect_scout(matches[0]))
            else:
                result.update(inspect_piper(matches[0], ack=args.piper_ack))
            result["sample_end_unix_s"] = time.time()
        except (OSError, RuntimeError, ValueError) as exc:
            result["error"] = str(exc)
    return results


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("target", choices=("both", "scout", "piper"), nargs="?", default="both")
    parser.add_argument("--watch", action="store_true", help="重复采样，Ctrl+C 退出")
    parser.add_argument("--interval", type=float, default=1.0, help="两次采样之间的等待秒数")
    parser.add_argument("--json", action="store_true", help="每次采样输出一行 JSON")
    parser.add_argument("--piper-ack", action="store_true", help="仅 PiPER 静默识别后允许硬件 ACK")
    args = parser.parse_args(argv)
    if not math.isfinite(args.interval) or args.interval <= 0:
        parser.error("--interval 必须为有限正数")
    if args.piper_ack and args.target == "scout":
        parser.error("--piper-ack 仅适用于 piper 或 both")
    return args


def main(argv=None):
    args = parse_args(argv)
    try:
        while True:
            results = _sample(args)
            if args.json:
                print(json.dumps(results, ensure_ascii=False, allow_nan=False), flush=True)
            elif "error" in results:
                print(results["error"], flush=True)
            else:
                for name, result in results.items():
                    _print_result(name, result)
            if not args.watch:
                if "error" in results or any("error" in r for r in results.values()):
                    raise SystemExit(1)
                return
            time.sleep(args.interval)
    except KeyboardInterrupt:
        raise SystemExit(130) from None


if __name__ == "__main__":
    main()
