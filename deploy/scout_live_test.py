"""Safe, bounded SCOUT MINI CAN Protocol V2 live commissioning test over macOS gs_usb.

Frame layout verified directly from official agilexrobotics/ugv_sdk
(src/protocol_v2/agilex_protocol_v2.h & agilex_msg_parser_v2.c):
  - 0x421 ControlModeConfig: [mode (0x01=CAN, 0x00=Standby), 0,0,0,0,0,0,0]
  - 0x111 MotionCommand:     big-endian >hhhh (vx mm/s, wz mrad/s, vy mm/s, steer mrad)
  - 0x211 SystemState:       [state, mode, volt_hi, volt_lo, err_hi, err_lo, 0, count]
  - 0x221 MotionState:       big-endian >hhhh (vx mm/s, wz mrad/s, vy mm/s, steer mrad)

Strictly standard wheels only (vy=0). Always sends zero velocity & returns to standby on exit.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import struct
import time

from deploy.robot_studio.live_piper import CandleLight, _USB_LOCK

SCOUT_SERIAL = "0049003E4548570120353731"
SCOUT_BITRATE = 500_000
OUT_PATH = Path("reports/runs/live/scout_mini_live_test_20261227.json")


def pack_mode_frame(mode: int) -> tuple[int, bytes]:
    return 0x421, bytes([mode, 0, 0, 0, 0, 0, 0, 0])


def pack_motion_frame(vx: float = 0.0, wz: float = 0.0, vy: float = 0.0) -> tuple[int, bytes]:
    return 0x111, struct.pack(">hhhh", round(vx * 1000), round(wz * 1000), round(vy * 1000), 0)


class ScoutTester:
    def __init__(self):
        self.bus = None
        self.frames: dict[int, bytes] = {}

    def connect(self):
        self.bus = CandleLight.connect(SCOUT_SERIAL, SCOUT_BITRATE, silent=False)
        self.wait_rx(0.5)
        return self

    def close(self):
        if self.bus:
            self.bus.close()
            self.bus = None

    def _rx(self, ident: int, data: bytes):
        self.frames[ident] = data

    def wait_rx(self, duration_s: float):
        end = time.monotonic() + duration_s
        while time.monotonic() < end:
            self.bus.drain(self._rx, 0.005)
            time.sleep(0.001)

    def send(self, frame: tuple[int, bytes]):
        ident, data = frame
        pkt = struct.pack("<IIB3x8s", 0, ident, 8, data)
        n = self.bus.device.write(0x02, pkt, timeout=150)
        if n is not None and n != len(pkt):
            raise OSError("incomplete USB-CAN write")
        self.bus.drain(self._rx, 0.003)

    def state(self) -> dict:
        s = self.frames[0x211]
        m = self.frames[0x221]
        v_state, mode, volt, err = struct.unpack_from(">BBHH", s)
        vx, wz, vy, _ = struct.unpack_from(">hhhh", m)
        return dict(
            t=time.monotonic(),
            vehicle_state=v_state,
            control_mode=mode,
            voltage_v=volt / 10.0,
            error_code=err,
            vx=vx / 1000.0,
            wz=wz / 1000.0,
            vy=vy / 1000.0,
        )

    def zero_stop(self, hold_s: float = 0.5):
        end = time.monotonic() + hold_s
        while time.monotonic() < end:
            self.send(pack_motion_frame(0.0, 0.0, 0.0))
            self.wait_rx(0.02)

    def run_pulse(self, label: str, vx: float, wz: float, duration_s: float) -> dict:
        st0 = self.state()
        if st0["error_code"] != 0:
            raise RuntimeError(f"底盘故障 0x{st0['error_code']:04X}，中止")
        trace = []
        t0 = time.monotonic()
        while time.monotonic() - t0 < duration_s:
            self.send(pack_motion_frame(vx, wz, 0.0))
            self.wait_rx(0.02)
            st = self.state()
            if st["error_code"] != 0:
                self.zero_stop(0.3)
                raise RuntimeError(f"{label} 途中底盘故障 0x{st['error_code']:04X}")
            trace.append(dict(t=round(st["t"] - t0, 3), vx=st["vx"], wz=st["wz"], vy=st["vy"]))
        # Brake / settle
        t_stop = time.monotonic()
        stop_trace = []
        while time.monotonic() - t_stop < 0.6:
            self.send(pack_motion_frame(0.0, 0.0, 0.0))
            self.wait_rx(0.02)
            st = self.state()
            stop_trace.append(dict(t=round(st["t"] - t_stop, 3), vx=st["vx"], wz=st["wz"]))
        peak_vx = max((abs(p["vx"]) for p in trace), default=0.0)
        peak_wz = max((abs(p["wz"]) for p in trace), default=0.0)
        end_vx = stop_trace[-1]["vx"] if stop_trace else 0.0
        end_wz = stop_trace[-1]["wz"] if stop_trace else 0.0
        return dict(
            label=label, cmd_vx=vx, cmd_wz=wz, duration_s=duration_s,
            peak_vx=round(peak_vx, 3), peak_wz=round(peak_wz, 3),
            end_vx=round(end_vx, 3), end_wz=round(end_wz, 3),
            trace_samples=len(trace),
            max_err_code=0,
        )


def main():
    parser = argparse.ArgumentParser(description="SCOUT MINI safe low-speed live test")
    parser.add_argument("--execute", action="store_true", help="Send real low-speed commands")
    parser.add_argument("--vx", type=float, default=0.10, help="Linear speed m/s (<=0.15)")
    parser.add_argument("--wz", type=float, default=0.30, help="Yaw speed rad/s (<=0.40)")
    parser.add_argument("--seconds", type=float, default=0.6, help="Pulse duration s (<=1.0)")
    args = parser.parse_args()

    if not (0.02 <= args.vx <= 0.15 and 0.05 <= args.wz <= 0.40 and 0.2 <= args.seconds <= 1.0):
        raise SystemExit("安全限幅：vx ∈ [0.02,0.15], wz ∈ [0.05,0.40], seconds ∈ [0.2,1.0]")

    tester = ScoutTester()
    results = {"tests": []}
    with _USB_LOCK:
        try:
            tester.connect()
            st = tester.state()
            print(f"初始状态: state={st['vehicle_state']} mode={st['control_mode']} err=0x{st['error_code']:04X} "
                  f"V={st['voltage_v']:.1f} vx={st['vx']} wz={st['wz']} vy={st['vy']}")
            results["initial"] = st
            if st["error_code"] != 0:
                raise RuntimeError(f"底盘存在故障 0x{st['error_code']:04X}，禁止运动")
            if not args.execute:
                print("[DRY-RUN] 未切换模式、未发送运动帧。")
                return

            print("Step 1/3: 切换到 CAN 控制模式 (0x421 -> 0x01)...")
            deadline = time.monotonic() + 1.5
            while time.monotonic() < deadline:
                tester.send(pack_mode_frame(0x01))
                tester.send(pack_motion_frame(0.0, 0.0, 0.0))
                tester.wait_rx(0.04)
                st = tester.state()
                if st["control_mode"] == 1:
                    break
            print(f"  切换后 mode={st['control_mode']} state={st['vehicle_state']} err=0x{st['error_code']:04X}")
            if st["control_mode"] != 1:
                raise RuntimeError("底盘未进入 CAN 控制模式 (请检查遥控器 SWB 是否允许接管)")

            print("Step 2/3: 低速脉冲测试 (前进 / 后退 / 原地左转 / 原地右转)...")
            for label, vx, wz in [
                ("forward", args.vx, 0.0),
                ("backward", -args.vx, 0.0),
                ("turn_left", 0.0, args.wz),
                ("turn_right", 0.0, -args.wz),
            ]:
                r = tester.run_pulse(label, vx, wz, args.seconds)
                results["tests"].append(r)
                print(f"  {label:10s} cmd=({vx:+.2f}, {wz:+.2f}) -> "
                      f"peak_vx={r['peak_vx']:.3f} m/s  peak_wz={r['peak_wz']:.3f} rad/s  "
                      f"stop=({r['end_vx']:.3f}, {r['end_wz']:.3f})")
        finally:
            try:
                if tester.bus:
                    print("Step 3/3: 零速停车并切回待机模式 (0x421 -> 0x00)...")
                    tester.zero_stop(0.35)
                    tester.send(pack_mode_frame(0x00))
                    tester.wait_rx(0.15)
                    st_end = tester.state()
                    results["final"] = st_end
                    print(f"  结束状态: mode={st_end['control_mode']} err=0x{st_end['error_code']:04X} "
                          f"vx={st_end['vx']} wz={st_end['wz']} V={st_end['voltage_v']:.1f}")
            except Exception as exc:
                print(f"  收尾提醒: {exc}")
            tester.close()

    OUT_PATH.parent.mkdir(parents=True, exist_ok=True)
    OUT_PATH.write_text(json.dumps(results, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"\n已保存实测报告：{OUT_PATH}")


if __name__ == "__main__":
    main()
