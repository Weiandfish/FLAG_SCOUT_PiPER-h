"""Real-hardware end-effector position (MOVE_P/MOVE_L) & MIT force-control tuning for PiPER-H.

Protocol verified against official agilexrobotics/piper_sdk V3 (S-V1.9-1):
  - 0x151 MotionCtrl_2: [ctrl_mode=0x01, move_mode (0x00=P, 0x01=J, 0x02=L, 0x06=M), spd_pct, is_mit]
  - 0x152/0x153/0x154:  Cartesian pose (X,Y,Z in 0.001 mm, RX,RY,RZ in 0.001 deg, big-endian int32)
  - 0x155/0x156/0x157:  Joint ctrl (0.001 deg, big-endian int32)
  - 0x15A-0x15F:        V3 12-bit no-CRC MIT frames (reuses kinematics.pack_mit_v3_frame)
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import struct
import time

from deploy import piper_go_home as home
from deploy.robot_studio.kinematics import (
    decode_native_end_pose,
    decode_native_ik_joints,
    estimate_gravity_compensation_nm,
    pack_cartesian_ctrl_frames,
    pack_mit_v3_frame,
)
from deploy.robot_studio.live_piper import (
    CandleLight,
    DEFAULT_DRAG_PARAMS,
    _DEFAULT_COULOMB_NM,
    _DEFAULT_VISCOUS_NM_S,
    _GRAV_SCALE,
    _JOINT_TORQUE_CAP_NM,
    _KD_SCALE,
    _MIN_WIRE_KD,
    _MOTORS,
    _USB_LOCK,
)

# Empirically measured on this PiPER-H (2026-12-27): J1-J3 have ~26x higher torque/gain scale than J4-J6.
GOLDEN_GRAV_GAINS = DEFAULT_DRAG_PARAMS["grav_gains"]
OUT_PATH = Path("reports/runs/live/piper_h_ee_force_tune_20261227.json")


class PiperTuner:
    def __init__(self):
        self.bus = None
        self.frames: dict[int, bytes] = {}
        self.seen: dict[int, float] = {}

    def connect(self):
        self.bus = CandleLight.connect(home.PIPER_SERIAL, home.PIPER_BITRATE, silent=False)
        self.wait_rx(0.6)
        return self

    def close(self):
        if self.bus:
            self.bus.close()
            self.bus = None

    def _rx(self, ident: int, data: bytes):
        self.frames[ident] = data
        self.seen[ident] = time.monotonic()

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

    def read_state(self) -> dict:
        status = self.frames[0x2A1]
        err = int.from_bytes(status[6:8], "big")
        if err != 0:
            raise RuntimeError(f"PiPER-H 故障 0x{err:04X}")
        q = [v / 1000.0 for i in (0x2A5, 0x2A6, 0x2A7) for v in struct.unpack(">ii", self.frames[i])]
        ep = decode_native_end_pose(self.frames)
        ik = decode_native_ik_joints(self.frames)
        en = [i - 0x260 for i in range(0x261, 0x267) if self.frames[i][5] & 0x40]
        curs = [struct.unpack(">hhi", self.frames[m])[1] / 1000.0 if m in self.frames else None for m in _MOTORS]
        spds = [struct.unpack(">hhi", self.frames[m])[0] / 1000.0 if m in self.frames else None for m in _MOTORS]
        return dict(t=time.monotonic(), ctrl_mode=status[0], move_mode=status[2], err=err,
                    enabled=en, q=q, end_pose=ep, native_ik=ik, cur=curs, spd=spds)

    def ensure_enabled(self):
        st = self.read_state()
        if len(st["enabled"]) == 6:
            return
        deadline = time.monotonic() + 2.5
        while time.monotonic() < deadline:
            self.send(home.pack_enable_frame(True))
            self.wait_rx(0.05)
            if len(self.read_state()["enabled"]) == 6:
                return
        raise RuntimeError("使能 6 轴超时")

    def move_j_smooth(self, target_deg: list[float], duration_s: float = 2.5, speed_pct: int = 25):
        st = self.read_state()
        start = st["q"][:]
        self.send(home.pack_motion_ctrl_2(speed_pct, ctrl_mode=0x01, move_mode=0x01))
        t0 = time.monotonic()
        while True:
            el = time.monotonic() - t0
            p = min(1.0, el / duration_s)
            cmd = home.interpolate_joints(start, target_deg, p)
            for f in home.pack_joint_ctrl_frames(cmd):
                self.send(f)
            self.wait_rx(0.03)
            st = self.read_state()
            if p >= 1.0:
                break
        settle = time.monotonic() + 1.5
        while time.monotonic() < settle:
            for f in home.pack_joint_ctrl_frames(target_deg):
                self.send(f)
            self.wait_rx(0.03)
            st = self.read_state()
            if max(abs(a - b) for a, b in zip(st["q"], target_deg)) < 0.35:
                break
        return self.read_state()

    def hold_current_j(self, speed_pct: int = 20):
        st = self.read_state()
        self.send(home.pack_motion_ctrl_2(speed_pct, ctrl_mode=0x01, move_mode=0x01))
        for _ in range(4):
            for f in home.pack_joint_ctrl_frames(st["q"]):
                self.send(f)
            self.wait_rx(0.03)

    def run_ee_step(self, *, move_mode: int, speed_pct: int, start_pose: dict, delta_xyz: list[float],
                    hold_s: float = 2.0) -> dict:
        target_xyz = [a + b for a, b in zip(start_pose["xyz_mm"], delta_xyz)]
        target_rpy = start_pose["rpy_deg"][:]
        self.send((0x151, bytes([0x01, move_mode, speed_pct, 0x00, 0, 0, 0, 0])))
        frames_cmd = pack_cartesian_ctrl_frames(target_xyz, target_rpy)
        trace = []
        t0 = time.monotonic()
        while time.monotonic() - t0 < hold_s:
            for f in frames_cmd:
                self.send(f)
            self.wait_rx(0.025)
            st = self.read_state()
            trace.append(dict(
                t=round(st["t"] - t0, 4),
                xyz=st["end_pose"]["xyz_mm"],
                rpy=st["end_pose"]["rpy_deg"],
                ik=st["native_ik"],
                q=st["q"],
            ))
        # Compute axis-specific metrics along primary delta axis
        axis = max(range(3), key=lambda i: abs(delta_xyz[i]))
        p0 = start_pose["xyz_mm"][axis]
        pt = target_xyz[axis]
        amp = pt - p0
        sgn = 1.0 if amp >= 0 else -1.0
        t10 = t90 = t_settle = None
        max_overshoot = 0.0
        max_off_axis = 0.0
        for s in trace:
            val = s["xyz"][axis]
            prog = (val - p0) / amp
            if t10 is None and prog >= 0.10:
                t10 = s["t"]
            if t90 is None and prog >= 0.90:
                t90 = s["t"]
            ov = (val - pt) * sgn
            if ov > max_overshoot:
                max_overshoot = ov
            # Cross-track deviation from straight line connecting start_xyz and target_xyz
            off = math.sqrt(sum((s["xyz"][k] - (start_pose["xyz_mm"][k] + max(0.0, min(1.0, prog)) * delta_xyz[k])) ** 2
                                for k in range(3) if k != axis))
            if off > max_off_axis:
                max_off_axis = off
        # Settling time within 1.0 mm
        for i in range(len(trace) - 1, -1, -1):
            if abs(trace[i]["xyz"][axis] - pt) > 1.0:
                t_settle = trace[i + 1]["t"] if i + 1 < len(trace) else None
                break
        if t_settle is None and abs(trace[-1]["xyz"][axis] - pt) <= 1.0:
            t_settle = trace[0]["t"]
        final_err = math.dist(trace[-1]["xyz"], target_xyz)
        saw_native_ik = any(s["ik"] is not None for s in trace)
        return dict(
            mode="MOVE_P" if move_mode == 0x00 else "MOVE_L",
            speed_pct=speed_pct,
            delta_xyz=delta_xyz,
            axis=["X", "Y", "Z"][axis],
            rise_10_90_s=round(t90 - t10, 3) if (t10 is not None and t90 is not None) else None,
            settle_1mm_s=round(t_settle, 3) if t_settle is not None else None,
            overshoot_mm=round(max_overshoot, 2),
            final_err_3d_mm=round(final_err, 2),
            off_axis_dev_mm=round(max_off_axis, 2),
            saw_native_ik=saw_native_ik,
            final_xyz=trace[-1]["xyz"],
        )

    def run_mit_step(self, *, label: str, base_q: list[float], joint_idx: int, step_deg: float,
                     kp_vec: list[float], kd_vec: list[float], hold_s: float = 1.6) -> dict:
        target = base_q[:]
        target[joint_idx] += step_deg
        self.send((0x151, bytes([0x01, 0x06, 0x00, 0xAD, 0, 0, 0, 0])))
        trace = []
        t0 = time.monotonic()
        while time.monotonic() - t0 < hold_s:
            st = self.read_state()
            q = st["q"]
            raw_g = estimate_gravity_compensation_nm(q, payload_kg=0.60)
            for j in range(6):
                cap = _JOINT_TORQUE_CAP_NM[j]
                t_ff = max(-cap, min(cap, raw_g[j] * _GRAV_SCALE[j] * GOLDEN_GRAV_GAINS[j]))
                self.send(pack_mit_v3_frame(
                    j + 1,
                    math.radians(target[j]),
                    0.0,
                    kp_vec[j],
                    max(kd_vec[j], _MIN_WIRE_KD),
                    t_ff,
                    max_abs_torque_nm=cap,
                ))
            self.wait_rx(0.025)
            st2 = self.read_state()
            trace.append(dict(t=round(st2["t"] - t0, 4), q=st2["q"][joint_idx], cur=st2["cur"][joint_idx]))

        q0 = base_q[joint_idx]
        qt = target[joint_idx]
        amp = qt - q0
        sgn = 1.0 if amp >= 0 else -1.0
        t10 = t90 = t_settle = None
        max_ov = 0.0
        peak_cur = max(abs(s["cur"] or 0.0) for s in trace)
        for s in trace:
            prog = (s["q"] - q0) / amp
            if t10 is None and prog >= 0.10:
                t10 = s["t"]
            if t90 is None and prog >= 0.90:
                t90 = s["t"]
            ov = (s["q"] - qt) * sgn
            if ov > max_ov:
                max_ov = ov
        for i in range(len(trace) - 1, -1, -1):
            if abs(trace[i]["q"] - qt) > 0.5:
                t_settle = trace[i + 1]["t"] if i + 1 < len(trace) else None
                break
        if t_settle is None and abs(trace[-1]["q"] - qt) <= 0.5:
            t_settle = trace[0]["t"]
        # Return smoothly back to base_q inside MIT so next step starts cleanly
        return dict(
            label=label,
            joint=f"J{joint_idx+1}",
            step_deg=step_deg,
            kp=kp_vec[joint_idx],
            kd=kd_vec[joint_idx],
            rise_10_90_s=round(t90 - t10, 3) if (t10 is not None and t90 is not None) else None,
            settle_05deg_s=round(t_settle, 3) if t_settle is not None else None,
            overshoot_deg=round(max_ov, 2),
            final_err_deg=round(trace[-1]["q"] - qt, 3),
            peak_cur_a=round(peak_cur, 3),
            final_q=round(trace[-1]["q"], 2),
        )


def main():
    tuner = PiperTuner()
    results = {"ee_steps": [], "mit_steps": []}
    with _USB_LOCK:
        try:
            tuner.connect()
            tuner.ensure_enabled()
            q_base = [0.0, 35.0, -45.0, 0.0, 30.0, 0.0]
            print(f"=== Phase 0: 缓慢进入安全中位 {q_base} ===")
            st0 = tuner.move_j_smooth(q_base, duration_s=3.0, speed_pct=20)
            base_pose = st0["end_pose"]
            print(f"  到位 q={[round(x,2) for x in st0['q']]}  native_pose={base_pose}")
            results["base_pose"] = base_pose
            results["base_q"] = st0["q"]

            print("\n=== Phase 1: 末端位控 MOVE_P / MOVE_L 实测 ===")
            for mode, spd, dxyz in [
                (0x00, 30, [0.0, 0.0, 40.0]),
                (0x00, 30, [0.0, 0.0, -40.0]),
                (0x00, 60, [0.0, 0.0, 40.0]),
                (0x00, 60, [0.0, 0.0, -40.0]),
                (0x02, 50, [35.0, 0.0, 0.0]),
                (0x02, 50, [-35.0, 0.0, 0.0]),
            ]:
                st_cur = tuner.read_state()
                res = tuner.run_ee_step(move_mode=mode, speed_pct=spd, start_pose=st_cur["end_pose"],
                                        delta_xyz=dxyz, hold_s=2.2)
                results["ee_steps"].append(res)
                print(f"  {res['mode']} spd={spd:2d}% d{res['axis']}={dxyz[{'X':0,'Y':1,'Z':2}[res['axis']]]:+5.1f}mm | "
                      f"rise={res['rise_10_90_s']}s settle={res['settle_1mm_s']}s "
                      f"ov={res['overshoot_mm']}mm err3d={res['final_err_3d_mm']}mm "
                      f"line_dev={res['off_axis_dev_mm']}mm native_ik={res['saw_native_ik']}")

            # Ensure exact clean base pose before MIT
            st_mid = tuner.move_j_smooth(q_base, duration_s=1.5, speed_pct=25)
            q_mit = st_mid["q"][:]

            print("\n=== Phase 2: MIT 力位混合阶跃响应实测 (含黄金重力补偿) ===")
            # Note: J1-J3 scale ~26x larger per Kp/Kd unit than J4-J6!
            mit_profiles = [
                ("soft",     [0.5, 0.5, 0.5,  5.0,  5.0,  5.0], [0.04, 0.04, 0.04, 0.40, 0.40, 0.40]),
                ("balanced", [1.5, 1.5, 1.5, 14.0, 14.0, 14.0], [0.08, 0.08, 0.08, 0.65, 0.65, 0.65]),
                ("crisp",    [3.0, 3.0, 3.0, 26.0, 26.0, 26.0], [0.12, 0.12, 0.12, 0.90, 0.90, 0.90]),
            ]
            for j_idx, step_deg in [(4, 8.0), (2, -6.0)]:  # J5 (+8° wrist), J3 (-6° elbow)
                for label, kp_v, kd_v in mit_profiles:
                    res = tuner.run_mit_step(label=label, base_q=q_mit, joint_idx=j_idx, step_deg=step_deg,
                                             kp_vec=kp_v, kd_vec=kd_v, hold_s=1.5)
                    results["mit_steps"].append(res)
                    print(f"  {res['label']:8s} {res['joint']} {step_deg:+4.1f}° (kp={res['kp']}, kd={res['kd']}) | "
                          f"rise={res['rise_10_90_s']}s settle={res['settle_05deg_s']}s "
                          f"ov={res['overshoot_deg']}° err={res['final_err_deg']:+.3f}° peakI={res['peak_cur_a']}A")
                    # Return cleanly to base pose
                    tuner.run_mit_step(label=f"{label}_ret", base_q=tuner.read_state()["q"],
                                       joint_idx=j_idx, step_deg=q_mit[j_idx] - tuner.read_state()["q"][j_idx],
                                       kp_vec=kp_v, kd_vec=kd_v, hold_s=1.1)

            print("\n=== Phase 3: 切回 MOVE_J 稳稳悬停 ===")
            tuner.hold_current_j(speed_pct=20)
            st_end = tuner.read_state()
            print(f"  结束姿态 q={[round(x,2) for x in st_end['q']]}  err=0x{st_end['err']:04X}")
        finally:
            try:
                if tuner.bus:
                    tuner.hold_current_j(speed_pct=15)
            except Exception:
                pass
            tuner.close()

    OUT_PATH.parent.mkdir(parents=True, exist_ok=True)
    OUT_PATH.write_text(json.dumps(results, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"\n已保存实测报告：{OUT_PATH}")


if __name__ == "__main__":
    main()
