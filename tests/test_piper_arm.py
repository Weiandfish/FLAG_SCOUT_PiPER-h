"""Offline tests only. Reconstruct feedback from readings, never from a device."""

import json
import math
from pathlib import Path
import struct
import subprocess
import sys
import unittest

from deploy import piper_arm as arm


STATUS = bytes.fromhex("00 00 00 00 00 00 00 00")
MEASURED = [-5.331, -2.103, 1.994, -5.902, 26.736, 140.523]
ZERO = [0.0] * 6


def joint_frames(angles):
    counts = [round(v * 1000) for v in angles]
    return {0x2A5 + i: struct.pack(">ii", *counts[2 * i:2 * i + 2]) for i in (2, 0, 1)}


def snapshot_frames():
    """Synthetic in-range fixture. Only the 0x2A1 payload was captured verbatim."""
    frames = {0x2A1: STATUS, 0x2A2: bytes(8), 0x2A3: bytes(8), 0x2A4: bytes(8),
              0x2A8: struct.pack(">ihBB", 20000, 0, 0, 0)}
    frames.update(joint_frames([1, 2, -3, 4, 5, 6]))
    for i in range(0x261, 0x267):
        frames[i] = struct.pack(">HhbBH", 240, 25, 20, 0, 0)
    return frames


class FeedbackTest(unittest.TestCase):
    def test_measured_status_and_field_order(self):
        self.assertEqual(arm.decode_arm_status(STATUS), dict(
            ctrl_mode=0, arm_status=0, mode_feed=0, teach_status=0, motion_status=0,
            trajectory_num=0, fault_bytes=[0, 0], fault_code=0))
        self.assertEqual(arm.decode_arm_status(bytes.fromhex("01 02 03 04 05 06 81 23")), dict(
            ctrl_mode=1, arm_status=2, mode_feed=3, teach_status=4, motion_status=5,
            trajectory_num=6, fault_bytes=[0x81, 0x23], fault_code=0x8123))

    def test_joint_round_trip(self):
        frames = joint_frames(MEASURED)
        for index, can_id in enumerate((0x2A5, 0x2A6, 0x2A7)):
            pair = arm.decode_joint_pair(can_id, frames[can_id])
            start = 2 * index
            self.assertEqual(pair["joint_ids"], [start + 1, start + 2])
            self.assertEqual(pair["joints_deg"], MEASURED[start:start+2])
            self.assertEqual(pair["joints_rad"], list(map(math.radians, MEASURED[start:start+2])))
        result = arm.decode_joints(frames)
        self.assertEqual(result["joints_deg"], MEASURED)
        self.assertEqual(result["joints_rad"], list(map(math.radians, MEASURED)))
        del frames[0x2A6]
        with self.assertRaisesRegex(ValueError, "0x2A6"):
            arm.decode_joints(frames)

    def test_gripper_measured_stroke_synthetic_effort_and_flags(self):
        result = arm.decode_gripper_feedback(struct.pack(">ihBB", 89100, -321, 0xC1, 0xFE))
        self.assertEqual(result, dict(stroke_mm=89.1, effort_raw=-321, torque_nm=-0.321,
                                      status=0xC1, enabled=True, fault_bits=1, reserved=0xFE))

    def test_motor_enable_and_signed_temperatures(self):
        for i in range(0x261, 0x267):
            for status in (0, 0x40, 0x80, 0xFF):
                raw = struct.pack(">HhbBH", 241, -123, -10, status, 40000)
                motor = arm.decode_motor_feedback(i, raw)
                self.assertEqual(motor, dict(joint=i - 0x260, voltage_v=24.1,
                                             driver_temp_c=-123, motor_temp_c=-10,
                                             status=status, enabled=bool(status & 0x40),
                                             fault_bits=status & 0xBF, bus_current_a=40.0))

    def test_firmware_fragments(self):
        self.assertEqual(arm.decode_firmware_response(b"S-V1.9-1"), arm.PIPER_SOFTWARE_VERSION)
        self.assertEqual(arm.decode_firmware_response(b"H-V1.2-1"), arm.PIPER_HARDWARE_VERSION)
        self.assertEqual(arm.decode_firmware_response(b"Piper_H_") +
                         arm.decode_firmware_response(b"MC\x00\xff\x00\x00\x00\x00"), arm.PIPER_CONTROLLER)

    def test_payload_and_id_guards(self):
        for decoder, can_id in ((arm.decode_arm_status, 0x2A1), (arm.decode_joint_pair, 0x2A5),
                                (arm.decode_gripper_feedback, 0x2A8), (arm.decode_motor_feedback, 0x261),
                                (arm.decode_firmware_response, 0x4AF)):
            for data in (None, "00000000", bytes(7), bytes(9)):
                with self.subTest(decoder=decoder, data=data), self.assertRaisesRegex(ValueError, "8"):
                    decoder(data=data, can_id=can_id)
            for wrong in (0x260, 0x267, 0x2A4, 0x2A9, float(can_id)):
                with self.subTest(decoder=decoder, wrong=wrong), self.assertRaisesRegex(ValueError, "CAN ID"):
                    decoder(data=bytes(8), can_id=wrong)

    def test_mapping_rejects_invalid_ids(self):
        for wrong in (float(0x2A5), "0x2A5", -1, 0x800):
            frames = snapshot_frames()
            frames[wrong] = frames.pop(0x2A5)
            for decoder in (arm.decode_joints, arm.summarize_piper_snapshot):
                with self.subTest(wrong=wrong, decoder=decoder), self.assertRaisesRegex(ValueError, "CAN ID"):
                    decoder(frames)


class SnapshotTest(unittest.TestCase):
    def test_complete_and_each_missing_periodic_id(self):
        frames = snapshot_frames()
        result = arm.summarize_piper_snapshot(frames)
        self.assertTrue(result["complete"])
        self.assertTrue(result["ready_for_enable"])
        self.assertEqual(result["enabled_joints"], [])
        self.assertIn("仍需人工确认周围净空与铭牌限位", "".join(result["warnings"]))
        for i in frames:
            with self.subTest(missing=i):
                partial = frames.copy()
                del partial[i]
                result = arm.summarize_piper_snapshot(partial)
                self.assertFalse(result["complete"])
                self.assertFalse(result["ready_for_enable"])
                self.assertEqual(result["missing_ids"], [i])
                if i in range(0x2A5, 0x2A8):
                    self.assertIsNone(result["joints"])
                partial[i] = bytes(7)
                with self.assertRaisesRegex(ValueError, f"0x{i:03X}"):
                    arm.summarize_piper_snapshot(partial)
        self.assertFalse(arm.summarize_piper_snapshot({})["ready_for_enable"])

    def test_measured_values_kept_outside_preview_limits(self):
        frames = snapshot_frames()
        frames.update(joint_frames(MEASURED))
        frames[0x2A8] = struct.pack(">i4x", 89100)
        frames[0x4AF] = b"S-V1.9-1"
        result = arm.summarize_piper_snapshot(frames)
        self.assertTrue(result["complete"])
        self.assertEqual(result["firmware_fragment"], "S-V1.9-1")
        self.assertEqual(result["joints"]["joints_deg"], MEASURED)
        self.assertEqual(result["gripper"]["stroke_mm"], 89.1)
        self.assertFalse(result["ready_for_enable"])
        for label in ("J2", "J3", "J6", "夹爪"):
            self.assertIn(label, "".join(result["blockers"]))

    def test_status_and_both_fault_bytes_block(self):
        for offset in range(8):
            frames = snapshot_frames()
            frames[0x2A1] = bytearray(8)
            frames[0x2A1][offset] = 1
            result = arm.summarize_piper_snapshot(frames)
            self.assertFalse(result["ready_for_enable"], offset)
            self.assertTrue(result["blockers"])

    def test_zero_placeholders_are_not_ready(self):
        frames = {i: bytes(8) for i in snapshot_frames()}
        result = arm.summarize_piper_snapshot(frames)
        self.assertTrue(result["complete"])
        self.assertFalse(result["ready_for_enable"])
        self.assertIn("电压反馈为零", "".join(result["blockers"]))

    def test_peripheral_faults_and_enabled_joints_block(self):
        for i, offset, flags in ((0x264, 5, 0x80), (0x263, 5, 1), (0x2A8, 6, 1), (0x2A8, 6, 0x40)):
            frames = snapshot_frames()
            frames[i] = bytearray(frames[i])
            frames[i][offset] = flags
            self.assertFalse(arm.summarize_piper_snapshot(frames)["ready_for_enable"])
        frames = snapshot_frames()
        for i in (0x261, 0x264, 0x266):
            frames[i] = struct.pack(">HhbBH", 240, 25, 20, 0x40, 0)
        result = arm.summarize_piper_snapshot(frames)
        self.assertEqual(result["enabled_joints"], [1, 4, 6])
        self.assertFalse(result["ready_for_enable"])


class PreviewTest(unittest.TestCase):
    def test_joint_limits_and_per_axis_step(self):
        target = [5, 0, -5, 0, 0, 0]
        preview = arm.preview_joint_command(target, current_deg=ZERO)
        self.assertTrue(preview["preview_only"])
        self.assertFalse(preview["execute"])
        self.assertEqual(preview["joints_deg"], target)
        with self.assertRaisesRegex(ValueError, "单步"):
            arm.validate_joint_target([5.001] + ZERO[1:], current_deg=ZERO)
        with self.assertRaisesRegex(ValueError, "单步"):
            arm.validate_joint_target(ZERO, current_deg=target, max_step_deg=4)
        for pose in (MEASURED, [31] + ZERO[1:], [0, -1, 1, 0, 0, 0]):
            with self.assertRaisesRegex(ValueError, "软限位"):
                arm.validate_joint_target(pose, current_deg=pose)

    def test_missing_invalid_and_nonfinite_inputs(self):
        with self.assertRaisesRegex(ValueError, "current_deg"):
            arm.preview_joint_command(ZERO)
        for pose in (ZERO[:5], ZERO + [0], "000000", [True] * 6, [math.inf] * 6, [math.nan] * 6):
            with self.assertRaises(ValueError):
                arm.validate_joint_target(pose, current_deg=ZERO)
            with self.assertRaises(ValueError):
                arm.validate_joint_target(ZERO, current_deg=pose)
        for step in (0, -1, 6, math.nan, math.inf):
            with self.assertRaises(ValueError):
                arm.validate_joint_target(ZERO, current_deg=ZERO, max_step_deg=step)
        for limits in ([], [(1, -1)] * 6, [(0, math.inf)] * 6, [(0,)] * 6):
            with self.assertRaises(ValueError):
                arm.validate_joint_target(ZERO, current_deg=ZERO, limits_deg=limits)

    def test_gripper_bounds(self):
        for stroke in (0, 70):
            result = arm.preview_gripper_command(stroke)
            self.assertEqual(result["stroke_mm"], stroke)
            self.assertFalse(result["execute"])
            self.assertIn("89.1", "".join(result["warnings"]))
        for stroke in (-0.001, 70.001, 89.1, math.nan, math.inf, False):
            with self.assertRaises(ValueError):
                arm.validate_gripper_target(stroke)

    def test_execution_always_rejected_before_validation(self):
        for preview, value in ((arm.preview_joint_command, ZERO), (arm.preview_gripper_command, 89.1)):
            with self.assertRaisesRegex(RuntimeError, "Linux SocketCAN / piper_sdk.*禁止"):
                preview(value, execute=True)
            with self.assertRaises(ValueError):
                preview(value, execute="false")


class CliTest(unittest.TestCase):
    def cli(self, *args):
        return subprocess.run([sys.executable, "-B", "-S", "-m", "deploy.piper_arm", *args],
                              cwd=Path(__file__).resolve().parents[1], capture_output=True,
                              text=True, timeout=10)

    def test_offline_cli_without_site_packages(self):
        result = self.cli("decode-status", STATUS.hex(" "))
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(json.loads(result.stdout), arm.decode_arm_status(STATUS))
        result = self.cli("preview-joints", *"1 2 -3 4 0 0 --current-deg 0 0 0 0 0 0".split())
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(json.loads(result.stdout)["joints_deg"], [1, 2, -3, 4, 0, 0])
        result = self.cli("preview-gripper", "10")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertTrue(json.loads(result.stdout)["preview_only"])

    def test_bad_hex_and_execution_fail(self):
        for data in ("00", "invalid"):
            self.assertNotEqual(self.cli("decode-status", data).returncode, 0)
        result = self.cli("preview-gripper", "10", "--execute")
        self.assertNotEqual(result.returncode, 0)
        self.assertIn(arm.EXECUTION_BLOCKED, result.stderr)


if __name__ == "__main__":
    unittest.main()
