"""Pure offline tests. No server, transport, device discovery, or hardware fixtures."""
import json
import math
import random
import struct
import unittest
from dataclasses import replace

from deploy.robot_studio.arm_sdk import ARM_MODES, PiPERArmSDK
from deploy.robot_studio.kinematics import (
    PIPER_H_LIMITS_DEG, decode_native_end_pose, decode_native_ik_joints,
    estimate_gravity_compensation_nm, fk_piper_h, ik_piper_h,
    pack_cartesian_ctrl_frames, pack_mit_v3_frame,
)
from deploy.robot_studio.teleop import (
    NullTeleopAdapter, TeleopConfig, TeleopInputAdapter, TeleopSample,
)


def frames_of(arm):
    return {int(f["id"], 16): bytes.fromhex(f["data"]) for f in arm.build_can_preview()}


def unpack_torque(data):
    return (int.from_bytes(data, "big") & 4095) * 32 / 4095 - 16


def feedback(start, values):
    return {start+i: struct.pack(">ii", *values[i*2:i*2+2]) for i in range(3)}


class KinematicsTests(unittest.TestCase):
    def test_fk_ik_roundtrip(self):
        rng = random.Random(37)
        cases = [[0]*6, [10, 30, -60, 40, 50, -170], [-154, 195, -175, 127, 90, 170],
                 [0, 45, -40, 0, 0, 130]]
        cases += [[rng.uniform(*b) for b in PIPER_H_LIMITS_DEG] for _ in range(24)]
        for q in cases:
            with self.subTest(q=q):
                fk = fk_piper_h(q)
                self.assertEqual(fk["source"], "analytical_approx_dh")
                self.assertEqual(fk["link_positions_mm"][0], [0]*3)
                self.assertEqual(fk["link_positions_mm"][-1], fk["xyz_mm"])
                ik = ik_piper_h(fk["xyz_mm"], fk["rpy_deg"])
                self.assertTrue(ik["ok"], ik)
                self.assertEqual(ik["source"], "dls_numeric_approx")
                self.assertLessEqual(ik["iters"], 80)
                self.assertLessEqual(ik["rot_err_deg"], .05)
                self.assertLessEqual(ik["pos_err_mm"], .1)
                self.assertTrue(all(a <= v <= b for (a, b), v in zip(PIPER_H_LIMITS_DEG, ik["joints_deg"])))
                self.assertLessEqual(math.dist(fk_piper_h(ik["joints_deg"])["xyz_mm"], fk["xyz_mm"]), .1)

    def test_unreachable_and_invalid(self):
        bad = ik_piper_h([9000, 0, 0], [0]*3, [1000]*6, max_iters=4)
        self.assertFalse(bad["ok"])
        self.assertLessEqual(bad["iters"], 4)
        self.assertTrue(all(a <= v <= b for (a, b), v in zip(PIPER_H_LIMITS_DEG, bad["joints_deg"])))
        for value in (math.nan, math.inf, -math.inf):
            with self.assertRaises(ValueError):
                fk_piper_h([value]*6)
            with self.assertRaises(ValueError):
                ik_piper_h([0]*3, [0]*3, [value]*6)
            with self.assertRaises(ValueError):
                pack_cartesian_ctrl_frames([0]*3, [value]*3)
        with self.assertRaises(ValueError):
            pack_cartesian_ctrl_frames([3e6, 0, 0], [0]*3)

    def test_native_codecs_signed_and_partial(self):
        raw = [-1234, 23000, 500789, -177123, 45001, -98765]
        expected = [v/1000 for v in raw]
        frames = feedback(0x2A2, raw)
        pose = decode_native_end_pose(frames)
        self.assertEqual(pose["xyz_mm"] + pose["rpy_deg"], expected)
        self.assertEqual(dict(pack_cartesian_ctrl_frames(expected[:3], expected[3:])), feedback(0x152, raw))
        self.assertEqual(decode_native_ik_joints(feedback(0x2AA, raw)), expected)
        for decoder, start in ((decode_native_end_pose, 0x2A2), (decode_native_ik_joints, 0x2AA)):
            partial = feedback(start, raw)
            del partial[start+1]
            self.assertIsNone(decoder(partial))
            partial[start+1] = bytes(7)
            self.assertIsNone(decoder(partial))

    def test_mit_layout_no_crc_and_inward_caps(self):
        self.assertEqual(pack_mit_v3_frame(1, 0, 0, 0, 0, 0),
                         (0x15A, bytes.fromhex("7fff 7ff0 007f f7ff")))
        self.assertEqual(pack_mit_v3_frame(6, 12.5, 45, 500, 5, 16, max_abs_torque_nm=16),
                         (0x15F, b"\xff"*8))
        self.assertEqual(pack_mit_v3_frame(2, -12.5, -45, 0, -5, -16, max_abs_torque_nm=16),
                         (0x15B, bytes(8)))
        for sign in (-1, 1):
            for cap in (.5, 4):
                _, data = pack_mit_v3_frame(3, 2.5, -9, 100, 1, sign*40, max_abs_torque_nm=cap)
                self.assertEqual(data.hex()[:13], "9999666333999")
                self.assertLessEqual(sign*unpack_torque(data), cap)
                self.assertGreater(sign*unpack_torque(data), cap-.008)
        for i in range(6):
            args = [1, 0, 0, 1, .5, 0]
            for value in (math.nan, math.inf, -math.inf):
                args[i] = value
                with self.assertRaises(ValueError):
                    pack_mit_v3_frame(*args)
        for motor in (0, 7, True):
            with self.assertRaises(ValueError):
                pack_mit_v3_frame(motor, 0, 0, 0, 0, 0)
        for cap in (0, -1, math.inf, math.nan, 17):
            with self.assertRaises(ValueError):
                pack_mit_v3_frame(1, 0, 0, 0, 0, 0, max_abs_torque_nm=cap)


class ArmTests(unittest.TestCase):
    def setUp(self):
        self.arm = PiPERArmSDK("arm_0")

    def test_modes_and_gravity(self):
        self.assertEqual(ARM_MODES, ("standby", "move_j", "move_p", "move_l", "mit",
                                     "torque", "drag_gravity", "gripper_only"))
        for mode in ARM_MODES:
            state = self.arm.set_mode(mode)
            self.assertEqual(state["mode"], mode)
            if mode in ("mit", "torque", "drag_gravity"):
                self.assertEqual(frames_of(self.arm)[0x151], bytes.fromhex("010614ad00000000"))
                params = self.arm.set_mit_params(kp=30, kd=.01, torque_ff_nm=8, dq_des=2)["mit_params"]
                self.assertEqual(params["torque_ff_nm"], 4.)
                if mode != "mit":
                    self.assertEqual(params["kp"], 0.)
                    self.assertGreaterEqual(params["kd"], .2)
                    self.assertEqual(params["dq_des"], 0.)
                    code = (int.from_bytes(frames_of(self.arm)[0x15A], "big") >> 12) & 4095
                    self.assertGreaterEqual(code * 10 / 4095 - 5, .2)
        with self.assertRaises(ValueError):
            self.arm.set_mode("unknown")
        self.arm.set_mode("drag_gravity")
        state = self.arm.set_mit_params(kp=2, kd=.5, torque_ff_nm=.3)
        gravity = estimate_gravity_compensation_nm(state["joints_deg"])
        self.assertEqual(state["gravity_comp_nm"], gravity)
        self.assertTrue(any(gravity))
        self.assertTrue(all(abs(t) <= 4 for t in estimate_gravity_compensation_nm([0]*6, 30)))
        for i, t in enumerate(gravity):
            self.assertAlmostEqual(unpack_torque(frames_of(self.arm)[0x15A+i]), t+.3, delta=.008)

    def test_joint_gripper_and_auto_home(self):
        arm = self.arm
        for q in ([-154, 0, -175, -127, -90, -170], [154, 195, 0, 127, 90, 170]):
            arm.command_joints(q)
            self.assertEqual(frames_of(arm)[0x157], struct.pack(">ii", q[4]*1000, q[5]*1000))
        for i, (lo, hi) in enumerate(PIPER_H_LIMITS_DEG):
            for outside in (lo-.001, hi+.001, math.nan):
                q = [0]*6
                q[i] = outside
                with self.assertRaises(ValueError):
                    arm.command_joints(q)
        for width in (0, 89.1, 100):
            arm.command_gripper(width, 5.)
            self.assertEqual(frames_of(arm), {0x159: struct.pack(">iHBB", round(width*1000), 5000, 1, 0)})
        for width, effort in ((-1, 1), (101, 1), (10, 5.01), (10, math.nan)):
            with self.assertRaises(ValueError):
                arm.command_gripper(width, effort)
        arm.set_auto_home(on_start=True)
        state = arm.set_auto_home(on_task_end=True)
        self.assertTrue(state["auto_home_on_start"] and state["auto_home_on_task_end"])
        state["target_joints_deg"][5] = 999
        self.assertEqual(arm.get_state()["target_joints_deg"][5], 170)
        json.dumps(arm.get_state(), allow_nan=False)

    def test_cartesian_preview_and_failed_solve(self):
        arm = self.arm
        pose = fk_piper_h([10, 30, -60, 40, 50, -170])
        args = (pose["xyz_mm"], pose["rpy_deg"])
        state = arm.command_cartesian(*args, linear=True)
        self.assertTrue(state["offline_ik"]["ok"])
        self.assertIsNone(state["native_ik_joints_deg"])
        self.assertEqual(frames_of(arm)[0x151][:2], b"\x01\x02")
        self.assertEqual(list(frames_of(arm)), [0x151, 0x152, 0x153, 0x154])
        state = arm.command_cartesian(*args, use_native_ik=False)
        self.assertEqual(len(state["native_frames"]), 4)
        self.assertEqual(list(frames_of(arm)), [0x151, 0x155, 0x156, 0x157])
        state = arm.command_cartesian([5000, 0, 0], [0]*3, use_native_ik=False)
        self.assertFalse(state["offline_ik"]["ok"])
        self.assertEqual(arm.build_can_preview(), [])
        arm.step_sim(10)
        self.assertEqual(arm.get_state()["joints_deg"], [0]*6)

    def test_quintic_home_and_dual_sim(self):
        arm, other = self.arm, PiPERArmSDK("arm_1")
        q = [11, 45, -90, 5, 26.798, 154.18]
        arm.command_joints(q)
        arm.command_gripper(89.1)
        arm.step_sim()
        self.assertTrue(0 < arm.get_state()["joints_deg"][0] < 11)
        for _ in range(200):
            arm.step_sim()
        self.assertEqual(arm.get_state()["joints_deg"], q)
        self.assertEqual(arm.get_state()["gripper_mm"], 89.1)
        self.assertEqual(other.get_state()["joints_deg"], [0]*6)
        path = arm.plan_home()
        self.assertEqual((path[0], path[-1]), (q, [0]*6))
        for a, b in zip(path, path[1:]):
            self.assertTrue(all(abs(x) >= abs(y) for x, y in zip(a, b)))
        self.assertLess(abs(path[0][5]-path[1][5]), .01)
        result = arm.home()
        self.assertEqual(result["waypoints"], path)
        self.assertNotIn(0x159, frames_of(arm))
        arm.step_sim(result["duration_s"]/2)
        self.assertAlmostEqual(arm.get_state()["joints_deg"][5], q[5]/2)
        arm.step_sim(result["duration_s"]/2)
        self.assertEqual(arm.get_state()["joints_deg"], [0]*6)

    def test_stop_cancels_motion_and_grip(self):
        arm = self.arm
        arm.enable(True)
        self.assertEqual(frames_of(arm)[0x471], bytes([7, 2])+bytes(6))
        arm.command_joints([120, 20, -10, 0, 0, 0])
        arm.command_gripper(100)
        arm.step_sim(.2)
        state = arm.estop()
        self.assertFalse(state["enabled"] or state["armed"])
        self.assertEqual(state["mode"], "standby")
        self.assertEqual(frames_of(arm)[0x471], bytes([7, 1])+bytes(6))
        with self.assertRaises(PermissionError):
            arm.home()
        arm.step_sim(30)
        arm.enable(True)
        arm.step_sim(30)
        for key in ("joints_deg", "gripper_mm"):
            self.assertEqual(arm.get_state()[key], state[key])

    def test_live_transport_denied_and_read_sag(self):
        arm = PiPERArmSDK("arm_0", simulated=False)
        for fn, args in ((arm.enable, [True]), (arm.home, []), (arm.command_joints, [[0]*6]),
                         (arm.command_gripper, [30]), (arm.command_cartesian, [[0]*3, [0]*3])):
            with self.assertRaises(PermissionError):
                fn(*args, execute=True)
        sample = feedback(0x2A5, [11329, -2033, 1768, 0, 26798, 154180])
        sample.update(feedback(0x2A2, [0, 0, 123456, 0, 90000, 0]))
        sample.update(feedback(0x2AA, [0, 0, 0, 0, 0, -170000]))
        sample.update({0x2A1: bytes(8), 0x2A8: struct.pack(">iI", 89100, 0)})
        state = arm.update_feedback(sample)
        self.assertEqual(state["end_pose"]["source"], "native")
        self.assertEqual(state["native_ik_joints_deg"][-1], -170)
        self.assertEqual(state["gripper_mm"], 89.1)
        with self.assertRaises(ValueError):
            arm.command_joints(state["joints_deg"])
        arm.home()
        arm.step_sim(20)
        self.assertEqual(arm.get_state()["joints_deg"], state["joints_deg"])
        partial = arm.update_feedback({0x2A1: bytes(8)})
        self.assertFalse(partial["connected"])
        self.assertIsNone(partial["native_ik_joints_deg"])
        self.assertEqual(partial["end_pose"]["source"], "analytical_approx_dh")
        arm.update_feedback(sample)
        with self.assertRaises(ValueError):
            arm.update_feedback(feedback(0x2A5, [0, -5001, 0, 0, 0, 0]))
        self.assertFalse(arm.get_state()["connected"])

    def test_invalid_commands_leave_preview_unchanged(self):
        arm = self.arm
        arm.set_mode("mit")
        initial = arm.get_state()
        preview = arm.build_can_preview()
        for invalid in (math.nan, math.inf, -math.inf):
            with self.assertRaises(ValueError):
                arm.set_mit_params(kp=5, kd=.5, torque_ff_nm=invalid)
            with self.assertRaises(ValueError):
                arm.command_cartesian([0, 0, invalid], [0]*3)
            with self.assertRaises(ValueError):
                arm.step_sim(invalid)
        for speed in (True, 0, 101, 1.5):
            with self.assertRaises(ValueError):
                arm.command_joints([0]*6, speed_pct=speed)
        self.assertEqual(arm.get_state(), initial)
        self.assertEqual(arm.build_can_preview(), preview)


class TeleopTests(unittest.TestCase):
    def test_gate_filter_limits_and_release(self):
        cfg = TeleopConfig(enabled=True, source="gamepad", lpf_alpha=.5, scale_rot=2)
        adapter = TeleopInputAdapter(cfg)
        s = TeleopSample(1., True, [.01, 2, -50], [.05, 1, 20], [20]*6, 40, "gamepad")
        self.assertIsNone(NullTeleopAdapter().read_sample())
        self.assertIsNone(TeleopInputAdapter().filter_sample(s))
        first = adapter.filter_sample(s)
        self.assertEqual(first.delta_xyz_mm, [0, 1, -10])
        self.assertEqual(first.delta_rpy_deg, [0, 1, 3])
        self.assertEqual(first.delta_joints_deg, [3]*6)
        second = adapter.filter_sample(replace(s, delta_xyz_mm=[0, 2, 0], gripper_mm=90), first)
        self.assertEqual(second.delta_xyz_mm, [0, 1.5, 0])
        self.assertEqual(second.gripper_mm, 50)
        self.assertTrue(adapter.status_dict()["active"])
        for bad in (replace(s, deadman=False), replace(s, source="vr"), replace(s, ts=math.nan),
                    replace(s, delta_xyz_mm=[math.inf]*3), replace(s, gripper_mm=math.nan),
                    replace(s, delta_joints_deg=[1]*5)):
            self.assertIsNone(adapter.filter_sample(bad, second))
            self.assertFalse(adapter.status_dict()["active"])


if __name__ == "__main__":
    unittest.main()
