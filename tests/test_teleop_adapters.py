"""Synthetic snapshots only. No CAN transport or hardware fixtures."""
import math
import struct
import unittest

from deploy.robot_studio.kinematics import PIPER_H_LIMITS_DEG
from deploy.robot_studio.teleop import NullTeleopAdapter, TeleopConfig
from deploy.robot_studio.teleop_adapters import (
    GamepadTeleopAdapter, KeyboardTeleopAdapter, MasterSlaveCanTeleopAdapter,
    WebJoystickTeleopAdapter, create_teleop_adapter,
)


def enabled(**kwargs):
    kwargs.setdefault("lpf_alpha", 1.)
    return TeleopConfig(enabled=True, **kwargs)


def tick(adapter, *args, **kwargs):
    adapter.update(*args, **kwargs)
    return adapter.read_sample()


def feedback(joints, width=35., status=0):
    counts = [round(v * 1000) for v in joints]
    frames = {0x2A5 + i: struct.pack(">ii", *counts[2*i:2*i+2]) for i in range(3)}
    frames[0x2A8] = struct.pack(">ihBB", round(width * 1000), -45, status, 0)
    return frames


class AdapterTests(unittest.TestCase):
    def test_factory_routes_and_preserves_config(self):
        cfg = enabled()
        for source, cls in (("keyboard", KeyboardTeleopAdapter), ("gamepad", GamepadTeleopAdapter),
                            ("web_joystick", WebJoystickTeleopAdapter),
                            ("master_arm", MasterSlaveCanTeleopAdapter), ("none", NullTeleopAdapter)):
            with self.subTest(source=source):
                adapter = create_teleop_adapter(source, cfg)
                self.assertIsInstance(adapter, cls)
                self.assertEqual(adapter.status_dict()["source"], source)
                self.assertIsNone(adapter.read_sample())
                self.assertEqual(cfg.source, "none")
        with self.assertRaises(ValueError):
            create_teleop_adapter("unknown")
        with self.assertRaises(ValueError):
            create_teleop_adapter("keyboard", enabled(source="gamepad"))
        self.assertIsNone(tick(create_teleop_adapter("keyboard"), {"shift", "w"}))

    def test_keyboard_mapping_and_grip_reference(self):
        adapter = KeyboardTeleopAdapter(enabled(max_step_mm=4, max_step_deg=2))
        keys = {"Shift", "W", "a", "e", "o", "i", "l", "]"}
        sample = tick(adapter, keys, gripper_mm=95)
        self.assertEqual(sample.delta_xyz_mm, [4, -4, 4])
        self.assertEqual(sample.delta_rpy_deg, [-2, 2, -2])
        self.assertEqual(sample.gripper_mm, 99)
        self.assertEqual(tick(adapter, keys).gripper_mm, 100)
        self.assertIsNone(tick(adapter, {"Shift", "w"}).gripper_mm)
        sample = tick(adapter, {"shift", "w", "s", "["})
        self.assertEqual(sample.delta_xyz_mm, [0]*3)
        self.assertEqual(sample.gripper_mm, 96)
        self.assertIsNone(tick(adapter, {"w"}))
        self.assertIsNone(tick(adapter, keys).gripper_mm)
        custom = KeyboardTeleopAdapter(enabled(), deadman_key="Space")
        self.assertIsNone(tick(custom, keys))
        self.assertTrue(tick(custom, {"space", "w"}).deadman)

    def test_gamepad_curve_deadzone_scaling_and_filter(self):
        adapter = GamepadTeleopAdapter(enabled(deadzone=.2, lpf_alpha=.5, scale_pos=.8,
                                               scale_rot=2, max_step_deg=4))
        axes = dict(lb=1., lx=.6, ly=-1., rx=.2, ry=.6, rt=.1, lt=.7)
        sample = tick(adapter, axes)
        self.assertAlmostEqual(sample.delta_xyz_mm[0], 1.)
        self.assertEqual(sample.delta_xyz_mm[1], 4.)
        self.assertAlmostEqual(sample.delta_xyz_mm[2], -1.)
        self.assertEqual(sample.delta_rpy_deg[0], 0)
        self.assertAlmostEqual(sample.delta_rpy_deg[1], -1.)
        self.assertEqual(sample.delta_rpy_deg[2], 0.)
        self.assertAlmostEqual(tick(adapter, axes).delta_xyz_mm[0], 1.5)
        self.assertEqual(tick(adapter, dict(lb=True, lx=.19)).delta_xyz_mm, [0]*3)
        self.assertIsNone(tick(adapter, dict(lb="false", lx=1)))
        self.assertIsNone(tick(adapter, dict(lb=True, lt=-.2)))

    def test_browser_sticks_and_sliders(self):
        adapter = WebJoystickTeleopAdapter(enabled(max_step_deg=2))
        sample = tick(adapter, dict(deadman=True, left=dict(x=.4, y=-.2),
                                    right=dict(x=-.5, y=1), z=-1, roll=.5, gripper_mm=35))
        self.assertEqual(sample.delta_xyz_mm, [4, 2, -10])
        self.assertEqual(sample.delta_rpy_deg, [1, -2, -1])
        self.assertEqual(sample.gripper_mm, 35)
        sample = tick(adapter, dict(deadman=True, lx=1, ly=.04, gripper_mm=80))
        self.assertEqual(sample.delta_xyz_mm, [10, 0, 0])
        self.assertEqual(sample.gripper_mm, 45)
        self.assertIsNone(tick(adapter, dict(deadman=True, left=[])))
        self.assertIsNone(tick(adapter, dict(deadman="true", lx=1)))

    def test_deadman_release_clears_pending_and_filter_history(self):
        cfg = enabled(lpf_alpha=.5, require_deadman=False)
        for adapter, held, released in (
            (KeyboardTeleopAdapter(cfg), {"shift", "w"}, {"w"}),
            (GamepadTeleopAdapter(cfg), dict(lb=1, lx=1), dict(lb=0, lx=1)),
            (WebJoystickTeleopAdapter(cfg), dict(deadman=True, lx=1), dict(deadman=False, lx=1)),
        ):
            with self.subTest(source=adapter.source):
                self.assertEqual(tick(adapter, held).delta_xyz_mm[0], 5)
                adapter.update(held)
                adapter.update(released)
                self.assertFalse(adapter.status_dict()["active"])
                self.assertIsNone(adapter.read_sample())  # None is release/hold in teleop.py.
                self.assertEqual(tick(adapter, held).delta_xyz_mm[0], 5)
                self.assertIsNone(adapter.read_sample())
                self.assertFalse(adapter.status_dict()["active"])

    def test_nonfinite_rejects_whole_snapshot(self):
        for bad in (math.nan, math.inf, -math.inf):
            with self.subTest(value=bad):
                keyboard = KeyboardTeleopAdapter(enabled())
                self.assertIsNone(tick(keyboard, {"Shift", "w"}, gripper_mm=bad))
                pad = GamepadTeleopAdapter(enabled())
                for key in ("lx", "ly", "rx", "ry", "lt", "rt", "lb"):
                    self.assertIsNone(tick(pad, {**dict(lb=True, lx=1), key: bad}))
                web = WebJoystickTeleopAdapter(enabled())
                for control in (dict(z=bad), dict(right=dict(y=bad)), dict(gripper_mm=bad)):
                    self.assertIsNone(tick(web, dict(deadman=True, lx=1, **control)))
                with self.assertRaises(ValueError):
                    GamepadTeleopAdapter(curve=bad)
                with self.assertRaises(ValueError):
                    MasterSlaveCanTeleopAdapter(max_align_err_deg=bad)
                with self.assertRaises(ValueError):
                    MasterSlaveCanTeleopAdapter(joint_scale=bad)


class MasterSlaveTests(unittest.TestCase):
    def setUp(self):
        self.arm = MasterSlaveCanTeleopAdapter(enabled(), max_align_err_deg=2, joint_scale=.5)
        self.q = [1, 22, -31, 4, -5, 6]

    def follow(self, master, *, slave=None, deadman=True, grip=10):
        return tick(self.arm, feedback(master), slave_joints_deg=self.q if slave is None else slave,
                    slave_gripper_mm=grip, deadman=deadman)

    def test_alignment_then_scaled_tracking_and_bounded_grip(self):
        master = [3, 21, -30, 4, -5, 6]
        first = self.follow(master)
        self.assertEqual(first.delta_joints_deg, [0]*6)
        self.assertEqual(first.gripper_mm, 10)
        moved = [13, 19, -29, 8, -6, 4]
        sample = self.follow(moved)
        self.assertEqual(sample.delta_joints_deg, [3, -1, .5, 2, -.5, -1])
        self.assertEqual(sample.gripper_mm, 20)
        slave = [4, 21, -30.5, 6, -5.5, 5]
        sample = self.follow(moved, slave=slave, grip=30)
        self.assertEqual(sample.delta_joints_deg, [2, 0, 0, 0, 0, 0])
        self.assertEqual(sample.gripper_mm, 35)
        self.assertIsNone(self.follow(moved, grip=None).gripper_mm)

    def test_reject_takeover_and_recheck_after_release_or_missed_tick(self):
        far = self.q[:-1] + [8.001]
        self.assertIsNone(self.follow(far))
        self.assertFalse(self.arm.status_dict()["active"])
        self.assertIsNotNone(self.follow(self.q))
        self.assertGreater(self.follow(far).delta_joints_deg[-1], 0)
        self.assertIsNone(self.follow(far, deadman=False))
        self.assertIsNone(self.follow(far))
        self.assertIsNotNone(self.follow(self.q))
        self.assertIsNone(self.arm.read_sample())
        self.assertIsNone(self.follow(far))

    def test_limits_before_and_after_filter(self):
        self.arm = MasterSlaveCanTeleopAdapter(enabled(lpf_alpha=.5, scale_rot=2), joint_scale=3)
        self.follow(self.q)
        high = [bounds[1] for bounds in PIPER_H_LIMITS_DEG]
        near = [q - .125 for q in high]
        self.assertEqual(self.follow(high).delta_joints_deg, [3]*6)
        self.assertEqual(self.follow(high, slave=near).delta_joints_deg, [.125]*6)
        self.assertEqual(self.follow(high, slave=high).delta_joints_deg, [0]*6)
        self.assertEqual(self.follow(high).delta_joints_deg, [3]*6)
        # The previous positive step must not leak into a small negative correction.
        reversed_pose = [q - .25 for q in self.q]
        self.assertEqual(self.follow(reversed_pose).delta_joints_deg, [0]*6)
        self.assertTrue(all(d < 0 for d in self.follow(reversed_pose).delta_joints_deg))
        for i, bounds in enumerate(PIPER_H_LIMITS_DEG):
            for value in (bounds[0] - .001, bounds[1] + .001):
                invalid = self.q.copy()
                invalid[i] = value
                self.assertIsNone(self.follow(invalid, slave=invalid))
                self.assertIsNone(self.follow(self.q, slave=invalid))

    def test_disabled_before_read_cannot_latch_alignment(self):
        self.arm.update(feedback(self.q), slave_joints_deg=self.q, deadman=True)
        self.arm.config.enabled = False
        self.assertIsNone(self.arm.read_sample())
        self.arm.config.enabled = True
        self.assertIsNone(self.follow([20] + self.q[1:]))
        self.assertEqual(self.follow(self.q).delta_joints_deg, [0]*6)

    def test_overflow_does_not_saturate_into_motion(self):
        self.arm = MasterSlaveCanTeleopAdapter(enabled(), joint_scale=1e308)
        self.follow(self.q)
        self.assertIsNone(self.follow([20] + self.q[1:]))
        self.assertIsNone(self.follow([20] + self.q[1:]))

    def test_malformed_or_partial_feedback_disarms(self):
        frames = feedback(self.q)
        bad_frames = [feedback(self.q, width=-1), feedback(self.q, status=1)]
        for ident in frames:
            bad_frames.append({i: b for i, b in frames.items() if i != ident})
            bad_frames.append({**frames, ident: bytes(7)})
        for snapshot in bad_frames:
            self.assertIsNotNone(self.follow(self.q))
            self.assertIsNone(tick(self.arm, snapshot, slave_joints_deg=self.q, deadman=True))
            self.assertIsNone(self.follow([20] + self.q[1:]))
        for bad in (math.nan, math.inf, -math.inf):
            self.assertIsNone(self.follow(self.q, slave=[bad] + self.q[1:]))
            self.assertIsNone(self.follow(self.q, grip=bad))
        self.assertIsNone(self.follow(self.q, slave=[]))
        self.assertIsNone(self.follow(self.q, deadman=1))


if __name__ == "__main__":
    unittest.main()
