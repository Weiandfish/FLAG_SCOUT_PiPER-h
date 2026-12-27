"""Loopback Studio and fake USB endpoints only. No vendor imports or hardware."""

from collections import deque
from concurrent.futures import ThreadPoolExecutor
import http.client
import json
import math
import struct
import sys
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from deploy import piper_go_home as home
from deploy.robot_studio import hardware_hub as hub
from deploy.robot_studio import live_piper as live
from deploy.robot_studio.kinematics import pack_cartesian_ctrl_frames, pack_mit_v3_frame
from deploy.robot_studio.server import create_server


CURRENTS = [-29, 529, -1115, 31, -791, 68]
POSE = [10, 35, -23, 4, -5, 6]
MIT = (0x151, bytes.fromhex("01 06 00 ad 00 00 00 00"))
XYZ, RPY = [100, -200, 300], [45, 60, -90]
CAPS = [3.5, 6.5, 6.5, 3.5, 3.5, 3.5]
GOLDEN = dict(kp=0., kd=.1, grav_gain=sum([1., 1., .95, 1., 1.1, 1.])/6,
              grav_gains=[1., 1., .95, 1., 1.1, 1.], friction_gain=6.2/6,
              friction_gains=[1.2, 1., 1., 1., 1., 1.])


def packet(ident, data, echo=0xFFFFFFFF):
    return struct.pack("<IIB3x8s", echo, ident, 8, data)


def hold(q):
    return [(0x151, bytes.fromhex("01 01 0f 00 00 00 00 00")), *home.pack_joint_ctrl_frames(q)]


class FakeDevice:
    def __init__(self, *, scout=False):
        self.scout = scout
        self.rx = deque()
        self.tx = []
        self.closed = self.paused = self.pending = False
        self.enabled = True
        self.fault = 0
        self.q = POSE[:]
        self.speeds = [-1000 + j for j in range(6)]
        self.next_sample = 0
        self.ignored = set()
        self.follow = False

    def sample(self):
        if self.scout:
            frames = {0x211: bytes.fromhex("00 01 00 f0 00 00 00 00"), 0x221: bytes(8)}
        else:
            frames = {0x2A1: bytes.fromhex("01 00 01 00 00 00") + self.fault.to_bytes(2, "big"),
                      0x2A8: struct.pack(">ii", 12400, 0)}
            for first, values in [(0x2A2, XYZ + RPY),
                                  (0x2A5, self.q), (0x2AA, [1, 2, -3, 4, -5, 6])]:
                for j, (_, data) in enumerate(home.pack_joint_ctrl_frames(values)):
                    frames[first + j] = data
            for j, current in enumerate(CURRENTS):
                frames[0x261 + j] = bytes(5) + bytes([64 if self.enabled else 0, 0, 0])
                frames[0x251 + j] = struct.pack(">hhi", self.speeds[j], current, -120000 + j)
        for ident, data in frames.items():
            if ident not in self.ignored:
                self.rx.append(packet(ident, data))

    def read(self, ep, size, timeout):
        assert hub.HardwareHub._USB_LOCK._is_owned()
        assert (ep, size) == (0x81, 64) and not self.closed
        self.pending = False
        if not self.paused and time.monotonic() >= self.next_sample:
            self.next_sample = time.monotonic() + .01
            self.sample()
        if self.rx:
            return self.rx.popleft()
        raise TimeoutError

    def write(self, ep, raw, timeout):
        assert hub.HardwareHub._USB_LOCK._is_owned()
        assert ep == 2 and timeout == 150 and not self.closed and not self.scout and not self.pending
        echo, ident, dlc, data = struct.unpack("<IIB3x8s", raw)
        assert echo == 0 and dlc == 8
        self.pending = True
        self.tx.append((ident, data))
        self.rx.append(raw)
        if self.follow and 0x155 <= ident <= 0x157:
            idx = (ident - 0x155) * 2
            self.q[idx:idx+2] = [v / 1000 for v in struct.unpack(">ii", data)]
        return len(raw)

    def close(self):
        assert hub.HardwareHub._USB_LOCK._is_owned()
        assert not self.pending
        self.closed = True


class FakeTest(unittest.TestCase):
    def setUp(self):
        self.dev = FakeDevice()
        self.scout = FakeDevice(scout=True)
        # Block even accidental real opens from a future server change.
        def fake_connect(serial, bitrate, *, silent):
            if serial == hub.agilex_status.SCOUT:
                self.assertEqual((bitrate, silent), (500_000, True))
                return live.CandleLight(self.scout)
            raise AssertionError("unexpected transport")
        guard = patch.object(live.CandleLight, "connect", side_effect=fake_connect)
        guard.start()
        self.addCleanup(guard.stop)
        self.bridge = live.LivePiPERBridge(transport_factory=self.factory)
        self.addCleanup(self.bridge.close)

    def factory(self, serial, bitrate):
        self.assertEqual((serial, bitrate), ("002D00194548570320353731", 1_000_000))
        return self.dev

    def wait_for(self, predicate, timeout=1):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return
            time.sleep(.004)
        self.fail("timed out waiting for simulated feedback")


class BridgeTests(FakeTest):
    def test_gripper_v3_wire_format_and_limits(self):
        pack = live.pack_gripper_v3_frame
        self.assertEqual(pack(100, 3), (0x159, bytes.fromhex("00 01 86 a0 0b b8 01 00")))
        self.assertEqual(pack(0, .5, enable=False), (0x159, bytes.fromhex("00 00 00 00 01 f4 00 00")))
        self.assertEqual(pack(12.3456, 1.2346), (0x159, struct.pack(">iHBB", 12346, 1235, 1, 0)))
        self.assertEqual(pack(25), (0x159, struct.pack(">iHBB", 25000, 1000, 1, 0)))
        for stroke, effort in [(-.0001, 1), (100.0001, 1), (50, .4999), (50, 3.0001),
                               (math.nan, 1), (1, math.inf), (False, 1), (50, True)]:
            with self.subTest(stroke=stroke, effort=effort), self.assertRaises(ValueError):
                pack(stroke, effort)
        with self.assertRaises(ValueError):
            pack(25, enable=1)

    def test_move_j_interpolation_and_timed_hold(self):
        self.dev.follow = True
        self.dev.ignored.update(range(0x2A2, 0x2A5))  # No Cartesian feedback required.
        self.bridge.connect()
        target = [30, 15, -32, 0, 6, -8]
        self.bridge.move_joints(target, speed_pct=60, hold_s=.18)
        self.assertEqual(self.dev.tx[:4], [(0x151, bytes.fromhex("01 01 3c 00 00 00 00 00")),
                                           *home.pack_joint_ctrl_frames(POSE)])
        self.assertEqual(self.bridge._duration, 1.)
        snap = self.bridge.snapshot()
        self.assertTrue(snap["joints_active"])
        self.assertEqual(snap["live_motion"], "move_j")
        self.assertFalse(snap["ee_active"] or snap["home_active"])
        with self.assertRaises(RuntimeError):
            self.bridge.move_joints(POSE)
        self.wait_for(lambda: self.bridge.snapshot()["angles_deg"] == target, timeout=2)
        self.assertTrue(self.bridge.snapshot()["joints_active"])
        self.wait_for(lambda: not self.bridge.snapshot()["joints_active"])
        values = [struct.unpack(">ii", data)[0] for i, data in self.dev.tx if i == 0x155]
        self.assertEqual(values, sorted(values))
        self.assertGreater(len(set(values)), 15)
        self.assertGreaterEqual(values.count(30000), 3)
        self.assertEqual(self.dev.tx[-4:], hold(target))
        self.assertIsNone(self.bridge.snapshot()["live_motion"])
        self.assertIsNone(self.bridge.snapshot()["alarm"])

    def test_move_j_limits_speed_duration_and_interruptions(self):
        self.bridge.connect()
        for i, (low, high) in enumerate(home.PIPER_H_SOFT_RANGE_DEG):
            for angle in (low - .001, high + .001, math.nan, math.inf):
                q = POSE[:]
                q[i] = angle
                with self.subTest(i=i, angle=angle), self.assertRaises(ValueError):
                    self.bridge.move_joints(q)
        for speed in (0, 61, True, 1.5):
            with self.assertRaises(ValueError):
                self.bridge.move_joints(POSE, speed_pct=speed)
        for seconds in (0, -1, math.nan, math.inf, True):
            with self.assertRaises(ValueError):
                self.bridge.move_joints(POSE, hold_s=seconds)
        with self.assertRaises(ValueError):
            self.bridge.move_joints(POSE[:-1])
        self.assertFalse(self.dev.tx)
        target = [154, -5, 5, -127, 90, 170]
        self.bridge.move_joints(target, speed_pct=1)
        self.assertEqual(self.bridge._duration, 15.)
        self.bridge.stop_drag()
        self.assertEqual(self.dev.tx[-4:], hold(POSE))
        self.bridge.move_joints(target, speed_pct=60)
        self.assertTrue(1 < self.bridge._duration < 15)
        self.dev.q = [8, 34, -23, 4, -5, 6]
        self.wait_for(lambda: self.bridge.snapshot()["angles_deg"] == self.dev.q)
        self.bridge.close()
        self.assertEqual(self.dev.tx[-4:], hold(self.dev.q))

    def test_move_j_tracking_error_locks_measured_pose(self):
        self.bridge.connect()
        self.bridge.move_joints([100, *POSE[1:]])
        with self.assertLogs(level="ERROR"):
            self.dev.q = [-26, *POSE[1:]]
            self.wait_for(lambda: not self.bridge.snapshot()["joints_active"])
        self.assertIn("跟踪误差", self.bridge.snapshot()["alarm"])
        self.assertEqual(self.dev.tx[-4:], hold(self.dev.q))

    def test_gripper_repeats_independently_of_motion(self):
        self.bridge.connect()
        for mode, begin in [(None, lambda: None), ("drag", self.bridge.start_drag),
                            ("home", self.bridge.run_home),
                            ("move_p", lambda: self.bridge.move_cartesian(XYZ, RPY)),
                            ("mit", lambda: self.bridge.move_mit_hold(POSE)),
                            ("move_j", lambda: self.bridge.move_joints(POSE))]:
            with self.subTest(mode=mode):
                begin()
                start = len(self.dev.tx)
                self.bridge.command_gripper(32.5, 1.5)
                frame = (0x159, struct.pack(">iHBB", 32500, 1500, 1, 0))
                self.wait_for(lambda: self.dev.tx[start:].count(frame) == 3)
                if mode is None:
                    self.assertEqual(self.dev.tx, [frame] * 3)
                self.assertEqual(self.bridge.snapshot()["live_motion"], mode)
                self.bridge.stop_drag()

    def test_gripper_repeats_survive_timed_finish_but_not_stop(self):
        self.bridge.connect()
        with live._USB_LOCK:
            self.bridge.move_cartesian(XYZ, RPY, hold_s=.01)
            self.bridge.command_gripper(24)
        frame = live.pack_gripper_v3_frame(24)
        self.wait_for(lambda: self.dev.tx.count(frame) == 3)
        self.assertEqual(self.dev.tx[-7:], [frame, *hold(POSE), frame, frame])
        with live._USB_LOCK:
            self.bridge.command_gripper(32)
            self.bridge.stop_drag()
        time.sleep(.06)
        self.assertEqual(self.dev.tx.count(live.pack_gripper_v3_frame(32)), 1)

    def test_gripper_rejects_invalid_faulted_and_stale_feedback(self):
        with self.assertRaises(RuntimeError):
            self.bridge.command_gripper(20)
        self.dev.fault = 1
        self.bridge.connect()
        with self.assertRaises(RuntimeError):
            self.bridge.command_gripper(20)
        self.dev.fault = 0
        self.wait_for(lambda: self.bridge.snapshot()["error_code"] == 0)
        with self.assertRaises(ValueError):
            self.bridge.command_gripper(20, math.nan)
        self.dev.paused = True
        self.wait_for(lambda: not self.bridge.snapshot()["connected"])
        with self.assertRaises(RuntimeError):
            self.bridge.command_gripper(20)
        with self.assertRaises(RuntimeError):
            self.bridge.move_joints(POSE)
        self.assertFalse(self.dev.tx)

    def test_cartesian_native_refresh_and_timed_hold(self):
        self.assertEqual(live.LIVE_EE_DEFAULTS, dict(move_p_speed_pct=60, move_l_speed_pct=50))
        self.bridge.connect()
        target = [190, -80, 300]  # Exactly 150 mm in 3D.
        frames = pack_cartesian_ctrl_frames(target, RPY)
        for linear, mode, speed in [(False, 0, 60), (True, 2, 50)]:
            start = len(self.dev.tx)
            self.bridge.move_cartesian(target, RPY, linear=linear, hold_s=.12)
            self.assertTrue(self.bridge.snapshot()["ee_active"])
            self.wait_for(lambda: not self.bridge.snapshot()["ee_active"])
            tx = self.dev.tx[start:]
            self.assertEqual(tx[0], (0x151, bytes([1, mode, speed, 0, 0, 0, 0, 0])))
            self.assertGreaterEqual(len(tx), 11)
            self.assertEqual(tx[1:-4], frames * ((len(tx)-5)//3))
            self.assertEqual(tx[-4:], hold(POSE))

    def test_cartesian_distance_input_and_feedback_guards(self):
        self.bridge.connect()
        for xyz, rpy, options in [
            ([190, -80, 300.01], RPY, {}), ([251, -200, 300], RPY, {}),
            ([math.nan, 0, 0], RPY, {}), (XYZ, [0, math.inf, 0], {}),
            (XYZ, RPY, {"speed_pct": True}), (XYZ, RPY, {"speed_pct": 101}),
            (XYZ, RPY, {"linear": 1}), (XYZ, RPY, {"hold_s": math.nan}),
        ]:
            with self.subTest(xyz=xyz, rpy=rpy, options=options), self.assertRaises(ValueError):
                self.bridge.move_cartesian(xyz, rpy, **options)
        self.dev.ignored.add(0x2A3)
        self.wait_for(lambda: self.bridge.snapshot()["end_pose"] is None)
        with self.assertRaises(RuntimeError):
            self.bridge.move_cartesian(XYZ, RPY)
        self.assertFalse(self.dev.tx)

    def test_timed_commands_never_auto_enable_or_start_faulted(self):
        self.dev.enabled = False
        self.bridge.connect()
        for enabled, fault in [(False, 0), (True, 2)]:
            self.dev.enabled, self.dev.fault = enabled, fault
            self.wait_for(lambda: self.bridge.snapshot()["error_code"] == fault)
            with self.assertRaises(RuntimeError):
                self.bridge.move_cartesian(XYZ, RPY)
            with self.assertRaises(RuntimeError):
                self.bridge.move_joints(POSE)
            with self.assertRaises(RuntimeError):
                self.bridge.move_mit_hold(POSE, preset="crisp")
            self.assertEqual(self.bridge.snapshot()["mit_preset"], "balanced")
        self.assertFalse(self.dev.tx)

    def test_failed_mit_start_preserves_preset_and_locks(self):
        self.bridge.connect()
        write = self.dev.write

        def fail_mit(ep, raw, timeout):
            if struct.unpack_from("<I", raw, 4)[0] == 0x15C:
                raise TimeoutError("FIFO")
            return write(ep, raw, timeout)

        with patch.object(self.dev, "write", fail_mit), self.assertLogs(level="ERROR"):
            with self.assertRaisesRegex(RuntimeError, "FIFO"):
                self.bridge.move_mit_hold(POSE, preset="soft")
        self.assertEqual(self.bridge.snapshot()["mit_preset"], "balanced")
        self.assertFalse(self.bridge.snapshot()["ee_active"])
        self.assertEqual(self.dev.tx[-4:], hold(POSE))

    def test_mit_presets_wire_gains_gravity_caps_and_timeout(self):
        expected = {
            "soft": dict(kp=[.5]*3 + [5.]*3, kd=[.04]*3 + [.40]*3),
            "balanced": dict(kp=[1.5]*3 + [14.]*3, kd=[.08]*3 + [.65]*3),
            "crisp": dict(kp=[3.]*3 + [26.]*3, kd=[.12]*3 + [.90]*3),
        }
        self.assertEqual(live.LIVE_MIT_PRESETS, expected)
        self.bridge.connect()
        target = [10, 35, -22, 4, -4, 6]
        torques = [3.5, -6.5, .95*1.65, 1., 1.1*1.85, -3.5]
        for preset, gains in expected.items():
            start = len(self.dev.tx)
            with patch.object(live, "estimate_gravity_compensation_nm", return_value=[8, -9, 1, 1, 1, -6]) as g:
                kwargs = {} if preset == "balanced" else {"preset": preset}
                self.bridge.move_mit_hold(target, hold_s=.1, **kwargs)
                g.assert_called_with(POSE, payload_kg=.6)
                self.assertEqual(self.bridge.snapshot()["mit_preset"], preset)
                self.assertEqual(self.bridge.snapshot()["ff_torques_nm"], torques)
                self.wait_for(lambda: self.dev.tx[-4:] == hold(POSE) and len(self.dev.tx) > start)
            batch = [pack_mit_v3_frame(i+1, math.radians(q), 0, gains["kp"][i], gains["kd"][i],
                                       torques[i], max_abs_torque_nm=CAPS[i]) for i, q in enumerate(target)]
            self.assertEqual(self.dev.tx[start:start+13], [MIT, *batch, *batch])
            self.assertEqual(self.bridge.snapshot()["drag_params"], GOLDEN)

    def test_mit_invalid_and_close_with_new_measurement(self):
        self.bridge.connect()
        for target, kwargs in [([0]*5, {}), ([math.inf]*6, {}), ([180]*6, {}),
                               (POSE, {"preset": "bad"}), (POSE, {"hold_s": 0})]:
            with self.assertRaises(ValueError):
                self.bridge.move_mit_hold(target, **kwargs)
        self.assertFalse(self.dev.tx)
        self.bridge.move_mit_hold(POSE)
        self.dev.q = [11, 36, -22, 4, -5, 6]
        self.wait_for(lambda: self.bridge.snapshot()["angles_deg"] == self.dev.q)
        self.bridge.close()
        self.assertEqual(self.dev.tx[-4:], hold(self.dev.q))

    def test_cartesian_feedback_loss_aborts_even_with_live_joints(self):
        self.bridge.connect()
        self.bridge.move_cartesian(XYZ, RPY)
        with self.assertLogs(level="ERROR"):
            self.dev.ignored.add(0x2A4)
            self.wait_for(lambda: not self.bridge.snapshot()["ee_active"])
        self.assertIn("超时", self.bridge.snapshot()["alarm"])
        self.assertEqual(self.dev.tx[-4:], hold(POSE))

    def test_read_only_native_and_motor_feedback_ignores_echo(self):
        self.dev.sample()
        self.dev.rx.extend([b"bad", packet(0x2A1, bytes([255]) * 8, echo=42)])
        self.bridge.connect()
        state = self.bridge.snapshot()
        self.assertTrue(state["connected"])
        self.assertEqual([state[k] for k in ("ctrl_mode", "arm_status", "move_mode", "error_code")],
                         [1, 0, 1, 0])
        self.assertEqual(state["enabled_joints"], list(range(1, 7)))
        self.assertEqual(state["angles_deg"], POSE)
        self.assertEqual(state["gripper_mm"], 12.4)
        self.assertEqual(state["end_pose"], dict(xyz_mm=[100, -200, 300],
                                                 rpy_deg=[45, 60, -90], source="native"))
        self.assertEqual(state["native_ik_joints_deg"], [1, 2, -3, 4, -5, 6])
        self.assertEqual(state["motor_currents_a"], [x / 1000 for x in CURRENTS])
        self.assertEqual(state["motor_speeds_rad_s"][1], -.999)
        self.assertEqual(state["motor_positions_rad"][2], -119.998)
        self.bridge.close()
        self.assertTrue(self.dev.closed)
        self.assertFalse(self.dev.tx)

    def test_drag_sequence_defaults_update_and_measured_hold(self):
        self.dev.speeds = [0]*6
        self.bridge.connect()
        with patch.object(live, "estimate_gravity_compensation_nm", return_value=[1.]*6):
            self.bridge.start_drag()
        self.assertEqual(self.bridge.snapshot()["drag_params"], GOLDEN)
        self.assertEqual(self.dev.tx[0], MIT)
        torques = [1., 2.05, 1.65*.95, 1., 1.85*1.1, 1.]
        for i, q in enumerate(POSE, 1):
            self.assertEqual(self.dev.tx[i], pack_mit_v3_frame(
                i, math.radians(q), 0, 0, .004 if i <= 3 else .04, torques[i-1],
                max_abs_torque_nm=CAPS[i-1]))
        with patch.object(live, "estimate_gravity_compensation_nm", return_value=[20, -20, 2, 0, 0, 0]):
            self.bridge.update_drag_params(kp=90, kd=-1, grav_gain=.5)
            self.assertEqual(self.bridge.snapshot()["drag_params"],
                             dict(GOLDEN, kp=8, kd=0., grav_gain=.5, grav_gains=[.5]*6))
            self.wait_for(lambda: any(i == 0x15C and int.from_bytes(d, "big") & 4095 > 2100
                                      for i, d in self.dev.tx[7:]))
            with hub.HardwareHub._USB_LOCK:
                batch = self.dev.tx[-6:]
            self.assertEqual([i for i, _ in batch], list(range(0x15A, 0x160)))
            for (_, data), target, cap in zip(batch, [3.5, -6.5, 1.65, 0., 0., 0.], CAPS):
                word = int.from_bytes(data, "big")
                torque = (word & 4095) * 32 / 4095 - 16
                self.assertLessEqual(abs(torque), cap)
                self.assertAlmostEqual(torque, target, delta=.008)
                self.assertGreaterEqual(((word >> 12) & 4095) * 10 / 4095 - 5, 0.)
                self.assertLessEqual(((word >> 24) & 4095) * 500 / 4095, 8)
        self.dev.q = [2, 11, -34, -5, 6, 7]
        self.wait_for(lambda: self.bridge.snapshot()["angles_deg"] == self.dev.q)
        self.bridge.stop_drag()
        self.assertFalse(self.bridge.snapshot()["drag_active"])
        self.assertEqual(self.dev.tx[-4:], hold(self.dev.q))
        n = len(self.dev.tx)
        self.bridge.stop_drag()
        time.sleep(.04)
        self.assertEqual(len(self.dev.tx), n)

    def test_enable_requires_feedback_and_close_holds(self):
        self.dev.enabled = False
        self.bridge.connect()
        self.bridge.start_drag(kp=-4, kd=100, grav_gain=-1)
        self.assertEqual(self.dev.tx[0], (0x471, bytes.fromhex("07 02 00 00 00 00 00 00")))
        self.assertNotIn(MIT, self.dev.tx)
        self.assertEqual(self.bridge.snapshot()["drag_params"],
                         dict(GOLDEN, kd=2.5, grav_gain=0., grav_gains=[0.]*6))
        self.dev.enabled = True
        self.wait_for(lambda: self.bridge.snapshot()["drag_active"])
        self.assertIn(MIT, self.dev.tx)
        self.bridge.close()
        self.assertEqual(self.dev.tx[-4:], hold(POSE))
        self.assertNotIn(home.pack_enable_frame(False), self.dev.tx)

    def test_friction_gain_freshness_caps_and_hot_swap(self):
        self.dev.speeds = [32000, -32000, 0, 10, -600, 800]
        self.dev.ignored.add(0x256)
        self.bridge.connect()
        self.bridge.start_drag(friction_gain=9, kd=0., grav_gain=0.)
        state = self.bridge.snapshot()
        self.assertEqual(state["drag_params"]["friction_gain"], 1.5)
        expected = [.65, -.65, 0., 0., -1.5 * (.10 * math.tanh(12) + .015), 0.]
        for i, (actual, target) in enumerate(zip(state["ff_torques_nm"], expected)):
            self.assertAlmostEqual(actual, target)
            self.assertEqual(self.dev.tx[i+1], pack_mit_v3_frame(
                i+1, math.radians(POSE[i]), 0, 0, 5/4095, target, max_abs_torque_nm=CAPS[i]))
            word = int.from_bytes(self.dev.tx[i+1][1], "big")
            self.assertAlmostEqual((word & 4095) * 32 / 4095 - 16, target, delta=.008)
        model = dict(loaded=True, model_type="test", cv_rmse_nm=.02,
                     predict=lambda q: [3.4, -3.4, .5, 0., 0., 0.])
        self.bridge.update_drag_params(grav_gain=1., grav_calib=model)
        self.wait_for(lambda: self.bridge.snapshot()["ff_torques_nm"][:3] == [3.5, -3.4-.65, .5])
        self.assertNotIn("predict", self.bridge.snapshot()["grav_calib"])
        self.dev.ignored.add(0x251)
        self.wait_for(lambda: self.bridge.snapshot()["ff_torques_nm"][0] == 3.4)
        self.assertTrue(self.bridge.snapshot()["drag_active"])
        self.bridge.set_grav_calib(None)
        self.bridge.update_drag_params(friction_gain=-1, grav_gain=0.)
        self.wait_for(lambda: self.bridge.snapshot()["ff_torques_nm"] == [0.] * 6)
        self.assertFalse(self.bridge.snapshot()["grav_calib"]["loaded"])
        self.bridge.stop_drag()
        self.assertEqual(self.dev.tx[-4:], hold(POSE))

    def test_bad_predictor_cannot_shorten_drag_batch_or_send_nan(self):
        self.bridge.connect()
        model = dict(loaded=True, model_type="test", cv_rmse_nm=.1, predict=lambda q: [math.nan]*6)
        with self.assertLogs(level="ERROR"), self.assertRaises(RuntimeError):
            self.bridge.start_drag(grav_gain=1., grav_calib=model)
        self.assertEqual(self.dev.tx, [MIT, *hold(POSE)])
        self.assertEqual(self.bridge.snapshot()["ff_torques_nm"], [0.] * 6)

    def test_fault_latches_even_if_next_status_is_clear(self):
        self.bridge.connect()
        self.bridge.start_drag()
        with self.assertLogs(level="ERROR"):
            with hub.HardwareHub._USB_LOCK:
                self.dev.rx.extend([packet(0x2A1, bytes.fromhex("01 00 01 00 00 00 01 03")),
                                    packet(0x2A1, bytes(8))])
            self.wait_for(lambda: not self.bridge.snapshot()["drag_active"])
        self.assertIn("0103", self.bridge.snapshot()["alarm"])
        self.assertEqual(self.dev.tx[-4:], hold(POSE))

    def test_no_start_with_fault_or_incomplete_feedback(self):
        self.dev.fault = 2
        self.bridge.connect()
        with self.assertRaises(RuntimeError):
            self.bridge.start_drag()
        self.dev.ignored.add(0x2A6)
        self.dev.fault = 0
        self.wait_for(lambda: not self.bridge.snapshot()["connected"])
        with self.assertRaises(RuntimeError):
            self.bridge.run_home()
        self.assertFalse(self.dev.tx)

    def test_missing_joint_pair_times_out_despite_traffic(self):
        self.bridge.connect()
        self.bridge.start_drag()
        with self.assertLogs(level="ERROR"):
            self.dev.ignored.add(0x2A7)
            self.wait_for(lambda: not self.bridge.snapshot()["drag_active"])
        self.assertIn("超时", self.bridge.snapshot()["alarm"])
        self.assertEqual(self.dev.tx[-4:], hold(POSE))

    def test_tx_echo_only_cannot_feed_watchdog(self):
        self.bridge.connect()
        self.bridge.start_drag()
        with self.assertLogs(level="ERROR"):
            self.dev.paused = True
            self.wait_for(lambda: not self.bridge.snapshot()["drag_active"])
        self.assertFalse(self.bridge.snapshot()["connected"])
        self.assertEqual(self.dev.tx[-4:], hold(POSE))

    def test_write_timeout_aborts_and_retries_hold(self):
        self.bridge.connect()
        write = self.dev.write
        failures = [0x15C, 0x155]

        def flaky(ep, raw, timeout):
            if failures and struct.unpack_from("<I", raw, 4)[0] == failures[0]:
                failures.pop(0)
                self.dev.pending = True
                raise TimeoutError("FIFO")
            return write(ep, raw, timeout)

        with patch.object(self.dev, "write", flaky), self.assertLogs(level="ERROR"):
            with self.assertRaisesRegex(RuntimeError, "FIFO"):
                self.bridge.start_drag()
        self.assertFalse(failures)
        self.assertFalse(self.bridge.snapshot()["drag_active"])
        self.assertEqual(self.dev.tx[-4:], hold(POSE))

    def test_home_interpolation_completes(self):
        self.dev.follow = True
        self.bridge.connect()
        self.bridge.run_home(duration_s=2, speed_pct=12)
        self.assertEqual(self.dev.tx[:4], [home.pack_motion_ctrl_2(12), *hold(POSE)[1:]])
        self.wait_for(lambda: not self.bridge.snapshot()["home_active"], timeout=4)
        self.wait_for(lambda: self.bridge.snapshot()["angles_deg"] == [0] * 6)
        self.assertFalse(self.bridge.snapshot()["alarm"])
        values = [struct.unpack(">ii", data)[0] for i, data in self.dev.tx if i == 0x155]
        self.assertEqual(values, sorted(values, reverse=True))
        self.assertGreater(len(set(values)), 20)
        self.assertEqual(values[-1], 0)


class StudioLiveTests(FakeTest):
    def start(self, allow=True, readonly=True, **options):
        factory = patch.object(hub, "LivePiPERBridge", return_value=self.bridge)
        factory.start()
        self.addCleanup(factory.stop)
        server = create_server(port=0, live_readonly=readonly, allow_live_arm=allow, **options)
        self.addCleanup(server.server_close)
        worker = threading.Thread(target=server.serve_forever, args=(.01,), daemon=True)
        worker.start()
        self.addCleanup(worker.join, 2)
        self.addCleanup(server.shutdown)
        self.address = server.server_address
        if readonly:
            self.wait_for(lambda: self.state()["bases"]["base_0"]["can_ready"])

    def request(self, path, body=None, status=200):
        conn = http.client.HTTPConnection(*self.address, timeout=2)
        try:
            conn.request("GET" if body is None else "POST", "/api/" + path,
                         None if body is None else json.dumps(body), {"Content-Type": "application/json"})
            response = conn.getresponse()
            data = json.loads(response.read())
            self.assertEqual(response.status, status, data)
            return data
        finally:
            conn.close()

    def state(self):
        return self.request("state")

    def test_sim_preset_preview_and_armed_without_bridge(self):
        self.start(readonly=False)
        arm = "arm/arm_0/"
        self.request("system/arm_live", {"armed": True})
        self.assertTrue(self.request(arm + "cartesian", dict(xyz_mm=XYZ, rpy_deg=RPY))["preview_only"])
        self.assertTrue(self.request(arm + "mit_preset", {"preset": "crisp"})["preview_only"])
        state = self.state()["arms"]
        self.assertEqual(state["arm_0"]["mit_preset"], "crisp")
        self.assertFalse(state["arm_0"]["ee_active"])
        self.assertEqual(state["arm_1"]["mit_preset"], "balanced")
        frames = self.request(arm + "preview_can", {})["frames"]
        self.assertEqual(frames[0]["data"], MIT[1].hex(" "))
        for frame, kd in zip(frames[1:], [.12]*3 + [.9]*3, strict=True):
            word = int.from_bytes(bytes.fromhex(frame["data"]), "big")
            self.assertEqual((word >> 12) & 4095, int((kd + 5)*4095/10))
        self.assertIsNone(self.bridge._bus)
        self.assertFalse(self.dev.tx or self.scout.tx)

    def test_live_joints_gripper_routes_targets_and_estop(self):
        self.start()
        arm = "arm/arm_0/"
        target = [22, 38, -22, 0, 3, 0]
        for action, body in [("joints", dict(joints_deg=target)), ("gripper", dict(stroke_mm=50))]:
            self.assertTrue(self.request(arm + action, body)["preview_only"])
        self.request("system/arm_live", {"armed": True})
        self.assertTrue(self.request("arm/arm_1/joints", dict(joints_deg=target))["preview_only"])
        self.assertTrue(self.request("arm/arm_1/gripper", dict(stroke_mm=20))["preview_only"])
        self.request(arm + "joints", dict(joints_deg=target, speed_pct=61), 400)
        self.request(arm + "joints", dict(joints_deg=target, hold_s=0), 400)
        self.request(arm + "gripper", dict(stroke_mm=30, effort_nm=.49), 400)
        self.assertFalse(self.dev.tx or self.scout.tx)

        result = self.request(arm + "joints", dict(joints_deg=target, speed_pct=42, hold_s=.5))
        self.assertFalse(result["preview_only"])
        self.assertEqual(self.dev.tx[0], (0x151, bytes([1, 1, 42, 0, 0, 0, 0, 0])))
        self.request(arm + "calib/start", {}, 409)
        self.request(arm + "joints", dict(joints_deg=POSE), 409)
        self.assertFalse(self.request(arm + "gripper", dict(stroke_mm=40, effort_nm=2))["preview_only"])
        self.wait_for(lambda: self.dev.tx.count(live.pack_gripper_v3_frame(40, 2)) == 3)
        self.dev.q = [11, *POSE[1:]]
        self.wait_for(lambda: self.state()["arms"]["arm_0"]["joints_deg"] == self.dev.q)
        state = self.state()["arms"]["arm_0"]
        self.assertTrue(state["joints_active"])
        self.assertEqual((state["live_motion"], state["mode"]), ("move_j", "move_j"))
        self.assertEqual(state["target_joints_deg"], target)
        self.assertEqual(state["target_gripper_mm"], 40)
        self.assertEqual(state["speed_pct"], 42)
        self.request("system/estop", {})
        self.assertEqual(self.dev.tx[-4:], hold(self.dev.q))
        stopped = self.state()["arms"]["arm_0"]
        self.assertFalse(stopped["joints_active"])
        self.assertIsNone(stopped["live_motion"])
        self.request(arm + "gripper", dict(stroke_mm=5), 409)
        self.request(arm + "joints", dict(joints_deg=POSE), 409)
        self.assertFalse(self.scout.tx)

    def test_cartesian_feedback_preserves_joint_target_until_stop(self):
        self.start()
        self.request("system/arm_live", {"armed": True})
        for linear, mode in [(False, "move_p"), (True, "move_l")]:
            before = self.state()["arms"]["arm_0"]["target_joints_deg"]
            self.request("arm/arm_0/cartesian", dict(xyz_mm=XYZ, rpy_deg=RPY, linear=linear))
            self.dev.q = [before[0] + 2, *POSE[1:]]
            self.wait_for(lambda: self.state()["arms"]["arm_0"]["joints_deg"] == self.dev.q)
            state = self.state()["arms"]["arm_0"]
            self.assertEqual(state["live_motion"], mode)
            self.assertFalse(state["joints_active"])
            self.assertEqual(state["target_joints_deg"], before)
            self.request("arm/arm_0/drag_stop", {})
            self.assertEqual(self.state()["arms"]["arm_0"]["target_joints_deg"], self.dev.q)

    def test_live_cartesian_and_mit_gates_stop_and_estop(self):
        self.start()
        arm = "arm/arm_0/"
        target = dict(xyz_mm=[105, -200, 300], rpy_deg=RPY, linear=True, use_native_ik=True)
        self.assertTrue(self.request(arm + "cartesian", target)["preview_only"])
        self.assertTrue(self.request(arm + "mit_preset", {"preset": "soft"})["preview_only"])
        self.assertEqual(self.state()["arms"]["arm_0"]["mit_preset"], "soft")
        self.request("system/arm_live", {"armed": True})
        self.assertTrue(self.request("arm/arm_1/mit_preset", {"preset": "crisp"})["preview_only"])
        self.assertTrue(self.request(arm + "cartesian", dict(target, use_native_ik=False))["preview_only"])
        self.request(arm + "cartesian", dict(target, xyz_mm=[251, -200, 300]), 400)
        for bad in [{}, {"preset": "other"}, {"preset": "soft", "joints_deg": POSE}]:
            self.request(arm + "mit_preset", bad, 400)
        self.assertFalse(self.dev.tx or self.scout.tx)
        result = self.request(arm + "cartesian", target)
        self.assertFalse(result["preview_only"])
        self.assertEqual(self.dev.tx[:4], [(0x151, bytes([1, 2, 50, 0, 0, 0, 0, 0])),
                                           *pack_cartesian_ctrl_frames(target["xyz_mm"], RPY)])
        a = self.state()["arms"]["arm_0"]
        self.assertTrue(a["ee_active"])
        self.assertEqual(a["mode"], "move_l")
        for action in ("drag_start", "home", "calib/start"):
            self.request(arm + action, {}, 409)
        self.request(arm + "mit_preset", {"preset": "crisp"}, 409)
        self.request(arm + "drag_stop", {})
        self.assertEqual(self.dev.tx[-4:], hold(POSE))
        self.assertFalse(self.state()["arms"]["arm_0"]["ee_active"])

        self.dev.q = [4, 31, -33, -2, 3, 4]
        self.wait_for(lambda: self.state()["arms"]["arm_0"]["joints_deg"] == self.dev.q)
        start = len(self.dev.tx)
        result = self.request(arm + "mit_preset", {"preset": "balanced"})
        self.assertFalse(result["preview_only"])
        a = self.state()["arms"]["arm_0"]
        self.assertEqual((a["mit_preset"], a["mode"]), ("balanced", "mit"))
        self.assertEqual(self.dev.tx[start], MIT)
        for i, angle in enumerate(self.dev.q):
            expected = pack_mit_v3_frame(i+1, math.radians(angle), 0, 1.5 if i < 3 else 14,
                                         .08 if i < 3 else .65, a["ff_torques_nm"][i],
                                         max_abs_torque_nm=CAPS[i])
            self.assertEqual(self.dev.tx[start+1+i], expected)
        self.request("system/estop", {})
        self.assertEqual(self.dev.tx[-4:], hold(self.dev.q))
        self.assertFalse(self.state()["arms"]["arm_0"]["ee_active"])
        count = len(self.dev.tx)
        self.request(arm + "mit_preset", {"preset": "soft"}, 409)
        self.request(arm + "cartesian", target, 409)
        time.sleep(.06)
        self.assertEqual(len(self.dev.tx), count)
        self.assertFalse(self.scout.tx)

    def test_readonly_gate(self):
        self.start(allow=False)
        self.request("system/arm_live", {"armed": True}, 400)
        for action in ("drag_start", "drag_params", "drag_stop", "calib/start", "calib/clear"):
            self.assertIn("--allow-live-arm", self.request("arm/arm_0/" + action, {}, 403)["error"])
        self.request("arm/arm_0/calib/status", status=403)
        self.request("system/estop", {})
        self.assertFalse(self.dev.tx or self.scout.tx)

    def test_sim_calib_progress_clear_and_cancel_without_optional_modules(self):
        self.start(allow=False, readonly=False)
        path = "arm/arm_0/calib/"
        arm = self.state()["arms"]["arm_0"]
        self.assertEqual(arm["drag_params"], GOLDEN)
        self.assertEqual(arm["ff_torques_nm"], [0.] * 6)
        self.assertEqual(set(arm["calib_status"]),
                         {"loaded", "running", "progress", "model_type", "cv_rmse_nm", "message"})
        self.request("arm/unknown/calib/status", status=404)
        self.request(path + "status", {}, 404)
        self.request(path + "start", status=404)
        for bad in (True, 3.5, 0, 10**7):
            self.request(path + "start", {"n_poses": bad}, 400)
        self.request(path + "clear", {"n_poses": 4}, 400)

        def status():
            return self.request(path + "status")["calib_status"]

        missing = {"deploy.robot_studio.gravity_calib": None, "deploy.robot_studio.friction_comp": None}
        with patch.dict(sys.modules, missing):
            self.assertEqual(live._friction_coefficients()[0][0], .060)
            self.assertTrue(self.request(path + "start", {"n_poses": 8})["calib_status"]["running"])
            self.request(path + "start", {}, 409)
            self.wait_for(lambda: 0 < status()["progress"] < 1)
            self.wait_for(lambda: status()["loaded"])
            result = status()
            self.assertEqual(result["progress"], 1.)
            self.assertEqual(result["model_type"], "demo/constant")
            self.assertTrue(math.isfinite(result["cv_rmse_nm"]))
            self.assertEqual(result, self.state()["arms"]["arm_0"]["calib_status"])
        self.assertEqual(self.request(path + "clear", {})["calib_status"], arm["calib_status"])
        self.request(path + "start", {})
        self.request(path + "clear", {})
        self.request(path + "start", {"n_poses": 4})
        self.wait_for(lambda: status()["loaded"])
        self.request(path + "clear", {})
        self.request(path + "start", {})
        self.request("system/estop", {})
        self.assertFalse(status()["running"] or status()["loaded"])
        self.request(path + "start", {}, 409)
        self.assertIsNone(self.bridge._bus)
        self.assertFalse(self.dev.tx or self.scout.tx)

    def test_live_model_reload_clear_and_fallback(self):
        self.start(gravity_calib="local.json")
        arm = "arm/arm_0/"
        self.request("system/arm_live", {"armed": True})
        self.request("arm/arm_1/calib/start", {}, 403)
        model = SimpleNamespace(model_type="affine", cv_rmse_nm=[.2]*6,
                                predict=lambda q: [1.] * 6)
        module = SimpleNamespace(load_calibration=lambda path: model)
        with patch.dict(sys.modules, {"deploy.robot_studio.gravity_calib": module}):
            self.request(arm + "calib/start", {})
            self.wait_for(lambda: self.request(arm + "calib/status")["calib_status"]["loaded"])
        self.assertFalse(self.dev.tx or self.scout.tx)
        self.assertAlmostEqual(self.state()["arms"]["arm_0"]["calib_status"]["cv_rmse_nm"], .2)
        def fail(path):
            raise ValueError("invalid weights")

        with patch.dict(sys.modules, {"deploy.robot_studio.gravity_calib": SimpleNamespace(load_calibration=fail)}):
            self.request(arm + "calib/start", {})
            self.wait_for(lambda: not self.request(arm + "calib/status")["calib_status"]["running"])
        status = self.state()["arms"]["arm_0"]["calib_status"]
        self.assertTrue(status["loaded"])
        self.assertIn("失败", status["message"])
        self.request(arm + "drag_start", {"grav_gain": .5, "friction_gain": 0})
        self.assertEqual(self.state()["arms"]["arm_0"]["ff_torques_nm"], [.5]*6)
        self.request(arm + "calib/start", {}, 409)
        self.request(arm + "calib/clear", {})
        self.wait_for(lambda: self.state()["arms"]["arm_0"]["ff_torques_nm"][0] == 0.)
        self.assertFalse(self.bridge.snapshot()["grav_calib"]["loaded"])
        self.request("system/estop", {})
        self.assertEqual(self.dev.tx[-4:], hold(POSE))

    def test_estop_cancels_inflight_calib_even_after_rearm(self):
        self.start(gravity_calib="local.json")
        arm = "arm/arm_0/"
        self.request("system/arm_live", {"armed": True})
        entered, release = threading.Event(), threading.Event()
        workers = []

        def delayed(path):
            workers.append(threading.current_thread())
            entered.set()
            release.wait(3)
            return SimpleNamespace(model_type="affine", cv_rmse_nm=[.2]*6, predict=lambda q: [1.]*6)

        module = SimpleNamespace(load_calibration=delayed)
        with patch.dict(sys.modules, {"deploy.robot_studio.gravity_calib": module}):
            try:
                self.request(arm + "calib/start", {})
                self.assertTrue(entered.wait(1))
                self.request("system/estop", {})
                self.request("system/clear_estop", {})
                self.request("system/arm_live", {"armed": True})
                self.request(arm + "enable", {"enable": True})
            finally:
                release.set()
            workers[0].join(1)
            self.assertFalse(workers[0].is_alive())
        status = self.request(arm + "calib/status")["calib_status"]
        self.assertFalse(status["loaded"] or status["running"])
        self.assertFalse(self.bridge.snapshot()["grav_calib"]["loaded"])
        self.assertFalse(self.dev.tx or self.scout.tx)

    def test_demo_never_opens_or_calibrates_live_bridge(self):
        self.start(readonly=False)
        path = "arm/arm_0/"
        self.request("system/arm_live", {"armed": True})
        self.request(path + "calib/start", {"n_poses": 8})
        self.request(path + "drag_start", {}, 409)
        self.assertIsNone(self.bridge._bus)
        self.wait_for(lambda: self.state()["arms"]["arm_0"]["calib_status"]["loaded"])
        self.request(path + "drag_start", {})
        self.assertFalse(self.state()["arms"]["arm_0"]["calib_status"]["loaded"])
        self.assertFalse(self.bridge.snapshot()["grav_calib"]["loaded"])

    def test_routes_state_and_global_stop(self):
        self.start()
        arm = "arm/arm_0/"
        for action in ("drag_start", "drag_params", "drag_stop", "calib/start", "calib/clear"):
            self.assertIn("未解锁", self.request(arm + action, {}, 403)["error"])
        self.assertTrue(self.state()["preview_only"])
        self.request("system/arm_live", {"armed": True})
        self.request("arm/arm_1/drag_start", {}, 403)
        self.request(arm + "drag_start", {"kp": True}, 400)
        self.request(arm + "drag_params", {"grav_gain": float("nan")}, 400)
        self.request(arm + "drag_params", {"friction_gain": True}, 400)
        self.request(arm + "drag_stop", {"lock_hold": False}, 400)
        self.request(arm + "home", {"speed_pct": 31}, 400)
        self.request(arm + "home", {"duration_s": .1}, 400)
        self.request(arm + "drag_params", {"kd": .6}, 409)
        self.request("base/base_0/vel", {"vx": .1, "vy": 0, "wz": 0})
        self.assertFalse(self.dev.tx or self.scout.tx)
        self.request(arm + "drag_start", {"friction_gain": .5})
        self.request(arm + "drag_params", {"grav_gain": .1})
        state = self.state()
        self.assertFalse(state["preview_only"])
        a = state["arms"]["arm_0"]
        self.assertTrue(a["drag_active"])
        self.assertEqual(a["drag_params"]["grav_gain"], .1)
        self.assertEqual(a["drag_params"]["friction_gain"], .5)
        self.assertAlmostEqual(a["ff_torques_nm"][0], -.11)
        self.request(arm + "drag_params", {"friction_gain": 0})
        self.assertEqual(a["joints_deg"], POSE)
        self.assertEqual(a["motor_currents_a"], [x / 1000 for x in CURRENTS])
        self.assertEqual(a["motor_speeds_rad_s"][0], -1.)
        self.request(arm + "home", {}, 409)
        self.request(arm + "drag_stop", {})
        self.assertEqual(self.dev.tx[-4:], hold(POSE))
        self.request(arm + "drag_start", {})
        self.assertEqual(self.state()["arms"]["arm_0"]["drag_params"], GOLDEN)
        self.request("system/estop", {})
        self.assertEqual(self.dev.tx[-4:], hold(POSE))
        self.assertTrue(self.state()["preview_only"])
        self.assertFalse(self.state()["arms"]["arm_0"]["drag_active"])
        self.assertEqual(self.state()["arms"]["arm_0"]["ff_torques_nm"], [0.] * 6)
        self.assertFalse(self.scout.tx)

    def test_home_feedback_and_interruption(self):
        self.start()
        self.request("system/arm_live", {"armed": True})
        self.request("arm/arm_0/home", {"duration_s": 3, "speed_pct": 10})
        self.assertEqual(self.dev.tx[0], home.pack_motion_ctrl_2(10))
        self.dev.q = [5, 25, -16, 5, 1, 2]
        self.wait_for(lambda: self.state()["arms"]["arm_0"]["joints_deg"] == self.dev.q)
        self.request("system/estop", {})
        self.assertEqual(self.dev.tx[-4:], hold(self.dev.q))
        n = len(self.dev.tx)
        time.sleep(.1)
        self.assertEqual(len(self.dev.tx), n)
        self.assertFalse(self.state()["arms"]["arm_0"]["home_active"])

    def test_allow_only_opens_on_explicit_request_disarm_holds(self):
        self.start(readonly=False)
        self.request("system/arm_live", {"armed": True})
        self.assertFalse(self.dev.tx)
        self.request("arm/arm_0/drag_start", {})
        self.assertEqual(self.dev.tx[0], MIT)
        self.request("system/arm_live", {"armed": False})
        self.assertEqual(self.dev.tx[-4:], hold(POSE))
        self.assertFalse(self.state()["arms"]["arm_0"]["simulated"])

    def test_estop_cancels_pending_connection_even_after_rearm(self):
        self.start(readonly=False)
        self.request("system/arm_live", {"armed": True})
        entered, release = threading.Event(), threading.Event()

        def delayed(serial, bitrate):
            entered.set()
            release.wait(4)
            return self.factory(serial, bitrate)

        with patch.object(self.bridge, "_factory", delayed), ThreadPoolExecutor(1) as pool:
            request = pool.submit(self.request, "arm/arm_0/drag_start", {}, 409)
            try:
                self.assertTrue(entered.wait(1))
                self.request("system/estop", {})
                self.request("system/clear_estop", {})
                self.request("arm/arm_0/enable", {"enable": True})
                self.request("system/arm_live", {"armed": True})
            finally:
                release.set()
            request.result(timeout=2)
        self.assertFalse(self.dev.tx)

    def test_fault_reaches_studio_log(self):
        self.start()
        self.request("system/arm_live", {"armed": True})
        self.request("arm/arm_0/drag_start", {})
        with self.assertLogs(level="ERROR"):
            self.dev.fault = 0x102
            self.wait_for(lambda: not self.state()["arms"]["arm_0"]["drag_active"])
        state = self.state()
        self.assertTrue(any(e["level"] == "error" and "0102" in e["message"] for e in state["logs"]))
        self.assertEqual(self.dev.tx[-4:], hold(POSE))
        self.request("arm/arm_0/drag_start", {}, 409)


if __name__ == "__main__":
    unittest.main()
