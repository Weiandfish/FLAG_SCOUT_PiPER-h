"""Loopback Studio and fake USB endpoints only. No vendor imports or hardware."""

from collections import deque
from concurrent.futures import ThreadPoolExecutor
import http.client
import json
import math
import struct
import threading
import time
import unittest
from unittest.mock import patch

from deploy import piper_go_home as home
from deploy.robot_studio import hardware_hub as hub
from deploy.robot_studio import live_piper as live
from deploy.robot_studio.kinematics import pack_mit_v3_frame
from deploy.robot_studio.server import create_server


CURRENTS = [-29, 529, -1115, 31, -791, 68]
POSE = [10, 35, -23, 4, -5, 6]
MIT = (0x151, bytes.fromhex("01 06 00 ad 00 00 00 00"))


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
        self.next_sample = 0
        self.ignored = set()
        self.follow = False

    def sample(self):
        if self.scout:
            frames = {0x211: bytes.fromhex("00 01 00 f0 00 00 00 00"), 0x221: bytes(8)}
        else:
            frames = {0x2A1: bytes.fromhex("01 00 01 00 00 00") + self.fault.to_bytes(2, "big"),
                      0x2A8: struct.pack(">ii", 12400, 0)}
            for first, values in [(0x2A2, [100, -200, 300, 45, 60, -90]),
                                  (0x2A5, self.q), (0x2AA, [1, 2, -3, 4, -5, 6])]:
                for j, (_, data) in enumerate(home.pack_joint_ctrl_frames(values)):
                    frames[first + j] = data
            for j, current in enumerate(CURRENTS):
                frames[0x261 + j] = bytes(5) + bytes([64 if self.enabled else 0, 0, 0])
                frames[0x251 + j] = struct.pack(">hhi", -1000 + j, current, -120000 + j)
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
        assert ep == 2 and not self.closed and not self.scout and not self.pending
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
        self.bridge.connect()
        self.bridge.start_drag()
        self.assertEqual(self.dev.tx[0], MIT)
        for i, q in enumerate(POSE, 1):
            self.assertEqual(self.dev.tx[i], pack_mit_v3_frame(
                i, math.radians(q), 0, 0, .15, 0, max_abs_torque_nm=3.5))
        with patch.object(live, "estimate_gravity_compensation_nm", return_value=[20, -20, 2, 0, 0, 0]):
            self.bridge.update_drag_params(kp=90, kd=-1, grav_gain=.5)
            self.assertEqual(self.bridge.snapshot()["drag_params"], dict(kp=8, kd=0., grav_gain=.5))
            self.wait_for(lambda: any(i == 0x15C and int.from_bytes(d, "big") & 4095 > 2100
                                      for i, d in self.dev.tx[7:]))
            with hub.HardwareHub._USB_LOCK:
                batch = self.dev.tx[-6:]
            self.assertEqual([i for i, _ in batch], list(range(0x15A, 0x160)))
            for (_, data), target in zip(batch, [3.5, -3.5, 1., 0., 0., 0.]):
                word = int.from_bytes(data, "big")
                torque = (word & 4095) * 32 / 4095 - 16
                self.assertLessEqual(abs(torque), 3.5)
                self.assertAlmostEqual(torque, target, delta=.008)
                self.assertGreaterEqual(((word >> 12) & 4095) * 10 / 4095 - 5, -.005)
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
        self.assertEqual(self.bridge.snapshot()["drag_params"], dict(kp=0., kd=2.5, grav_gain=0.))
        self.dev.enabled = True
        self.wait_for(lambda: self.bridge.snapshot()["drag_active"])
        self.assertIn(MIT, self.dev.tx)
        self.bridge.close()
        self.assertEqual(self.dev.tx[-4:], hold(POSE))
        self.assertNotIn(home.pack_enable_frame(False), self.dev.tx)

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
    def start(self, allow=True, readonly=True):
        factory = patch.object(hub, "LivePiPERBridge", return_value=self.bridge)
        factory.start()
        self.addCleanup(factory.stop)
        server = create_server(port=0, live_readonly=readonly, allow_live_arm=allow)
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

    def test_readonly_gate(self):
        self.start(allow=False)
        self.request("system/arm_live", {"armed": True}, 400)
        for action in ("drag_start", "drag_params", "drag_stop"):
            self.assertIn("--allow-live-arm", self.request("arm/arm_0/" + action, {}, 403)["error"])
        self.request("system/estop", {})
        self.assertFalse(self.dev.tx or self.scout.tx)

    def test_routes_state_and_global_stop(self):
        self.start()
        arm = "arm/arm_0/"
        for action in ("drag_start", "drag_params", "drag_stop"):
            self.assertIn("未解锁", self.request(arm + action, {}, 403)["error"])
        self.assertTrue(self.state()["preview_only"])
        self.request("system/arm_live", {"armed": True})
        self.request("arm/arm_1/drag_start", {}, 403)
        self.request(arm + "drag_start", {"kp": True}, 400)
        self.request(arm + "drag_params", {"grav_gain": float("nan")}, 400)
        self.request(arm + "drag_stop", {"lock_hold": False}, 400)
        self.request(arm + "home", {"speed_pct": 31}, 400)
        self.request(arm + "home", {"duration_s": .1}, 400)
        self.request(arm + "drag_params", {"kd": .6}, 409)
        self.request("base/base_0/vel", {"vx": .1, "vy": 0, "wz": 0})
        self.assertFalse(self.dev.tx or self.scout.tx)
        self.request(arm + "drag_start", {})
        self.request(arm + "drag_params", {"grav_gain": .1})
        state = self.state()
        self.assertFalse(state["preview_only"])
        a = state["arms"]["arm_0"]
        self.assertTrue(a["drag_active"])
        self.assertEqual(a["drag_params"]["grav_gain"], .1)
        self.assertEqual(a["joints_deg"], POSE)
        self.assertEqual(a["motor_currents_a"], [x / 1000 for x in CURRENTS])
        self.assertEqual(a["motor_speeds_rad_s"][0], -1.)
        self.request(arm + "home", {}, 409)
        self.request(arm + "drag_stop", {})
        self.assertEqual(self.dev.tx[-4:], hold(POSE))
        self.request(arm + "drag_start", {})
        self.assertEqual(self.state()["arms"]["arm_0"]["drag_params"]["grav_gain"], 0)
        self.request("system/estop", {})
        self.assertEqual(self.dev.tx[-4:], hold(POSE))
        self.assertTrue(self.state()["preview_only"])
        self.assertFalse(self.state()["arms"]["arm_0"]["drag_active"])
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
