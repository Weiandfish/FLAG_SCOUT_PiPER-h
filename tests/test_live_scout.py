"""SCOUT V2 wire and control tests. Only in-memory CandleLight endpoints."""

import math
import struct
import threading
import time
import unittest
from contextlib import contextmanager
from unittest.mock import patch

from deploy.robot_studio import live_scout as scout


CAN = (0x421, b"\x01" + bytes(7))
ZERO = (0x111, bytes(8))
STANDBY = (0x421, bytes(8))
MOTION = bytes.fromhex("ff 85 01 c8 ff b2 00 0c")


class MockBus:
    def __init__(self):
        self.device = self
        self.events = []
        self.error = self.mode = 0
        self.status = True
        self.pending = self.closed = self.short_write = False
        self.fault_on_enable = False
        self.moving = threading.Event()
        self.standby = threading.Event()

    def drain(self, consume, budget):
        assert not self.closed and budget > 0
        self.pending = False
        if self.status:
            if self.fault_on_enable and self.mode == 1:
                consume(0x211, bytes.fromhex("00 01 01 16 00 04 00 00"))
                self.fault_on_enable = False
            consume(0x211, struct.pack(">BBHHxx", 0, self.mode, 278, self.error))
        consume(0x221, MOTION)

    def write(self, endpoint, packet, timeout):
        assert not self.closed and not self.pending
        assert endpoint == 0x02 and timeout == 150
        echo, ident, dlc, padding, data = struct.unpack("<IIB3s8s", packet)
        assert (echo, dlc, padding) == (0, 8, bytes(3))
        self.pending = True
        self.events.append((ident, data))
        if self.short_write:
            self.short_write = False
            return len(packet) - 1
        if ident == 0x421:
            self.mode = data[0]
            if not self.mode:
                self.standby.set()
        elif ident == 0x111 and any(data):
            self.moving.set()
        return len(packet)

    def close(self):
        assert not self.closed and not self.pending
        self.closed = True
        self.events.append("release")


class ScoutProtocolTests(unittest.TestCase):
    def test_commands(self):
        self.assertEqual(scout.SCOUT_SERIAL, "0049003E4548570120353731")
        self.assertEqual(scout.SCOUT_BITRATE, 500_000)
        self.assertEqual(scout.pack_mode_frame(0), STANDBY)
        self.assertEqual(scout.pack_mode_frame(1), CAN)
        with self.assertRaises(ValueError):
            scout.pack_mode_frame(2)
        self.assertEqual(scout.pack_motion_frame(0, 0), ZERO)
        # ugv_sdk signed big-endian vx, wz, vy, steer = -123, 456, -78, 0.
        self.assertEqual(scout.pack_motion_frame(-0.123, 0.456, -0.078),
                         (0x111, bytes.fromhex("ff 85 01 c8 ff b2 00 00")))

    def test_feedback(self):
        self.assertEqual(scout.parse_motion_state(MOTION),
                         dict(vx=-0.123, wz=0.456, vy=-0.078, steer=0.012))
        self.assertEqual(scout.parse_system_state(bytes.fromhex("02 01 01 16 12 04 aa bb")),
                         dict(vehicle_state=2, control_mode=1, voltage_v=27.8, error_code=0x1204))


class ScoutBridgeTests(unittest.TestCase):
    def setUp(self):
        self.bus = MockBus()

    def connect(self, **options):
        bridge = scout.LiveScoutBridge(bus=self.bus, **options)
        self.addCleanup(bridge.close)
        return bridge.connect()

    def start_motion(self):
        bridge = self.connect()
        bridge.set_armed(True)
        bridge.command_velocity(0.2, -0.3)
        self.assertTrue(self.bus.moving.wait(1))
        return bridge

    @contextmanager
    def manual_clock(self, bridge):
        # Pause the worker while stepping the controller at exact intervals.
        with bridge._lock, patch.object(scout, "time") as clock:
            clock.monotonic.return_value = time.monotonic()
            yield clock.monotonic

    def test_passive_connect_and_telemetry(self):
        bridge = self.connect()
        self.assertIs(bridge.connect(), bridge)
        state = bridge.snapshot()
        self.assertTrue(state["connected"])
        self.assertFalse(state["armed"] or state["allow_vy"] or state["watchdog_tripped"])
        self.assertEqual(state["wheel_profile"], "standard")
        self.assertIsNone(state["alarm"])
        self.assertGreaterEqual(state["rx_age_s"], 0)
        for key, value in dict(vehicle_state=0, control_mode=0, voltage_v=27.8,
                               error_code=0, vx=-0.123, wz=0.456, vy=-0.078,
                               cmd_vx=0, cmd_wz=0, cmd_vy=0).items():
            self.assertEqual(state[key], value)
        with self.assertRaisesRegex(RuntimeError, "armed"):
            bridge.command_velocity(0.2, 0)
        with self.assertRaises(ValueError):
            bridge.set_armed("false")
        bridge.set_armed(True)
        self.assertEqual(self.bus.events, [])

    def test_profile_switch_clears_lateral_motion(self):
        bridge = self.connect()
        bridge.set_armed(True)
        with self.assertRaisesRegex(ValueError, "omni"):
            bridge.command_velocity(0, 0, -1.1e-6)
        with self.assertRaises(ValueError):
            bridge.set_wheel_profile("invalid")
        bridge.command_velocity(0, 0, 1e-6)
        self.assertEqual(bridge.snapshot()["target_vy"], 0)
        bridge.set_wheel_profile("omni")
        self.assertTrue(bridge.snapshot()["allow_vy"])
        bridge.command_velocity(0, 0, 0.25)
        self.assertTrue(self.bus.moving.wait(1))
        self.assertGreater(struct.unpack(">hhhh", self.bus.events[-1][1])[2], 0)
        bridge.set_wheel_profile("standard")
        self.assertEqual(self.bus.events[-1], ZERO)
        state = bridge.snapshot()
        self.assertFalse(state["allow_vy"])
        self.assertEqual((state["cmd_vy"], state["target_vy"]), (0, 0))

    def test_nonfinite_inputs(self):
        bridge = self.connect()
        bridge.set_armed(True)
        for key in ("vx", "wz", "vy", "hold_s"):
            for value in (math.inf, -math.inf, math.nan):
                with self.subTest(key=key, value=value), self.assertRaises(ValueError):
                    bridge.command_velocity(**{**dict(vx=0, wz=0), key: value})
        self.assertEqual(self.bus.events, [])

    def test_limits_slew_and_reversal(self):
        bridge = self.connect()
        bridge.set_wheel_profile("omni")
        bridge.set_armed(True)
        with self.manual_clock(bridge) as now:
            previous = (0, 0, 0)
            for direction in (1, -1):
                goal = (350 * direction, -800 * direction, 300 * direction)
                for _ in range(52):
                    bridge.command_velocity(direction, -direction, direction)
                    now.return_value += 0.025
                    bridge._advance()
                    ident, payload = self.bus.events[-1]
                    self.assertEqual(ident, 0x111)
                    vx, wz, vy, steer = struct.unpack(">hhhh", payload)
                    self.assertEqual(steer, 0)
                    current = vx, wz, vy
                    for new, old, limit, accel in zip(current, previous, goal, (0.6, 1.5, 0.5)):
                        self.assertLessEqual(abs(new), abs(limit))
                        self.assertLessEqual(abs(new - old), math.ceil(accel * 25))
                    previous = current
                self.assertEqual(current, goal)
            self.assertEqual(self.bus.events.count(CAN), 1)

    def test_fault_blocks_motion(self):
        self.bus.error = 0x0004
        bridge = self.connect()
        with self.assertRaisesRegex(RuntimeError, "0x0004"):
            bridge.set_armed(True)
        with self.assertRaisesRegex(RuntimeError, "0x0004"):
            bridge.command_velocity(0.1, 0)
        self.assertEqual(bridge.snapshot()["error_code"], 4)
        self.assertEqual(self.bus.events, [])
        self.assertEqual(self.bus.mode, 0)

    def test_fault_while_moving(self):
        bridge = self.start_motion()
        self.bus.error = 4
        self.assertTrue(self.bus.standby.wait(1))
        self.assertEqual(self.bus.events[-2:], [ZERO, STANDBY])
        self.assertFalse(bridge.snapshot()["armed"])
        self.assertIn("0x0004", bridge.snapshot()["alarm"])

    def test_transient_fault_during_mode_write(self):
        self.bus.fault_on_enable = True
        bridge = self.connect()
        bridge.set_armed(True)
        bridge.command_velocity(0.2, 0)
        self.assertTrue(self.bus.standby.wait(1))
        self.assertEqual(self.bus.events, [CAN, ZERO, STANDBY])
        self.assertIn("0x0004", bridge.snapshot()["alarm"])

    def test_motion_feedback_cannot_replace_system_status(self):
        self.bus.status = False
        bridge = self.connect()
        with self.assertRaisesRegex(RuntimeError, "0x211"):
            bridge.set_armed(True)
        self.assertEqual(self.bus.events, [])

    def test_stale_system_status_stops_active_motion(self):
        bridge = self.start_motion()
        with bridge._lock:
            self.bus.status = False
            bridge._last_status -= 1
        self.assertTrue(self.bus.standby.wait(1))
        self.assertEqual(self.bus.events[-2:], [ZERO, STANDBY])
        self.assertFalse(bridge.snapshot()["armed"])
        self.assertIn("0x211", bridge.snapshot()["alarm"])

    def test_watchdog_and_idle_standby_in_worker(self):
        bridge = self.connect(standby_after_s=0.45)
        bridge.set_armed(True)
        bridge.command_velocity(0.2, 0, hold_s=5)
        self.assertTrue(self.bus.moving.wait(1))
        self.assertTrue(self.bus.standby.wait(1.5))
        self.assertEqual(self.bus.events[-3:], [ZERO, ZERO, STANDBY])
        state = bridge.snapshot()
        self.assertTrue(state["watchdog_tripped"])
        self.assertFalse(state["armed"])
        self.assertEqual((state["cmd_vx"], state["target_vx"]), (0, 0))

    def test_hold_clamps_and_refresh(self):
        bridge = self.connect(watchdog_s=10, standby_after_s=12)
        bridge.set_armed(True)
        with self.manual_clock(bridge) as now:
            for hold, duration in ((-1, 0.05), (0.2, 0.2), (100, 5)):
                bridge.command_velocity(0.25, 0, hold_s=hold)
                self.assertFalse(bridge.snapshot()["watchdog_tripped"])
                now.return_value += duration - 0.001
                self.bus.drain(bridge._receive, 0.003)
                bridge._advance()
                self.assertNotEqual(self.bus.events[-1], ZERO)
                now.return_value += 0.002
                bridge._advance()
                self.assertEqual(self.bus.events[-1], ZERO)
                self.assertTrue(bridge.snapshot()["watchdog_tripped"])

    def test_late_refresh_cannot_skip_watchdog_or_standby(self):
        bridge = self.connect()
        bridge.set_armed(True)
        with self.manual_clock(bridge) as now:
            bridge.command_velocity(0.3, 0)
            now.return_value += 0.025
            bridge._advance()
            self.assertGreater(bridge.snapshot()["cmd_vx"], 0)
            now.return_value += 0.23
            bridge.command_velocity(-0.3, 0)
            self.assertEqual(self.bus.events[-1], ZERO)
            self.assertEqual(bridge.snapshot()["cmd_vx"], 0)
            now.return_value += 1.51
            self.bus.drain(bridge._receive, 0.003)
            with self.assertRaisesRegex(RuntimeError, "armed"):
                bridge.command_velocity(0.3, 0)
            self.assertEqual(self.bus.events[-2:], [ZERO, STANDBY])

    def test_estop_immediate_even_if_disarmed(self):
        bridge = self.start_motion()
        for _ in range(2):
            with bridge._lock:
                before = len(self.bus.events)
                bridge.estop()
                self.assertEqual(self.bus.events[before:], [ZERO, STANDBY])
            state = bridge.snapshot()
            self.assertFalse(state["armed"])
            for axis in ("vx", "wz", "vy"):
                self.assertEqual(state["cmd_" + axis], 0)
                self.assertEqual(state["target_" + axis], 0)
            with self.assertRaises(RuntimeError):
                bridge.command_velocity(0.1, 0)

    def test_disarm_and_close(self):
        bridge = self.start_motion()
        bridge.set_armed(False)
        self.assertEqual(self.bus.events[-2:], [ZERO, STANDBY])
        self.assertFalse(bridge.snapshot()["armed"])
        self.bus.moving.clear()
        bridge.set_armed(True)
        bridge.command_velocity(-0.1, 0)
        self.assertTrue(self.bus.moving.wait(1))
        bridge.close()
        bridge.close()
        self.assertEqual(self.bus.events[-3:], [ZERO, STANDBY, "release"])
        self.assertFalse(bridge.snapshot()["connected"])
        self.assertFalse(bridge._worker.is_alive())

    def test_short_zero_write_still_attempts_standby_and_release(self):
        bridge = self.connect()
        self.bus.short_write = True
        with self.assertRaises(OSError):
            bridge.close()
        self.assertEqual(self.bus.events, [ZERO, STANDBY, "release"])
        self.assertIn("stop failed", bridge.snapshot()["alarm"])


if __name__ == "__main__":
    unittest.main()
