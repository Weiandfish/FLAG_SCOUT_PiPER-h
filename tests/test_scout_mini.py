"""Offline only. The RC-loss sample is supplied by the supervisor, all other frames synthetic."""

from collections import Counter
from contextlib import redirect_stderr, redirect_stdout
import io
import json
import math
import signal
import struct
import sys
import unittest
from types import SimpleNamespace as NS
from unittest.mock import Mock, call, patch

from deploy import agilex_status as status
from deploy import scout_mini as scout


RC_LOSS = bytes.fromhex("02 03 01 18 00 04 00 00")
READY = bytes.fromhex("00 01 01 18 00 00 00 01")


class DecoderTest(unittest.TestCase):
    def test_rc_loss_and_can_readiness(self):
        result = status.decode_scout_status(RC_LOSS)
        self.assertEqual(result["vehicle_state"], 2)
        self.assertEqual(result["control_mode"], 3)
        self.assertEqual(result["battery_voltage_v"], 28.0)
        self.assertEqual(result["error_code"], 4)
        self.assertEqual(result["fault_bits"], ["遥控信号丢失保护"])
        self.assertFalse(scout.can_ready(result))
        ready = status.decode_scout_status(READY)
        self.assertTrue(scout.can_ready(ready))
        self.assertEqual(ready["fault_bits"], [])
        for bad in (None, {}, dict(ready, control_mode=3), dict(ready, vehicle_state=2),
                    dict(ready, error_code=4), dict(ready, control_mode=True),
                    dict(ready, error_code=False), dict(ready, vehicle_state="0")):
            self.assertFalse(scout.can_ready(bad))

    def test_fault_mask_and_reserved_bits(self):
        frame = status.decode_scout_status(bytes.fromhex("00 01 01 18 01 c3 00 ff"))
        self.assertEqual(frame["fault_bits"],
                         ["低压故障", "低压警告", "驱动器4通信故障", "bit_7", "bit_8"])
        self.assertEqual(frame["counter"], 255)
        self.assertFalse(scout.can_ready(frame))

    def test_signed_motion_reserved_tail(self):
        motion = status.decode_scout_motion(bytes.fromhex("ff 83 01 f4 00 01 fe ff"))
        self.assertEqual(motion, {"vx": -0.125, "wz": 0.5, "reserved_hex": "00 01 fe ff"})

    def test_feedback_is_bus_specific(self):
        for i in range(1, 5):
            fast = status.decode_scout_motor_frame(0x250 + i, bytes.fromhex("ff 9c ff f1 00 00 00 01"))
            self.assertEqual((fast["motor_id"], fast["rpm"], fast["current_a"]), (i, -100, -1.5))
        raw = bytes.fromhex("01 18 ff fe fd 40 00 00")
        slow = status.decode_scout_motor_frame(0x264, raw)
        self.assertEqual((slow["driver_voltage_v"], slow["driver_temperature_c"],
                          slow["motor_temperature_c"], slow["driver_status"]), (28, -2, -3, 64))
        self.assertTrue(status.decode_piper_frame(0x264, raw)["enabled"])
        with self.assertRaises(ValueError):
            status.decode_scout_motor_frame(0x265, raw)
        for decoder in (status.decode_scout_motion, status.decode_scout_status):
            for size in (0, 7, 9):
                with self.assertRaises(ValueError):
                    decoder(bytes(size))


class StatusCliTest(unittest.TestCase):
    def setUp(self):
        self.scout = NS(serial_number=status.SCOUT)
        self.arm = NS(serial_number=status.PIPER)
        self.scan = Mock(return_value=[self.arm, self.scout])
        self.receive = Mock()
        self.out = io.StringIO()
        for p in (patch.object(status, "_scan", self.scan),
                  patch.object(status, "receive", self.receive)):
            p.start()
            self.addCleanup(p.stop)

    @staticmethod
    def sample(frame):
        return {0x211: frame, 0x221: bytes(8)}, Counter({0x211: 6, 0x221: 60})

    def test_default_both_once_silent(self):
        frames = {i: bytes(8) for i in (*status.PIPER_MOTORS, *status.PIPER_STATUS)}
        self.receive.side_effect = [self.sample(RC_LOSS), (frames, Counter(dict.fromkeys(frames, 4)))]
        with redirect_stdout(self.out):
            status.main([])
        self.scan.assert_called_once()
        self.assertEqual(self.receive.call_args_list, [call(self.scout, 500_000, 1.2, silent=True),
                                                       call(self.arm, 1_000_000, 0.7, silent=True)])
        self.assertIn("0x211 × 6  02 03 01 18 00 04 00 00", self.out.getvalue())
        self.assertIn("0x2A1 × 4", self.out.getvalue())

    def test_watch_json_fault_disconnect_and_recovery(self):
        self.receive.side_effect = [self.sample(RC_LOSS), OSError("offline"), self.sample(READY)]
        with patch.object(status.time, "sleep", side_effect=[None, None, KeyboardInterrupt]) as wait:
            with redirect_stdout(self.out), self.assertRaises(SystemExit) as exit_code:
                status.main(["scout", "--watch", "--interval", "0.3", "--json"])
        self.assertEqual(exit_code.exception.code, 130)
        self.assertEqual(wait.call_args_list, [call(0.3)] * 3)
        rows = [json.loads(line)["scout"] for line in self.out.getvalue().splitlines()]
        self.assertFalse(rows[0]["can_ready"])
        self.assertEqual(rows[1], {"serial": status.SCOUT, "error": "offline"})
        self.assertTrue(rows[2]["can_ready"])
        self.assertEqual(self.receive.call_args_list, [call(self.scout, 500_000, 1.2, silent=True)] * 3)

    def test_ack_requires_explicit_piper_option_and_successful_probe(self):
        self.receive.return_value = ({}, Counter())
        with redirect_stdout(self.out), self.assertRaises(SystemExit):
            status.main(["piper", "--piper-ack"])
        probe = call(self.arm, 1_000_000, 0.15, silent=True)
        self.receive.assert_called_once_with(*probe.args, **probe.kwargs)
        self.receive.reset_mock()
        frames = {i: bytes(8) for i in (*status.PIPER_MOTORS, *status.PIPER_STATUS)}
        frames[0x2A5] = struct.pack(">ii", -1000, 1234)
        frames[0x2A8] = struct.pack(">ii", 15000, 0)
        self.receive.side_effect = [({}, Counter({0x2A1: 3})), (frames, Counter(dict.fromkeys(frames, 2)))]
        out = io.StringIO()
        with redirect_stdout(out):
            status.main(["piper", "--json", "--piper-ack"])
        self.assertEqual(self.receive.call_args_list, [probe, call(self.arm, 1_000_000, 0.7, silent=False)])
        result = json.loads(out.getvalue())["piper"]
        self.assertEqual(result["angles_deg"], [-1, 1.234, 0, 0, 0, 0])
        self.assertEqual(result["stroke_mm"], 15)

    def test_invalid_interval_and_ambiguous_serial(self):
        for value in ("0", "-1", "nan", "inf"):
            with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                status.main(["--interval", value])
        self.scan.assert_not_called()
        for adapters in ([self.arm], [self.scout, self.scout]):
            self.scan.return_value = adapters
            with redirect_stdout(self.out), self.assertRaises(SystemExit) as error:
                status.main(["scout", "--json"])
            self.assertEqual(error.exception.code, 1)
        self.receive.assert_not_called()


class MockReceiveTest(unittest.TestCase):
    """Exercise raw USB record filtering using only a fake device and fake PyUSB."""

    def test_listen_only_stale_and_cleanup(self):
        util = Mock()
        modules = {"usb.core": NS(USBTimeoutError=TimeoutError), "usb.util": util}
        device = Mock(spec=["ctrl_transfer", "read"])
        adapter = NS(gs_usb=device, serial_number=status.SCOUT, set_bitrate=Mock(return_value=True),
                     device_capability=NS(feature=1, fclk_can=48_000_000))
        packet = struct.pack("<IIBBxx", 0xFFFFFFFF, 0x211, 8, 0) + RC_LOSS
        with patch.dict(sys.modules, modules), patch.object(status, "time") as clock:
            with self.assertRaises(RuntimeError):
                status.receive(adapter, 500_000, 1.2, silent=False)
            device.ctrl_transfer.assert_not_called()
            device.read.side_effect = [packet, TimeoutError]
            clock.monotonic.side_effect = [0, 0, 0.01, 0.05, 1.2, 1.2]
            with self.assertRaisesRegex(RuntimeError, "过期"):
                status.receive(adapter, 500_000, 1.2)
            modes = [struct.unpack("<II", c.args[-1]) for c in device.ctrl_transfer.call_args_list
                     if c.args[1] == 2]
            self.assertEqual(modes, [(0, 0), (1, 1), (0, 0)])
            util.dispose_resources.assert_called_once_with(device)


class MotionTest(unittest.TestCase):
    def test_directions_and_default_preview(self):
        with patch.object(scout, "_execute_ros") as publish:
            for wheels in scout.WHEELS:
                for action, vector in {
                    "forward": (0.08, 0, 0),
                    "backward": (-0.08, 0, 0),
                    "turn_left": (0, 0, 0.2),
                    "turn_right": (0, 0, -0.2),
                    "stop": (0, 0, 0),
                }.items():
                    self.assertEqual(scout.move(action, wheels=wheels), scout.Velocity(*vector))
            for action, y in [("strafe_left", 0.08), ("strafe_right", -0.08)]:
                self.assertEqual(scout.move(action, wheels="mecanum"), scout.Velocity(vy=y))
            publish.assert_not_called()

    def test_rejects_before_ros(self):
        with patch.object(scout, "_execute_ros") as publish:
            for action in ("strafe_left", "strafe_right", "left", "unknown"):
                with self.assertRaises(ValueError):
                    scout.move(action, execute=True)
            for kwargs in (
                dict(vy=0.001, vx=0.05), dict(vx=float("nan")), dict(wz=float("inf")),
                dict(seconds=-1), dict(seconds=3), dict(seconds=float("nan")),
                dict(vx=0.12, vy=0.12, wheels="mecanum"), dict(wz=-0.41),
                dict(wheels="typo"), dict(seconds=0),
            ):
                with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                    scout.drive(execute=True, **kwargs)
            with self.assertRaises(ValueError):
                scout.move("forward", speed=-0.05, execute=True)
            with self.assertRaises(ValueError):
                scout.move("forward", execute="false")
            publish.assert_not_called()

    def test_summary_and_numeric_limits(self):
        cmd = scout.drive(vx=0.15, vy=-0.0, wz=-0.4, seconds=2)
        self.assertEqual(math.copysign(1, cmd.vy), 1)
        self.assertEqual(scout.build_motion_summary(cmd, 2, "standard"),
                         dict(vx=0.15, vy=0.0, wz=-0.4, wheels="standard", seconds=2, stop=False))
        with self.assertRaises(ValueError):
            scout.build_motion_summary(scout.Velocity(vy=1e-30), 0.4, "standard")
        with patch.object(scout, "_execute_ros") as execute:
            for bad in (float("nan"), float("inf"), -float("inf"), True, "0.1"):
                with self.assertRaises(ValueError):
                    scout.move("forward", speed=bad, execute=True)
                for field in ("vx", "vy", "wz", "seconds"):
                    with self.assertRaises(ValueError):
                        scout.drive(**{field: bad}, wheels="mecanum", execute=True)
            execute.assert_not_called()

    def test_json_preview_excludes_execute(self):
        argv = ["jog", "strafe_right", "--wheels", "mecanum", "--dry-run-json"]
        out = io.StringIO()
        with patch.object(scout, "_execute_ros") as execute, patch.object(sys, "argv", argv):
            with redirect_stdout(out):
                scout.main()
            self.assertEqual(json.loads(out.getvalue()), dict(vx=0, vy=-0.08, wz=0,
                             wheels="mecanum", seconds=0.4, stop=False))
            argv.append("--execute")
            with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                scout.main()
            execute.assert_not_called()

    def test_stop_attempts_survive_publish_error_and_interrupt(self):
        send = Mock(side_effect=[RuntimeError("publish"), None, None])
        with patch.object(scout.time, "sleep", side_effect=[KeyboardInterrupt, None, None]):
            with self.assertRaisesRegex(RuntimeError, "publish"):
                scout._pulse(send, scout.STOP, 0.1)
        self.assertEqual(send.call_args_list, [call(scout.STOP)] * 3)

    def test_slow_check_cannot_release_late_motion(self):
        send = Mock()
        with patch.object(scout.time, "monotonic", side_effect=[0.0, 0.0, 0.2]), \
                patch.object(scout.time, "sleep"), self.assertRaisesRegex(RuntimeError, "时间窗"):
            scout._pulse(send, scout.move("forward"), 0.1, check=Mock())
        self.assertEqual(send.call_args_list, [call(scout.STOP)] * 3)

    def test_interrupt_sends_zero(self):
        sent = []

        def interrupt(v):
            sent.append(v)
            if v != scout.STOP:
                raise KeyboardInterrupt

        cmd = scout.move("turn_right")
        with patch.object(scout.time, "sleep"), self.assertRaises(KeyboardInterrupt):
            scout._pulse(interrupt, cmd, 0.3)
        self.assertEqual(sent, [cmd] + [scout.STOP] * 3)


class RosAdapterTest(unittest.TestCase):
    """Exercise the ROS boundary without importing ROS or contacting a robot."""

    def setUp(self):
        self.node = Mock()
        self.node.count_publishers.return_value = 1
        self.node.get_subscriptions_info_by_topic.return_value = [
            NS(node_name="scout", node_namespace="/", endpoint_gid=[1]),
        ]
        self.node.get_publishers_info_by_topic.return_value = [
            NS(node_name="scout", node_namespace="/", endpoint_gid=[2]),
        ]
        self.node.get_clock.return_value.now.side_effect = lambda: NS(
            nanoseconds=10_000_000_000 + int(self.now * 1e9))
        self.pub = self.node.create_publisher.return_value
        self.pub.get_subscription_count.return_value = 1
        self.sent = []
        self.pub.publish.side_effect = lambda m: self.sent.append(
            (m.linear.x, m.linear.y, m.angular.z)
        )
        self.params = [NS(type=1, bool_value=x) for x in (True, False, False)]
        client = self.node.create_client.return_value
        client.wait_for_service.return_value = True
        client.call_async.return_value.result.return_value = NS(values=self.params)
        ros = Mock()
        ros.create_node.return_value = self.node
        self.status = NS(vehicle_state=0, control_mode=1, error_code=0, linear_velocity=0.0,
                         angular_velocity=0.0, battery_voltage=28.0,
                         header=NS(stamp=NS(sec=10, nanosec=0)))
        self.node.create_subscription.side_effect = lambda cls, topic, cb, depth: cb(self.status)
        modules = {
            "rclpy": ros,
            "rclpy.context": NS(Context=Mock),
            "rclpy.signals": NS(SignalHandlerOptions=NS(NO=0)),
            "rclpy.executors": NS(SingleThreadedExecutor=Mock),
            "geometry_msgs.msg": NS(Twist=lambda: NS(linear=NS(), angular=NS())),
            "scout_msgs.msg": NS(ScoutStatus=NS),
            "rcl_interfaces.msg": NS(ParameterType=NS(PARAMETER_BOOL=1)),
            "rcl_interfaces.srv": NS(GetParameters=NS(Request=NS)),
        }
        self.now = 0.0
        clock = NS(monotonic=lambda: self.now, sleep=self.advance)
        for p in (patch.dict(sys.modules, modules), patch.object(scout, "time", clock)):
            p.start()
            self.addCleanup(p.stop)

    def advance(self, seconds):
        self.now += seconds

    def test_combined_motion_then_stop(self):
        self.params[1].bool_value = True
        scout.drive(vx=0.05, vy=-0.04, wz=0.1, seconds=0.1, wheels="mecanum", execute=True)
        self.assertEqual(self.sent, [(0.05, -0.04, 0.1)] * 2 + [(0, 0, 0)] * 3)
        self.assertEqual(self.node.create_publisher.call_args.args[1], "/cmd_vel")
        self.node.destroy_node.assert_called_once()

    def test_driver_mismatch_or_timeout(self):
        with self.assertRaises(RuntimeError):
            scout.move("strafe_left", wheels="mecanum", execute=True)
        self.node.create_client.return_value.call_async.return_value.done.return_value = False
        with self.assertRaises(RuntimeError):
            scout.move("forward", execute=True)
        self.assertEqual(self.sent, [])

    def test_graph_conflicts(self):
        self.node.count_publishers.return_value = 2
        with self.assertRaises(RuntimeError):
            scout.move("forward", execute=True)
        self.node.count_publishers.return_value = 1
        self.pub.get_subscription_count.return_value = 0
        with self.assertRaises(RuntimeError):
            scout.move("forward", execute=True)
        self.assertEqual(self.sent, [])

    def test_stop_independent_of_wheel_mode(self):
        self.params[1].bool_value = True
        scout.move("stop", execute=True)
        self.node.create_client.assert_not_called()
        self.assertEqual(self.sent, [(0, 0, 0)] * 3)

    def test_rc_loss_and_wrong_mode_block_motion(self):
        for state, mode, error in [(2, 3, 4), (0, 3, 0), (2, 1, 0), (0, 1, 4)]:
            self.status.vehicle_state, self.status.control_mode, self.status.error_code = state, mode, error
            with self.assertRaisesRegex(RuntimeError, "底盘未就绪"):
                scout.move("turn_left", execute=True)
        self.assertEqual(self.sent, [])

    def test_status_stale_during_motion(self):
        with self.assertRaisesRegex(RuntimeError, "scout_status"):
            scout.move("forward", seconds=0.5, execute=True)
        self.assertEqual(self.sent[0], (0.08, 0, 0))
        self.assertEqual(self.sent[-3:], [(0, 0, 0)] * 3)

    def test_invalid_status_even_when_just_received(self):
        for sec in (0, 9, 11):
            self.status.header.stamp.sec = sec
            with self.assertRaisesRegex(RuntimeError, "时间戳"):
                scout.move("forward", execute=True)
        self.status.header.stamp.sec = 10
        self.status.angular_velocity = float("nan")
        with self.assertRaisesRegex(RuntimeError, "非有限"):
            scout.move("forward", execute=True)
        self.assertEqual(self.sent, [])

    def test_replacement_subscriber_or_status_publisher(self):
        for method, checks in ((self.node.get_subscriptions_info_by_topic, 2),
                               (self.node.get_publishers_info_by_topic, 3)):
            self.now = 0
            self.sent.clear()
            method.side_effect = [method.return_value] * checks + [
                [NS(node_name="scout", node_namespace="/", endpoint_gid=[3])]]
            with self.assertRaisesRegex(RuntimeError, "身份异常"):
                scout.move("forward", execute=True)
            self.assertEqual(self.sent, [(0.08, 0, 0)] + [(0, 0, 0)] * 3)
            method.side_effect = None

    def test_signals_deferred_through_braking_then_restored(self):
        # Call the temporary handlers directly. No process signals or real ROS.
        for sig in (signal.SIGINT, signal.SIGTERM):
            previous = signal.getsignal(sig)
            self.now = 0
            self.sent.clear()

            def publish(msg):
                self.sent.append(msg.linear.x)
                signal.getsignal(sig)(sig, None)

            self.pub.publish.side_effect = publish
            with self.assertRaises(KeyboardInterrupt):
                scout.move("forward", execute=True)
            self.assertEqual(self.sent, [0.08, 0.0, 0.0, 0.0])
            self.assertIs(signal.getsignal(sig), previous)
