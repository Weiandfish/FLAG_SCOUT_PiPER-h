"""CLI tests with no sockets, hardware access or nested test execution."""

from contextlib import redirect_stdout
from io import StringIO
import json
import unittest
from unittest.mock import Mock, call, patch

from deploy import acceptance_check as check


class AcceptanceTest(unittest.TestCase):
    def setUp(self):
        self.arm = dict(connected=True, error_code=0, joints_deg=[0] * 6,
                        end_pose=dict(xyz_mm=[120, 0, 380], rpy_deg=[180, 75, 180]),
                        native_ik_joints_deg=None, drag_params=dict(kp=0, kd=.10),
                        mit_preset="balanced", ee_active=False)
        self.base = dict(connected=True, voltage_v=27.8, fault_code=0, control_mode=0)
        self.state = dict(ok=True, arms=dict(arm_0=self.arm), bases=dict(base_0=self.base))
        self.responses = {"/": (200, b"<title>AGILEX Studio</title>")}
        http = patch.object(check.http.client, "HTTPConnection")
        self.connect = http.start()
        self.addCleanup(http.stop)
        self.conn = self.connect.return_value
        self.conn.getresponse.side_effect = self.response
        runner = patch.object(check.subprocess, "run")
        self.run_tests = runner.start()
        self.addCleanup(runner.stop)

    def response(self):
        method, path = self.conn.request.call_args.args
        self.assertEqual(method, "GET")
        default = json.dumps(self.state).encode() if path == "/api/state" else b"/* asset */"
        status, body = self.responses.get(path, (200, default))
        result = Mock(status=status)
        result.read.return_value = body
        return result

    def invoke(self, *args, expected=0):
        output = StringIO()
        with redirect_stdout(output):
            code = check.main(["--json", *args])
        self.assertEqual(code, expected, output.getvalue())
        summary = json.loads(output.getvalue())
        self.assertEqual(summary["exit_code"], expected)
        self.assertIs(summary["ok"], expected == 0)
        return summary["checks"]

    def test_success_only_fixed_gets(self):
        data = self.invoke()
        self.assertEqual(data["/api/state"]["base_0"]["voltage_v"], 27.8)
        self.connect.assert_called_with("127.0.0.1", 8790, timeout=3)
        paths = ["/", "/styles.css", "/vendor/three.min.js", "/vendor/OrbitControls.js",
                 "/scene3d.js", "/app.js", "/api/state"]
        self.assertCountEqual(self.conn.request.call_args_list, [call("GET", p) for p in paths])
        self.run_tests.assert_not_called()
        self.assertNotIn("files", data)

    def test_fault_alarm_and_disconnect(self):
        self.arm.update(error_code=8, alarm="private message")
        self.base.update(connected=False, fault_code=4)
        state = self.invoke(expected=1)["/api/state"]
        self.assertEqual(state["arm_0"]["error_code"], 8)
        self.assertEqual(state["base_0"]["fault_code"], 4)
        self.assertCountEqual(state["issues"], ["arm_0.error_code", "arm_0.alarm",
                                               "base_0.fault_code", "base_0.disconnected"])

    def test_all_required_keys_including_nullable_ik(self):
        self.base.update(battery_voltage_v=27.8, telemetry={"control_mode": 1})
        for name, device in (("arm_0", self.arm), ("base_0", self.base)):
            for key in sorted(set(device) - {"battery_voltage_v", "telemetry"}):
                with self.subTest(device=name, field=key):
                    value = device.pop(key)
                    issues = self.invoke(expected=1)["/api/state"]["issues"]
                    self.assertIn(f"{name}.{key}.missing", issues)
                    device[key] = value

    def test_invalid_measurements(self):
        self.arm.update(joints_deg=[0] * 5, error_code=False, native_ik_joints_deg=[1] * 6)
        self.base["voltage_v"] = float("nan")
        issues = self.invoke(expected=1)["/api/state"]["issues"]
        self.assertCountEqual(issues, ["arm_0.joints_deg.invalid", "arm_0.error_code.invalid",
                                       "base_0.voltage_v.invalid"])

    def test_sim_replay_or_estop_cannot_pass(self):
        self.state.update(sim_mode=True, replay=dict(active=True), estop_active=True)
        issues = self.invoke(expected=1)["/api/state"]["issues"]
        self.assertCountEqual(issues, ["sim_mode", "replay.active", "estop_active"])

    def test_active_motion_cannot_pass_idle_check(self):
        for flag in ("ee_active", "joints_active", "drag_active", "home_active", "enabling"):
            with self.subTest(flag=flag):
                self.arm[flag] = True
                issues = self.invoke(expected=1)["/api/state"]["issues"]
                self.assertEqual(issues, [f"arm_0.{flag}"])
                self.arm[flag] = False

    def test_missing_devices(self):
        self.state.update(arms={}, bases=None)
        issues = self.invoke(expected=1)["/api/state"]["issues"]
        self.assertCountEqual(issues, ["arms.arm_0.missing", "bases.base_0.missing"])

    def test_offline_exit_and_private_exceptions(self):
        self.conn.request.side_effect = ConnectionRefusedError("private-host /Users/private")
        result = self.invoke("--url", "http://private-host:1234", expected=2)
        self.assertEqual(result["/"]["error"], "offline")
        self.assertNotIn("private", json.dumps(result))

    def test_bad_http_and_invalid_json(self):
        self.responses.update({"/": (200, b"wrong page"), "/styles.css": (404, b""),
                               "/app.js": (200, b"<html>fallback"), "/api/state": (200, b"{")})
        checks = self.invoke(expected=1)
        for path in self.responses:
            self.assertFalse(checks[path]["ok"])

    def test_reject_control_paths_and_redirects(self):
        self.invoke("--url", "http://example.invalid/api/arm/arm_0/home", expected=2)
        self.connect.assert_not_called()
        self.responses["/api/state"] = (302, b"")
        self.assertEqual(self.invoke(expected=1)["/api/state"]["error"], "http_302")
        self.assertEqual(self.conn.request.call_count, 7)

    def test_files_and_skipped_tests_and_privacy(self):
        self.arm.update(serial="private", last_message="/Users/private")
        self.state["logs"] = ["private-host"]
        self.run_tests.return_value = Mock(returncode=0, stdout=b"private",
                                           stderr=b"private\nRan 12 tests in 0.42s\n\nOK (skipped=2)\n")
        with patch.object(check.Path, "is_file", return_value=True) as exists:
            result = self.invoke("--check-files", "--check-tests")
        self.assertEqual(exists.call_count, 8)
        self.assertEqual(self.run_tests.call_args.args[0],
                         ["python3", "-m", "unittest", "discover", "-s", "tests"])
        self.assertEqual(result["tests"], dict(ok=True, passed=10, total=12))
        self.assertNotIn("private", json.dumps(result))

    def test_missing_file_and_failing_tests(self):
        self.run_tests.return_value = Mock(returncode=1, stderr=b"Ran 3 tests in 1s\n\nFAILED (errors=1)\n")
        with patch.object(check.Path, "is_file", side_effect=[False] + [True] * 7):
            result = self.invoke("--check-tests", "--check-files", expected=1)
        self.assertEqual(result["files"]["missing"], ["deploy/robot_studio/live_piper.py"])
        self.assertEqual(result["tests"], dict(ok=False, passed=2, total=3))

    def test_empty_discovery_is_not_success(self):
        self.run_tests.return_value = Mock(returncode=0, stderr=b"Ran 0 tests in 0s\n\nOK\n")
        self.assertFalse(self.invoke("--check-tests", expected=1)["tests"]["ok"])


if __name__ == "__main__":
    unittest.main()
