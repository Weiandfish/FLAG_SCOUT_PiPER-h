"""Loopback HTTP integration tests. All hardware readers are replaced before startup."""

from concurrent.futures import ThreadPoolExecutor
import http.client
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import threading
import time
import unittest
from unittest.mock import Mock, patch

from deploy.robot_studio import hardware_hub
from deploy.robot_studio.server import WEB_DIR, create_server


class StudioHTTPTest(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.web = self.root / "web"
        self.web.mkdir()
        (self.web / "index.html").write_text("<h1>Studio</h1>")
        (self.root / "private.txt").write_text("private")
        (self.web / "escape.txt").symlink_to(self.root / "private.txt")
        self.directory = self.root / "recordings"
        reader = patch.object(hardware_hub, "_read_telemetry",
                              side_effect=AssertionError("unexpected telemetry"))
        self.reader = reader.start()
        self.addCleanup(reader.stop)
        guard = patch.object(hardware_hub.CandleLight, "connect", side_effect=AssertionError("unexpected USB"))
        self.usb = guard.start()
        self.addCleanup(guard.stop)

    def start(self, **options):
        options.setdefault("web_dir", self.web)
        server = create_server(port=0, recordings_dir=self.directory, **options)
        self.addCleanup(server.server_close)
        worker = threading.Thread(target=server.serve_forever, args=(0.01,), daemon=True)
        worker.start()
        self.addCleanup(worker.join, 2)
        self.addCleanup(server.shutdown)
        self.address = server.server_address
        return server

    def request(self, method, path, body=None, status=200, **headers):
        conn = http.client.HTTPConnection(*self.address, timeout=3)
        try:
            if isinstance(body, dict):
                body = json.dumps(body)
            conn.request(method, path, body, {"Content-Type": "application/json", **headers})
            response = conn.getresponse()
            data = response.read()
            self.assertEqual(response.status, status, (path, data))
            if response.getheader("Content-Type").startswith("application/json"):
                data = json.loads(data)
                self.assertIs(data["ok"], status == 200)
                if status != 200:
                    self.assertTrue(data["error"])
            return data
        finally:
            conn.close()

    def post(self, path, status=200, **params):
        return self.request("POST", "/api/" + path, params, status)

    def state(self):
        return self.request("GET", "/api/state")

    def wait_for(self, predicate, timeout=2):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            state = self.state()
            if predicate(state):
                return state
            time.sleep(0.015)
        self.fail("state did not reach expected condition")

    def test_state_and_live_gate(self):
        self.start()
        state = self.state()
        self.assertEqual(set(state["arms"]), {"arm_0", "arm_1"})
        self.assertEqual(set(state["bases"]), {"base_0", "base_1"})
        self.assertTrue(state["sim_mode"])
        for key in ("live_readonly", "allow_live_arm", "armed", "estop_active"):
            self.assertFalse(state[key])
        self.assertIsInstance(state["logs"], list)
        self.post("system/arm_live", 400, armed=True)
        self.post("system/arm_live", 400, armed="false")
        self.post("system/arm_live", armed=False)
        self.assertFalse(self.state()["armed"])
        self.reader.assert_not_called()

    @unittest.skipUnless((WEB_DIR / "app.js").exists(), "前端尚未落盘")
    def test_studio_static_files(self):
        self.start(web_dir=WEB_DIR)
        for name in ("index.html", "app.js", "styles.css"):
            path = "/" if name == "index.html" else "/" + name
            self.assertEqual(self.request("GET", path + "?v=1"), (WEB_DIR / name).read_bytes())
        self.reader.assert_not_called()

    def test_estop_latches_and_disarms(self):
        self.start(allow_live_arm=True)
        self.assertFalse(self.state()["armed"])
        self.post("system/arm_live", armed=True)
        self.assertTrue(self.state()["armed"])
        self.post("system/estop")
        state = self.state()
        self.assertTrue(state["estop_active"])
        self.assertFalse(state["armed"])
        self.post("system/arm_live", 409, armed=True)
        self.post("arm/arm_1/home", 409)
        self.post("base/base_0/vel", 409, vx=0.1, vy=0, wz=0)
        self.post("macro/run", 409, macro="orbit_scan")
        self.post("system/clear_estop")
        state = self.state()
        self.assertFalse(state["estop_active"])
        self.assertFalse(state["armed"])
        self.reader.assert_not_called()

    def test_record_list_seek_loop_and_estop(self):
        self.start()
        self.assertEqual(self.request("GET", "/api/recordings")["items"], [])
        name = "双臂双车-01"
        self.post("record/start", name=name)
        self.post("record/start", 409, name="conflict")
        self.post("arm/arm_0/mode", mode="move_j")
        self.wait_for(lambda s: s["recording"]["frames"] >= 4)
        self.post("record/stop")
        self.assertFalse(self.state()["recording"]["active"])
        self.post("record/start", 409, name=name)
        path = self.directory / (name + ".jsonl")
        frames = [json.loads(line) for line in path.read_text().splitlines()]
        item, = self.request("GET", "/api/recordings")["items"]
        self.assertEqual(item["name"], name)
        self.assertEqual(item["frames"], len(frames))
        self.assertEqual(item["size_bytes"], path.stat().st_size)
        self.assertTrue(item["created_at"])
        self.assertGreater(item["duration_s"], 0)
        self.assertEqual(frames[0]["t"], 0)
        for frame in frames:
            self.assertEqual(len(frame["arms"]), 2)
            self.assertEqual(len(frame["bases"]), 2)
        for speed in [0.24, 2.1, True, "1"]:
            self.post("replay/start", 400, name=name, speed=speed)
        self.post("replay/start", name=name, speed=0.25, loop=True)
        self.assertTrue(self.state()["replay"]["active"])
        self.post("replay/seek", 400, progress=-0.1)
        self.post("replay/seek", 400, progress=1.01)
        self.post("replay/seek", progress=0.65)
        self.assertGreaterEqual(self.state()["replay"]["progress"], 0.65)
        self.post("replay/stop")
        self.assertFalse(self.state()["replay"]["active"])
        self.post("replay/start", name=name, speed=2)
        self.wait_for(lambda s: not s["replay"]["active"])
        self.post("replay/start", name=name, loop=True)
        self.post("system/estop")
        self.assertFalse(self.state()["replay"]["active"])
        self.post("replay/start", 409, name=name)
        self.post("system/clear_estop")
        self.assertFalse(self.state()["replay"]["active"])

    def test_traversal_and_bad_input(self):
        self.start()
        self.assertEqual(self.request("GET", "/"), b"<h1>Studio</h1>")
        for path in ["/../private.txt", "/%2e%2E%2fprivate.txt", "/escape.txt",
                     "/api/missing", "/%5c..%5cprivate.txt"]:
            self.request("GET", path, status=404)
        self.directory.mkdir()
        (self.directory / "escape.jsonl").symlink_to(self.root / "private.txt")
        for name in ["../bad", "a/b", "a\\b", "..", "/tmp/foo", "escape", "a\x00b"]:
            self.post("record/start", 400, name=name)
            self.post("replay/start", 400, name=name)
        self.assertEqual((self.root / "private.txt").read_text(), "private")
        self.post("replay/start", 404, name="missing")
        self.post("arm/arm_2/home", 404)
        self.post("base/base_0/__init__", 404)
        self.post("arm/arm_0/joints", 400, joints_deg=[0] * 5)
        self.post("base/base_1/vel", 400, vx=float("nan"), vy=0, wz=0)
        self.post("arm/arm_0/home", 400, execute=True)
        for body in ["[1]", "{", "null"]:
            self.request("POST", "/api/system/clear_estop", body, 400)
        self.request("POST", "/api/system/clear_estop", {}, 400, Origin="http://elsewhere")

    def test_live_fault_blocks_motion_and_macro_but_allows_stop(self):
        self.reader.side_effect = None
        self.reader.return_value = {
            "scout": {"vehicle_state": 0, "control_mode": 1, "error_code": 4,
                      "can_ready": False, "sample_end_unix_s": time.time()},
            "piper": {"error": "offline"},
        }
        self.start(live_readonly=True, allow_live_arm=True)
        state = self.wait_for(lambda s: s["bases"]["base_0"].get("error_code") == 4)
        self.assertTrue(state["live_readonly"])
        self.assertFalse(state["sim_mode"])
        self.post("system/arm_live", armed=True)
        for route, payload in [
            ("base/base_0/vel", dict(vx=0.05, vy=0, wz=0)),
            ("base/base_0/drive_mode", dict(mode="orbit")),
            ("base/base_0/direction", dict(action="forward")),
            ("macro/run", dict(macro="orbit_scan")),
        ]:
            error = self.post(route, 409, **payload)["error"]
            self.assertIn("0x0004", error)
        self.post("base/base_0/stop_macro")
        self.post("base/base_0/vel", vx=0, vy=0, wz=0)
        self.post("system/estop")

    def test_blocking_telemetry_never_holds_estop_lock(self):
        entered, release = threading.Event(), threading.Event()

        def read():
            entered.set()
            release.wait(4)
            return {"error": "USB-CAN offline"}

        self.reader.side_effect = read
        self.start(live_readonly=True)
        self.addCleanup(release.set)
        self.assertTrue(entered.wait(1))
        self.post("system/estop")
        self.assertTrue(self.state()["estop_active"])
        release.set()

    def test_preview_never_restores_authorization_or_changes_sdk_state(self):
        self.start(allow_live_arm=True)
        self.directory.mkdir()
        frame = {"armed": True, "estop_active": False,
                 "arms": {"arm_0": {"mode": "recorded"}, "arm_1": {}},
                 "bases": {"base_0": {}, "base_1": {}}}
        (self.directory / "sample.jsonl").write_text(
            "".join(json.dumps(dict(t=t, **frame)) + "\n" for t in [0, 10]))
        original = self.state()["arms"]["arm_0"]["mode"]
        self.post("system/arm_live", armed=True)
        self.post("replay/start", name="sample")
        state = self.state()
        self.assertFalse(state["armed"])
        self.assertEqual(state["arms"]["arm_0"]["mode"], "recorded")
        self.post("system/arm_live", 409, armed=True)
        self.post("replay/stop")
        self.assertEqual(self.state()["arms"]["arm_0"]["mode"], original)

    def test_joints_and_gripper_without_bridge_always_preview(self):
        self.start(allow_live_arm=True)
        for armed in (False, True):
            self.post("system/arm_live", armed=armed)
            for key in ("arm_0", "arm_1"):
                route = f"arm/{key}/"
                q = [1, 2, -3, 4, 5, 6]
                self.assertTrue(self.post(route + "joints", joints_deg=q, speed_pct=80)["preview_only"])
                self.assertTrue(self.post(route + "gripper", stroke_mm=25, effort_nm=4)["preview_only"])
                state = self.state()["arms"][key]
                self.assertFalse(state["joints_active"])
                self.assertIsNone(state["live_motion"])
                self.assertEqual(state["target_joints_deg"], q)
                self.assertEqual(state["target_gripper_mm"], 25)
        self.reader.assert_not_called()
        self.usb.assert_not_called()

    def test_live_targets_use_existing_bridge_and_propagate_conflicts(self):
        bridge = Mock(spec=hardware_hub.LivePiPERBridge)
        frames = {key: {"raw_hex": "00" * 8} for key in ("0x2A1", "0x2A5", "0x2A6", "0x2A7")}
        bridge.snapshot.side_effect = lambda: dict(
            frames=frames, enabled_joints=list(range(1, 7)), sample_end_unix_s=time.time(),
            alarm=None, drag_active=False, drag_params={}, home_active=False, enabling=False,
            joints_active=bridge.move_joints.called, live_motion="move_j" if bridge.move_joints.called else None)
        self.reader.side_effect = None
        self.reader.return_value = dict(bridge=bridge)
        self.start(live_readonly=True, allow_live_arm=True)
        self.wait_for(lambda s: s["arms"]["arm_0"]["connected"])
        self.post("system/arm_live", armed=True)
        route = "arm/arm_0/"
        q = [5, 10, -5, 0, 0, 0]
        self.assertFalse(self.post(route + "joints", joints_deg=q)["preview_only"])
        bridge.move_joints.assert_called_once_with(q, speed_pct=20, hold_s=2.)
        self.assertFalse(self.post(route + "gripper", stroke_mm=72, effort_nm=1.5)["preview_only"])
        bridge.command_gripper.assert_called_once_with(stroke_mm=72, effort_nm=1.5)
        state = self.state()["arms"]["arm_0"]
        self.assertEqual((state["joints_active"], state["live_motion"]), (True, "move_j"))
        self.assertEqual(state["target_joints_deg"], q)
        bridge.command_gripper.side_effect = RuntimeError("反馈超时")
        self.post(route + "gripper", 409, stroke_mm=42)
        self.assertEqual(self.state()["arms"]["arm_0"]["target_gripper_mm"], 72)
        self.usb.assert_not_called()

    def test_arm_controls_and_frame_preview(self):
        self.start()
        self.post("arm/arm_0/enable", enable=True)
        self.post("arm/arm_0/auto_home", on_start=True, on_task_end=True)
        self.post("arm/arm_0/mode", mode="move_j")
        state = self.state()
        arm = state["arms"]["arm_0"]
        self.assertTrue(arm["enabled"] and arm["auto_home_on_start"] and arm["auto_home_on_task_end"])
        self.assertEqual(arm["mode"], "move_j")
        self.assertEqual(state["arms"]["arm_1"]["mode"], "standby")
        self.post("arm/arm_0/cartesian", xyz_mm=arm["end_pose"]["xyz_mm"],
                  rpy_deg=arm["end_pose"]["rpy_deg"], linear=True, use_native_ik=True)
        self.assertEqual(self.state()["arms"]["arm_0"]["mode"], "move_l")
        self.post("arm/arm_0/joints", joints_deg=[5, 10, -5, 0, 0, 0], speed_pct=30)
        frames = self.post("arm/arm_0/preview_can")["frames"]
        self.assertEqual([f["id"] for f in frames], ["0x151", "0x155", "0x156", "0x157"])
        self.post("arm/arm_0/gripper", stroke_mm=25, effort_nm=1)
        self.assertEqual(self.state()["arms"]["arm_0"]["target_gripper_mm"], 25)
        self.post("arm/arm_0/mode", mode="mit")
        self.post("arm/arm_0/mit", kp=6, kd=0.8, torque_ff_nm=0, dq_des=0)
        self.assertEqual(len(self.post("arm/arm_0/preview_can")["frames"]), 7)
        self.post("arm/arm_0/home", duration_s=1, speed_pct=15)
        self.assertEqual(self.state()["arms"]["arm_0"]["target_joints_deg"], [0] * 6)
        self.post("arm/arm_0/enable", enable=False)
        self.post("arm/arm_0/mode", 400, mode="invalid")

    def test_base_controls_and_stop(self):
        self.start()
        self.post("base/base_1/wheels", wheels="standard")
        self.post("base/base_1/vel", 400, vx=0, vy=0.1, wz=0)
        self.post("base/base_1/wheels", wheels="mecanum")
        self.post("base/base_1/preset", 400, preset="fast_demo")
        self.post("base/base_1/preset", preset="fast_demo", unlock_fast=True)
        self.post("base/base_1/drive_mode", mode="orbit_target", radius_m=1,
                  speed_mps=0.1, direction=-1)
        self.assertTrue(self.state()["bases"]["base_1"]["macro_running"])
        self.post("base/base_1/stop_macro")
        self.post("base/base_1/direction", action="forward", speed=0.1)
        self.post("base/base_1/vel", vx=0.1, vy=0.1, wz=0, steer_rad=0)
        self.wait_for(lambda s: s["bases"]["base_1"]["pose"]["x"] > 0)
        self.post("base/base_1/vel", vx=0, vy=0, wz=0)
        self.post("base/base_1/reset_pose")
        base = self.state()["bases"]["base_1"]
        self.assertFalse(any(base["cmd_vel"].values()))
        self.assertFalse(any(base["target_vel"].values()))
        self.assertFalse(any(base["pose"].values()))
        self.assertFalse(base["macro_running"])

    def test_macros_estop_and_clear_leave_all_devices_stationary(self):
        self.start()
        for macro in ["observe_pose", "travel_stow", "home_all", "orbit_scan"]:
            self.post("macro/run", macro=macro)
        self.wait_for(lambda s: all(b["macro_running"] and any(b["cmd_vel"].values())
                                    for b in s["bases"].values()))
        self.post("system/estop")
        state = self.state()
        for a in state["arms"].values():
            self.assertTrue(a["stopped"])
            self.assertEqual(a["target_joints_deg"], a["joints_deg"])
        for b in state["bases"].values():
            self.assertTrue(b["estop_active"])
            self.assertFalse(b["macro_running"] or any(b["cmd_vel"].values()))
        self.post("system/clear_estop")
        time.sleep(0.06)
        after = self.state()
        for key, arm in after["arms"].items():
            self.assertFalse(arm["enabled"])
            self.assertEqual(arm["joints_deg"], state["arms"][key]["joints_deg"])
            self.post(f"arm/{key}/enable", enable=True)
        for key, base in after["bases"].items():
            self.assertFalse(base["estop_active"])
            self.assertEqual(base["pose"], state["bases"][key]["pose"])
        self.post("macro/run", macro="home_all")

    def test_live_feedback_and_fault_during_motion(self):
        fault = threading.Event()

        def sample():
            code = 4 if fault.is_set() else 0
            now = time.time()
            return {
                "scout": dict(vehicle_state=0, control_mode=1, error_code=code,
                              can_ready=not code, sample_end_unix_s=now),
                "piper": dict(sample_end_unix_s=now, frames={
                    "0x2A1": {"raw_hex": "00" * 8},
                    "0x2A5": {"raw_hex": "000003e800000000"},
                    "0x2A6": {"raw_hex": "00" * 8},
                    "0x2A7": {"raw_hex": "00" * 8},
                }),
            }

        self.reader.side_effect = sample
        self.start(live_readonly=True, allow_live_arm=True)
        state = self.wait_for(lambda s: s["bases"]["base_0"]["can_ready"])
        self.assertEqual(state["arms"]["arm_0"]["joints_deg"][0], 1)
        self.assertFalse(state["arms"]["arm_0"]["simulated"])
        self.assertTrue(state["arms"]["arm_1"]["simulated"])
        self.post("arm/arm_0/home", 409)
        self.post("base/base_0/direction", 409, action="forward")
        self.post("system/arm_live", armed=True)
        self.post("macro/run", 409, macro="orbit_scan")
        self.assertEqual(self.state()["bases"]["base_0"]["wheels"], "standard")
        self.post("base/base_0/drive_mode", mode="square_patrol", direction="cw")
        self.assertTrue(self.state()["bases"]["base_0"]["macro_running"])
        fault.set()
        state = self.wait_for(lambda s: s["bases"]["base_0"]["fault_code"] == 4)
        base = state["bases"]["base_0"]
        self.assertFalse(base["macro_running"] or base["can_ready"] or any(base["cmd_vel"].values()))

    def test_estop_cancels_inflight_replay_even_after_clear(self):
        self.start()
        self.post("record/start", name="queued")
        self.post("record/stop")
        entered, release = threading.Event(), threading.Event()
        replay = hardware_hub.Replay

        def delayed_load(*args, **kwargs):
            entered.set()
            release.wait(3)
            return replay(*args, **kwargs)

        with patch.object(hardware_hub, "Replay", delayed_load), ThreadPoolExecutor(1) as pool:
            pending = pool.submit(self.post, "replay/start", 409, name="queued", loop=True)
            try:
                self.assertTrue(entered.wait(1))
                self.post("system/estop")
                self.post("system/clear_estop")
            finally:
                release.set()
            pending.result(timeout=2)
        self.assertFalse(self.state()["replay"]["active"])
