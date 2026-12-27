"""Serialized Studio registry. Only an explicitly armed PiPER can move hardware."""

from collections import Counter, deque
import logging
import math
import threading
import time

from deploy import agilex_status
from deploy.robot_studio.arm_sdk import PiPERArmSDK, _preview
from deploy.robot_studio.base_sdk import ScoutBaseSDK
from deploy.robot_studio.kinematics import _clip, _finite, estimate_gravity_compensation_nm
from deploy.robot_studio.live_piper import (
    CandleLight, DEFAULT_DRAG_PARAMS, LIVE_EE_DEFAULTS, LIVE_MIT_PRESETS, LivePiPERBridge,
    _MIT, _USB_LOCK, _mit_hold_frames,
)
from deploy.robot_studio.recorder import Conflict, DEFAULT_DIR, Recorder, Replay

_ACTIVE_FLAGS = ("drag_active", "home_active", "enabling", "ee_active", "joints_active")


class LiveDenied(PermissionError):
    """Live control has not been explicitly authorized."""


def _calib_status():
    return dict(loaded=False, running=False, progress=0., model_type=None,
                cv_rmse_nm=None, message="使用内置近似模型")


def _fit_demo(n, advance):
    """Generate offline targets only. Candidate poses must never reach the motion API."""
    try:
        from .gravity_calib import generate_calibration_poses, fit_gravity_model
    except ImportError:
        fit_gravity_model = None
        poses = [[0., 10. + 60.*i/n, -20. - 40.*i/n, 0., 0., 0.] for i in range(n)]
    else:
        poses = generate_calibration_poses(n)
    samples = []
    for i, q in enumerate(poses):
        tau = estimate_gravity_compensation_nm(q, payload_kg=.60)
        samples.append(dict(joints_deg=q, torques_nm=tau))
        if not advance((i + 1) / (n + 1)):
            return None
    if fit_gravity_model:
        return _model_dict(fit_gravity_model(samples))

    # Minimal constant model with leave-one-pose-out error when running standalone.
    columns = list(zip(*(s["torques_nm"] for s in samples)))
    means = [sum(col) / n for col in columns]
    mse = sum(((v - mean) * n / (n - 1))**2
              for col, mean in zip(columns, means) for v in col) / (6*n)
    return dict(loaded=True, model_type="constant", cv_rmse_nm=math.sqrt(mse),
                predict=lambda q: means[:])


def _model_dict(model):
    return dict(loaded=True, model_type=model.model_type, predict=model.predict,
                cv_rmse_nm=_finite(math.hypot(*model.cv_rmse_nm) / math.sqrt(6)))


def _read_telemetry():
    """Open persistent readers. Legacy providers may return plain sample dictionaries."""
    data = {}
    try:
        data["scout_bus"] = CandleLight.connect(agilex_status.SCOUT, 500_000, silent=True)
    except Exception as exc:
        data["scout"] = {"error": str(exc)}
    try:
        data["bridge"] = LivePiPERBridge().connect()
    except Exception as exc:
        data["piper"] = {"error": str(exc)}
    return data


class _ScoutReader:
    """Preserve the original consecutive-frame and age checks in short USB batches."""

    def __init__(self):
        self.bus = None
        self.frames, self.counts, self.seen = {}, Counter(), {}

    def receive(self, ident, data):
        if ident in (0x211, 0x221, *agilex_status.SCOUT_MOTORS):
            self.frames[ident] = data
            self.counts[ident] += 1
            self.seen[ident] = time.monotonic()

    def sample(self):
        now = time.monotonic()
        for ident, limit in ((0x211, .45), (0x221, .1)):
            if self.counts[ident] < 2 or now - self.seen[ident] > limit:
                if now - self.seen.get(ident, 0) > limit:
                    self.counts[ident] = 0
                return {"error": f"等待 SCOUT 0x{ident:X} 连续反馈"}
        frames = self.frames
        status = agilex_status.decode_scout_status(frames[0x211])
        return dict(status, serial=agilex_status.SCOUT, can_ready=agilex_status.can_ready(status),
                    motion=agilex_status.decode_scout_motion(frames[0x221]),
                    motors={f"0x{i:X}": agilex_status.decode_scout_motor_frame(i, frames[i])
                            for i in agilex_status.SCOUT_MOTORS if now - self.seen.get(i, -1) < 1.2},
                    raw_211=frames[0x211].hex(" "), count_211=self.counts[0x211],
                    count_221=self.counts[0x221], sample_end_unix_s=time.time())


def _fields(body, required="", optional=""):
    missing = set(required.split()) - body.keys()
    extra = body.keys() - set((required + " " + optional).split())
    if missing or extra:
        raise ValueError(f"缺少字段 {sorted(missing)}，未知字段 {sorted(extra)}")
    for key, value in body.items():
        if key in ("armed", "enable", "on_start", "on_task_end", "linear",
                   "use_native_ik", "unlock_fast", "loop"):
            if type(value) is not bool:
                raise ValueError(f"{key} 必须为布尔值")
        elif key in ("mode", "wheels", "preset", "action", "macro", "name"):
            if not isinstance(value, str):
                raise ValueError(f"{key} 必须为字符串")
        else:
            size = {"joints_deg": 6, "grav_gains": 6, "friction_gains": 6, "xyz_mm": 3, "rpy_deg": 3}.get(key)
            if size and (not isinstance(value, list) or len(value) != size):
                raise ValueError(f"{key} 需要 {size} 个数值")
            if not all(type(x) in (float, int) and math.isfinite(x)
                       for x in (value if size else [value])):
                raise ValueError(f"{key} 需要有限数值")


class HardwareHub:
    _USB_LOCK = _USB_LOCK

    def __init__(self, *, recordings_dir=DEFAULT_DIR, live_readonly=False, allow_live_arm=False,
                 gravity_calib=None):
        if type(live_readonly) is not bool or type(allow_live_arm) is not bool:
            raise ValueError("启动开关必须为布尔值")
        self.live_readonly = live_readonly
        self.allow_live_arm = allow_live_arm
        self.armed = self.estop_active = False
        # Only slot 0 has registered adapter serials. Never bind by enumeration order.
        self.arms = {"arm_0": PiPERArmSDK("arm_0", serial=agilex_status.PIPER, simulated=not live_readonly),
                     "arm_1": PiPERArmSDK("arm_1")}
        self._calib = {key: _calib_status() for key in self.arms}
        self._mit_presets = dict.fromkeys(self.arms, "balanced")
        self._preset_preview = set()
        self._calib_jobs = {}
        self._gravity_calib = gravity_calib
        self._models = {}
        self.bases = {"base_0": ScoutBaseSDK("base_0", serial=agilex_status.SCOUT, simulated=not live_readonly),
                      "base_1": ScoutBaseSDK("base_1")}
        self._orbit_scan = set()
        self.recorder = Recorder(recordings_dir)
        self._replay = None
        self._generation = 0
        self._logs = deque(maxlen=100)
        self._telemetry = {}
        self._bridge = None
        self._connecting = False
        self._last_alarm = None
        self._lock = threading.Lock()
        self._closed = threading.Event()
        self._log("只读遥测已开启" if live_readonly else "SIMULATION / PREVIEW")
        self._workers = [threading.Thread(target=self._run, name="studio-tick", daemon=True)]
        if live_readonly:
            self._workers.append(threading.Thread(target=self._poll, name="studio-usb", daemon=True))
        for worker in self._workers:
            worker.start()

    def _log(self, message, level="info"):
        self._logs.append(dict(ts=time.time(), level=level, message=message))

    def close(self):
        with self._lock:
            if self._closed.is_set():
                return
            self._closed.set()
            self._estop()
            self.recorder.stop()
        for worker in self._workers:
            worker.join(timeout=3)
        if self._bridge:
            self._bridge.close()

    def _poll(self):
        # Never hold the command/estop lock during a blocking adapter scan.
        reader = _ScoutReader()
        try:
            self._poll_devices(reader)
        finally:
            with self._USB_LOCK:
                if reader.bus:
                    reader.bus.close()

    def _poll_devices(self, reader):
        data = {}
        publish = 0
        while not self._closed.is_set():
            try:
                with self._USB_LOCK:
                    if self._closed.is_set():
                        return
                    if not self._bridge and not reader.bus:
                        data = dict(_read_telemetry())
                        reader.bus = data.pop("scout_bus", None)
                    if reader.bus:
                        reader.bus.drain(reader.receive, .001)
                        if time.monotonic() >= publish:
                            data["scout"] = reader.sample()
            except Exception as exc:
                data["scout"] = {"error": str(exc)}
                if reader.bus:
                    with self._USB_LOCK:
                        reader.bus.close()
                    reader.bus = None
            if time.monotonic() < publish:
                self._closed.wait(.002)
                continue
            publish = time.monotonic() + .05
            with self._lock:
                if "bridge" in data:
                    self._bridge = data.pop("bridge")
                if self._closed.is_set():
                    return
                self._telemetry.update(data)
                if "error" in data:
                    self._log(data["error"], "warning")
                try:
                    self._update_telemetry(data)
                except (ValueError, TypeError, KeyError) as exc:
                    self._log(f"遥测数据无效 {exc}", "error")
                    self._estop()
            self._closed.wait(.002 if reader.bus else .5)

    def _run(self):
        last = time.monotonic()
        while not self._closed.wait(1 / 60):
            with self._lock:
                if self._closed.is_set():
                    return
                now = time.monotonic()
                try:
                    self._sync_arm()
                    if not self.estop_active:
                        self._tick(min(now - last, 0.1))
                    if self._replay and self._replay.finished():
                        self._stop_replay()
                    if self.recorder.due(now):
                        self.recorder.sample(self._snapshot(), now)
                except Exception as exc:
                    logging.exception("Studio tick failed")
                    self._log(str(exc), "error")
                    self._estop()
                last = now

    def _replay_state(self):
        if self._replay:
            state, snapshot = self._replay.read()
            if state["active"]:
                return state, snapshot
            self._stop_replay()
            return state, None
        return dict(active=False, name=None, progress=0, speed=1, loop=False), None

    def state(self):
        with self._lock:
            replay, preview = self._replay_state()
            self._sync_arm()
            if preview:
                # Older recordings predate friction and calibration.
                for arm in preview["arms"].values():
                    arm["drag_params"] = {**DEFAULT_DRAG_PARAMS, **arm.get("drag_params", {})}
                    arm.setdefault("ff_torques_nm", [0.] * 6)
                    arm.setdefault("calib_status", _calib_status())
                    arm.setdefault("mit_preset", "balanced")
                    arm.setdefault("ee_active", False)
                    arm.setdefault("joints_active", False)
                    arm.setdefault("live_motion", None)
            return dict(ts=time.time(), sim_mode=not (self.live_readonly or self._bridge),
                        live_readonly=self.live_readonly, allow_live_arm=self.allow_live_arm,
                        armed=self.armed, estop_active=self.estop_active,
                        preview_only=not (self.allow_live_arm and self.armed),
                        recording=self.recorder.state(), replay=replay, logs=list(self._logs),
                        **(preview or self._snapshot()))

    def _stop_replay(self):
        self._generation += 1
        if self._replay:
            self._replay.close()
            self._replay = None

    def _check_playable(self):
        if self.estop_active or self._closed.is_set():
            raise Conflict("急停或关闭期间无法回放")
        if self.recorder.active or self._replay:
            raise Conflict("请先停止录制或回放")

    def _start_replay(self, body):
        _fields(body, "name", "speed loop")
        with self._lock:
            self._check_playable()
            generation = self._generation
        # Building a long index must not delay an estop. A stop cancels pending loads.
        replay = Replay(self.recorder.directory, **body)
        with self._lock:
            try:
                self._check_playable()
                if generation != self._generation:
                    raise Conflict("已取消回放")
                self._halt()
                self.armed = False
                replay.seek(0)
                self._replay = replay
                self._log(f"仅预览回放 {replay.name}")
            except Exception:
                replay.close()
                raise
        return {}

    def command(self, route, body):
        if route == ["replay", "start"]:
            return self._start_replay(body)
        if (len(route) == 3 and route[0] == "arm" and route[1] in self.arms
                and (route[2] in ("drag_start", "drag_params", "drag_stop")
                     or (route[1:] == ["arm_0", "home"] and self.allow_live_arm
                         and (self.live_readonly or self.armed or self._bridge)))):
            return self._live_command(route[1], route[2], body)
        with self._lock:
            if self._closed.is_set():
                raise Conflict("服务正在关闭")
            if (len(route) == 4 and route[0] == "arm" and route[2] == "calib"
                    and route[3] in ("start", "clear")):
                return self._calib_command(route[1], route[3], body)
            if len(route) == 2:
                return self._control(*route, body)
            if len(route) != 3:
                raise FileNotFoundError
            group, key, action = route
            if group == "arm" and key in self.arms:
                return self._arm(self.arms[key], action, body)
            if group == "base" and key in self.bases:
                return self._base(key, action, body)
            raise FileNotFoundError

    def _authorize(self, key):
        if not self.allow_live_arm:
            raise LiveDenied("未启用 --allow-live-arm，禁止真机控制")
        if not self.armed:
            raise LiveDenied("真机未解锁，请先确认 LIVE ARMED")
        if key != "arm_0":
            raise LiveDenied("仅 arm_0 绑定了 PiPER-H 真机")
        if self._closed.is_set():
            raise Conflict("服务正在关闭")
        self._ready()

    def _calib_access(self, key):
        if key not in self.arms:
            raise FileNotFoundError
        if self.live_readonly or self.allow_live_arm or self._bridge:
            self._authorize(key)

    def calib_status(self, key):
        with self._lock:
            self._calib_access(key)
            return dict(calib_status=self._calib[key].copy())

    def _cancel_calib(self, key):
        job = self._calib_jobs.pop(key, None)
        if job:
            job.set()
            self._calib[key].update(running=False, progress=0., message="标定已取消")

    def _calib_command(self, key, action, body):
        self._calib_access(key)
        self._ready()
        _fields(body, optional="n_poses" if action == "start" else "")
        if action == "clear":
            self._cancel_calib(key)
            if self._bridge:
                self._bridge.set_grav_calib(None)
            self._models.pop(key, None)
            self._calib[key] = _calib_status()
        else:
            n = body.get("n_poses", 24)
            if type(n) is not int or not 2 <= n <= 256:
                raise ValueError("n_poses 必须为 2~256 的整数")
            if key in self._calib_jobs or self._connecting:
                raise Conflict("正在标定或连接机械臂")
            arm = self.arms[key]
            if arm.get_state()["stopped"]:
                raise Conflict("请先重新使能机械臂")
            if self._bridge:
                self._sync_arm()
                sample = self._telemetry["piper"]
                if any(sample.get(k) for k in _ACTIVE_FLAGS):
                    raise Conflict("请先停止当前动作")
            self._guard_arm(arm)
            job = self._calib_jobs[key] = threading.Event()
            message = "正在加载本地模型" if self._gravity_calib else "离线演示拟合中，不驱动机械臂"
            self._calib[key].update(running=True, progress=0., message=message)
            try:
                threading.Thread(target=self._run_calib, args=(key, n, job),
                                 name=f"calib-{key}", daemon=True).start()
            except RuntimeError as exc:
                self._cancel_calib(key)
                raise Conflict("无法启动标定任务") from exc
        self._log(f"{key}/calib/{action}")
        return dict(calib_status=self._calib[key].copy())

    def _run_calib(self, key, n, job):
        def advance(progress):
            if job.wait(.025):
                return False
            with self._lock:
                if job.is_set():
                    return False
                self._calib[key]["progress"] = progress
                return True

        try:
            if self._gravity_calib:
                from .gravity_calib import load_calibration
                model = _model_dict(load_calibration(self._gravity_calib))
            else:
                model = _fit_demo(n, advance)
            with self._lock:
                if job.is_set():
                    return
                self._calib_access(key)
                self._sync_arm()
                self._guard_arm(self.arms[key])
                status = self._calib[key]
                if self._gravity_calib:
                    if self._bridge:
                        self._bridge.set_grav_calib(model)
                    message = "已加载本地重力模型"
                else:
                    model["model_type"] = "demo/" + model["model_type"]
                    message = "离线拟合完成，仅供仿真预览"
                loaded = bool(self._gravity_calib or self.arms[key].simulated)
                if loaded:
                    self._models[key] = model
                else:
                    message = f"离线演示 RMSE {model['cv_rmse_nm']:.3f} N·m，未改变真机模型"
                status.update(running=False, progress=1., message=message, loaded=loaded,
                              model_type=model["model_type"], cv_rmse_nm=model["cv_rmse_nm"])
                self._calib_jobs.pop(key)
                self._log(f"{key} {message}")
        except Exception as exc:
            with self._lock:
                if not job.is_set():
                    self._calib_jobs.pop(key)
                    self._calib[key].update(running=False, message=f"标定失败：{exc}")
                    self._log(f"{key} 标定失败：{exc}", "error")

    def _live_command(self, key, action, body):
        gains = "kp kd grav_gain grav_gains friction_gain friction_gains"
        options = {"home": "duration_s speed_pct", "drag_stop": "",
                   "drag_start": gains, "drag_params": gains}
        _fields(body, optional=options[action])
        with self._lock:
            # Keep the legacy locked home response for existing clients.
            if action == "home" and not self.armed:
                raise Conflict("真机槽位未解锁，仅允许读取反馈")
            self._authorize(key)
            if key in self._calib_jobs and action in ("drag_start", "home"):
                raise Conflict("请先完成或清除标定")
            if self._bridge:
                return self._execute_live(action, body)
            if self._connecting and action == "drag_stop":
                self._generation += 1
                return dict(preview_only=False, drag_active=False, home_active=False, enabling=False)
            if self.live_readonly or self._connecting or action not in ("drag_start", "home"):
                raise Conflict("等待 PiPER-H 连接和有效反馈")
            # --allow-live-arm alone leaves simulation untouched until an explicit action.
            self._connecting = True
            generation = self._generation
        bridge = LivePiPERBridge()
        try:
            bridge.connect()
            # Allow a cold adapter to receive an entire feedback cycle. A stop
            # during discovery invalidates this request before any data write.
            deadline = time.monotonic() + .3
            while time.monotonic() < deadline and not self._closed.is_set():
                if bridge.ready_for_control():
                    break
                self._closed.wait(.005)
            with self._lock:
                self._authorize(key)
                if generation != self._generation:
                    raise Conflict("已取消连接期间的动作")
                # A demo fit belongs exclusively to the simulated arm.
                if self._gravity_calib:
                    bridge.set_grav_calib(self._models.get(key))
                else:
                    self._models.pop(key, None)
                    self._calib[key] = _calib_status()
                self._bridge = bridge
                self.arms[key].simulated = False
                return self._execute_live(action, body)
        except Conflict:
            raise
        except (ImportError, OSError, RuntimeError) as exc:
            raise Conflict(f"真机操作失败：{exc}") from exc
        finally:
            with self._lock:
                self._connecting = False
            if self._bridge is not bridge:
                bridge.close()

    def _execute_live(self, action, body):
        bridge = self._bridge
        arm = self.arms["arm_0"]
        target = action in ("cartesian", "mit_preset", "joints", "gripper")
        if (target or action in ("drag_start", "home")) and arm.get_state()["stopped"]:
            raise Conflict("请先解除停止并重新使能机械臂")
        with self._USB_LOCK:
            if target:
                self._sync_arm()
                self._guard_arm(arm)
            try:
                if action == "drag_start":
                    bridge.start_drag(**body)
                    warning = "" if self._calib["arm_0"]["loaded"] else "重力模型未标定，"
                    self._log(f"请托稳机械臂，{warning}请从 0 缓慢提高补偿", "warning")
                elif action == "drag_params":
                    bridge.update_drag_params(**body)
                elif action == "drag_stop":
                    bridge.stop_drag(lock_hold=True)
                elif action == "joints":
                    bridge.move_joints(body["joints_deg"], speed_pct=body.get("speed_pct", 20),
                                       hold_s=body.get("hold_s", 2.0))
                    arm.target_joints_deg = body["joints_deg"][:]
                    arm.speed_pct = body.get("speed_pct", 20)
                elif action == "gripper":
                    bridge.command_gripper(**body)
                    arm.target_gripper_mm = body["stroke_mm"]
                elif action == "cartesian":
                    bridge.move_cartesian(**body)
                    mode = "move_l" if body.get("linear") else "move_p"
                    arm.speed_pct = body.get("speed_pct", LIVE_EE_DEFAULTS[mode + "_speed_pct"])
                elif action == "mit_preset":
                    angles = self._telemetry["piper"]["angles_deg"]
                    if angles is None:
                        raise RuntimeError("缺少实测关节角")
                    bridge.move_mit_hold(angles, preset=body["preset"])
                    self._mit_presets["arm_0"] = body["preset"]
                    arm.target_joints_deg = angles
                elif action == "home":
                    bridge.run_home(**body)
                    arm.speed_pct = body.get("speed_pct", 15)
            except (RuntimeError, OSError) as exc:
                self._log(str(exc), "error")
                raise Conflict(str(exc)) from exc
            self._sync_arm()
            sample = self._telemetry["piper"]
            self._log(f"arm_0/{action}")
            return dict(preview_only=False, drag_active=sample["drag_active"],
                        drag_params=sample["drag_params"], home_active=sample["home_active"],
                        enabling=sample["enabling"], ee_active=sample.get("ee_active", False),
                        joints_active=sample.get("joints_active", False), live_motion=sample.get("live_motion"),
                        mit_preset=self._mit_presets["arm_0"])

    def _ready(self):
        if self.estop_active:
            raise Conflict("急停锁定中，请人工解除")
        if self._replay:
            raise Conflict("请先停止回放")

    def _control(self, group, action, body):
        if group == "system":
            if action == "estop":
                self._estop()
            elif action == "clear_estop":
                _fields(body)
                if self.estop_active:
                    self._clear()
                    self.estop_active = False
                    self._log("已手动解除急停")
            elif action == "arm_live":
                _fields(body, "armed")
                if body["armed"]:
                    self._ready()
                    if not self.allow_live_arm:
                        raise ValueError("未启用 --allow-live-arm")
                if self.armed != body["armed"]:
                    self._halt()
                    self.armed = body["armed"]
                    self._log(f"LIVE ARMED={self.armed}，真机仅支持 arm_0 拖动、回零、关节、夹爪、末端运动和 MIT 保持")
            else:
                raise FileNotFoundError
            return dict(armed=self.armed, estop_active=self.estop_active)
        if group == "record":
            if action == "start":
                _fields(body, optional="name")
                if self._replay:
                    raise Conflict("请先停止回放")
                self.recorder.start(body.get("name"), self._snapshot())
            elif action == "stop":
                _fields(body)
                self.recorder.stop()
            else:
                raise FileNotFoundError
            self._log(f"record/{action} {self.recorder.name}")
            return dict(recording=self.recorder.state(), name=self.recorder.name)
        if group == "replay":
            if action == "stop":
                _fields(body)
                self._stop_replay()
            elif action == "seek":
                _fields(body, "progress")
                if not self._replay:
                    raise Conflict("当前未回放")
                self._replay.seek(body["progress"])
            else:
                raise FileNotFoundError
            return {}
        if group == "macro" and action == "run":
            _fields(body, "macro")
            self._ready()
            self._macro(body["macro"])
            self._log(f"macro/{body['macro']}")
            return {}
        raise FileNotFoundError

    def _arm_target(self, arm, action, body):
        key = arm.arm_id
        live = self.allow_live_arm and self.armed and key == "arm_0" and self._bridge
        if action == "joints":
            _fields(body, "joints_deg", "speed_pct hold_s" if live else "speed_pct")
        elif action == "gripper":
            _fields(body, "stroke_mm", "effort_nm")
        elif action == "cartesian":
            _fields(body, "xyz_mm rpy_deg", "linear use_native_ik speed_pct")
        else:
            _fields(body, "preset")
            if body["preset"] not in LIVE_MIT_PRESETS:
                raise ValueError("未知 MIT 档位")
        self._ready()
        # Target endpoints never open hardware. Explicit offline IK remains preview-only.
        if live and body.get("use_native_ik", True):
            self._authorize(key)
            if key in self._calib_jobs:
                raise Conflict("请先完成或清除标定")
            return self._execute_live(action, {k: v for k, v in body.items() if k != "use_native_ik"})
        if action != "mit_preset":
            preview = {"joints": arm.command_joints, "gripper": arm.command_gripper,
                       "cartesian": arm.command_cartesian}
            preview[action](**body)
            self._preset_preview.discard(key)
        else:
            if arm.simulated:
                arm.set_mode("mit")
                self._preset_preview.add(key)
            self._mit_presets[key] = body["preset"]
        self._log(f"{key}/{action} 仅预览")
        if action in ("joints", "gripper"):
            return dict(preview_only=True)
        return dict(preview_only=True, mit_preset=self._mit_presets[key], ee_active=False)

    def _arm(self, arm, action, body):
        if action in ("cartesian", "mit_preset", "joints", "gripper"):
            return self._arm_target(arm, action, body)
        methods = {
            "mode": (arm.set_mode, "mode", ""),
            "auto_home": (arm.set_auto_home, "", "on_start on_task_end"),
            "enable": (arm.enable, "enable", ""),
            "home": (arm.home, "", "duration_s speed_pct"),
            "mit": (arm.set_mit_params, "kp kd torque_ff_nm", "dq_des"),
        }
        if action == "preview_can":
            _fields(body)
            if arm.simulated and arm.mode == "mit" and arm.arm_id in self._preset_preview:
                batch = _mit_hold_frames(arm.joints_deg, arm.target_joints_deg, self._mit_presets[arm.arm_id])
                return dict(frames=_preview([_MIT, *(frame for frame, _ in batch)]))
            return dict(frames=arm.build_can_preview())
        if action not in methods:
            raise FileNotFoundError
        method, required, optional = methods[action]
        _fields(body, required, optional)
        if not (action == "enable" and not body["enable"]):
            self._ready()
            if action != "auto_home":
                self._guard_arm(arm)
        if action == "enable":
            if arm.arm_id == "arm_0" and not body["enable"]:
                self._stop_live()
            arm.enable(body["enable"])
        elif action == "mode":
            arm.set_mode(**body, allow_live=self.armed)
        else:
            method(**body)
        if action != "auto_home":
            self._preset_preview.discard(arm.arm_id)
        self._log(f"{arm.arm_id}/{action} {arm.last_message}")
        return dict(preview_only=True)

    def _guard_arm(self, arm):
        if arm.simulated:
            return
        if not self.armed:
            raise Conflict("真机槽位未解锁，仅允许读取反馈")
        if not arm.connected or arm.error_code or not self._fresh("piper"):
            raise Conflict("缺少有效且无故障的机械臂遥测")

    def _guard_base(self, key):
        self._ready()
        base = self.bases[key]
        if base.fault_code & 4:
            raise Conflict("底盘遥控信号丢失保护 0x0004 未清零")
        if base.simulated:
            return
        if not self.armed:
            raise Conflict("真机槽位未解锁，仅允许读取反馈")
        if not base.can_ready or not self._fresh("scout"):
            raise Conflict("缺少有效且就绪的底盘遥测")

    def _base(self, key, action, body):
        base = self.bases[key]
        methods = {
            "wheels": (base.set_wheels, "wheels", ""),
            "preset": (base.set_preset, "preset", "unlock_fast"),
            "drive_mode": (base.set_drive_mode, "mode", "radius_m speed_mps direction"),
            "vel": (base.command_vel, "vx vy wz", "steer_rad"),
            "direction": (base.command_direction, "action", "speed"),
            "stop_macro": (base.stop_macro, "", ""),
            "reset_pose": (base.reset_pose, "", ""),
        }
        if action not in methods:
            raise FileNotFoundError
        method, required, optional = methods[action]
        if action == "drive_mode" and isinstance(body.get("direction"), str):
            body = dict(body, direction={"ccw": 1, "cw": -1}[body["direction"]])
        _fields(body, required, optional)
        stop = (action == "stop_macro" or (action == "direction" and body["action"] == "stop")
                or (action == "vel" and not any(body.values())))
        if stop:
            self._stop_base(base)
            return {}
        if action in ("vel", "direction", "drive_mode"):
            self._guard_base(key)
        else:
            self._ready()
        method(**body)
        if action == "drive_mode" or not base.get_state()["macro_running"]:
            self._orbit_scan.discard(key)
        if action != "vel":
            self._log(f"{key}/{action} {base.last_message}")
        return dict(preview_only=True)

    def _fresh(self, name):
        sample = self._telemetry.get(name, {})
        return "error" not in sample and 0 <= time.time() - sample.get("sample_end_unix_s", 0) <= 3

    def _snapshot(self):
        arms = {key: arm.get_state() for key, arm in self.arms.items()}
        for key, state in arms.items():
            state.update(drag_active=False, drag_params=DEFAULT_DRAG_PARAMS.copy(),
                         mit_preset=self._mit_presets[key], ee_active=False,
                         joints_active=False, live_motion=None,
                         ff_torques_nm=[0.] * 6, calib_status=self._calib[key].copy())
            if state["simulated"] and state["mode"] == "drag_gravity":
                if key in self._models:
                    state["gravity_comp_nm"] = self._models[key]["predict"](state["joints_deg"])
                    state["gravity_source"] = self._models[key]["model_type"]
                bias = state["mit_params"]["torque_ff_nm"]
                state["ff_torques_nm"] = [_clip(x + bias, -3.5, 3.5) for x in state["gravity_comp_nm"]]
        bases = {key: base.get_state() for key, base in self.bases.items()}
        if self.live_readonly or self._bridge:
            devices = [(arms["arm_0"], "piper")]
            if self.live_readonly:
                devices.append((bases["base_0"], "scout"))
            for state, name in devices:
                sample = self._telemetry.get(name, {})
                state["telemetry"] = sample
                state["connected"] = state["connected"] and self._fresh(name)
                if not state["connected"]:
                    state["last_message"] = sample.get("error", "等待有效反馈")
            arms["arm_0"]["armed"] = self.armed
            arms["arm_0"].update(motor_currents_a=[None] * 6, motor_speeds_rad_s=[None] * 6)
            sample = self._telemetry.get("piper", {})
            for key in ("motor_currents_a", "motor_speeds_rad_s", "motor_positions_rad",
                        "drag_active", "ff_torques_nm", "home_active", "enabling", "alarm", "ee_active",
                        "joints_active", "live_motion", "ctrl_mode", "arm_status", "move_mode", "enabled_joints"):
                if key in sample:
                    arms["arm_0"][key] = sample[key]
            arms["arm_0"]["drag_params"].update(sample.get("drag_params", {}))
            bases["base_0"]["can_ready"] &= bases["base_0"]["connected"]
            bases["base_0"]["error_code"] = bases["base_0"]["fault_code"]
            scout_sample = self._telemetry.get("scout", {})
            bases["base_0"]["voltage_v"] = bases["base_0"].get("battery_voltage_v")
            bases["base_0"]["control_mode"] = scout_sample.get("control_mode")
        return dict(arms=arms, bases=bases)

    def _update_telemetry(self, data):
        base, arm = self.bases["base_0"], self.arms["arm_0"]
        scout, piper = data.get("scout", {}), data.get("piper", {})
        base.update_live_status(dict(scout, connected=self._fresh("scout")))
        if not base.can_ready:
            self._stop_base(base)
        if not self._bridge:
            self._feedback(arm, piper)

    @staticmethod
    def _feedback(arm, piper):
        frames = {int(key, 16): bytes.fromhex(frame["raw_hex"])
                  for key, frame in piper.get("frames", {}).items()}
        arm.update_feedback(frames)
        arm.enabled = arm.connected and len(piper.get("enabled_joints", [])) == 6

    def _sync_arm(self):
        if not self._bridge:
            return
        arm = self.arms["arm_0"]
        old = self._telemetry.get("piper", {})
        sample = self._bridge.snapshot()
        self._telemetry["piper"] = sample
        if sample["alarm"] and sample["alarm"] != self._last_alarm:
            self._log(sample["alarm"], "error")
        self._last_alarm = sample["alarm"]
        try:
            self._feedback(arm, sample)
        except ValueError as exc:
            # Invalid measured limits must not take the state/estop API offline.
            sample["error"] = str(exc)
            arm.connected = arm.enabled = False
            return
        if sample["drag_active"]:
            arm.mode = "drag_gravity"
            arm.target_joints_deg = arm.joints_deg[:]
        elif sample["home_active"]:
            arm.mode = "move_j"
            arm.target_joints_deg = [0.] * 6
        elif sample.get("joints_active"):
            # Feedback updates joints_deg only. Keep the accepted endpoint until stop.
            arm.mode = "move_j"
        elif sample.get("ee_active"):
            arm.mode = sample["ee_mode"]
        elif not self.estop_active and any(old.get(k) for k in _ACTIVE_FLAGS):
            arm.mode = "move_j"
            arm.target_joints_deg = arm.joints_deg[:]

    def _tick(self, dt):
        for arm in self.arms.values():
            arm.step_sim(dt)
        for key, base in self.bases.items():
            if not base.simulated and base.can_ready and not self._fresh("scout"):
                base.update_live_status({"connected": False})
                self._stop_base(base)
            base.step_sim(dt)
            if key in self._orbit_scan and abs(base.orbit_params["angle_rad"]) >= math.tau:
                self._stop_base(base)

    def _estop(self):
        self.estop_active = True
        self._stop_live()
        self.armed = False
        self._stop_replay()
        self._orbit_scan.clear()
        for device in (*self.arms.values(), *self.bases.values()):
            try:
                device.estop()
            except Exception as exc:
                self._log(f"急停失败 {exc}", "error")
        self._log("全局急停，机械臂须重新使能", "warning")

    def _clear(self):
        # Arms stay disabled until an explicit /enable. Never restart a trajectory.
        for base in self.bases.values():
            base.clear_estop()

    def _stop_base(self, base):
        self._orbit_scan.discard(base.base_id)
        base.stop_macro()

    def _halt(self):
        self._generation += 1
        self._stop_live()
        for base in self.bases.values():
            self._stop_base(base)
        for arm in self.arms.values():
            arm.set_mode("standby")

    def _stop_live(self):
        for key in list(self._calib_jobs):
            self._cancel_calib(key)
        if self._connecting:
            self._generation += 1
        if self._bridge:
            try:
                with self._USB_LOCK:
                    self._bridge.stop_drag(lock_hold=True)
            except Exception as exc:
                self._log(f"真机锁定失败：{exc}", "error")

    def _macro(self, name):
        if name not in ("observe_pose", "travel_stow", "home_all", "orbit_scan"):
            raise ValueError("未知联动宏")
        if name == "orbit_scan":
            for key in self.bases:
                self._guard_base(key)
            if any(not b.simulated and b.wheels != "mecanum" for b in self.bases.values()):
                raise Conflict("绕点扫视需要先确认真机底盘已换装麦轮")
        for arm in self.arms.values():
            self._guard_arm(arm)
            if arm.get_state()["stopped"]:
                raise Conflict("请先重新使能机械臂")
        try:
            for base in self.bases.values():
                self._stop_base(base)
            for arm in self.arms.values():
                if name == "home_all":
                    arm.home()
                else:
                    target = [0, 20, -20, 0, 0, 0] if name == "travel_stow" else [0, 45, -45, 0, 20, 0]
                    arm.command_joints(joints_deg=target)
            if name == "orbit_scan":
                for key, base in self.bases.items():
                    if base.simulated:
                        base.set_wheels("mecanum")
                    base.set_drive_mode(mode="orbit_target", radius_m=0.5, speed_mps=0.1, direction=1)
                    self._orbit_scan.add(key)
        except Exception:
            self._estop()
            raise
