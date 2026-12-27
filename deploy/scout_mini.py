"""Short, open-loop SCOUT MINI commands. Preview by default, ROS 2 on request."""

from __future__ import annotations

import argparse
from collections.abc import Mapping
from contextlib import ExitStack
from dataclasses import dataclass
import json
import math
from numbers import Real
import signal
import threading
import time


WHEELS = ("standard", "mecanum")
TOPIC = "/cmd_vel"
PERIOD = 0.05
STATUS_TIMEOUT = 0.25
# Conservative commissioning limits, not the manufacturer's performance limits.
MAX_LINEAR = 0.15
MAX_YAW = 0.4
MAX_SECONDS = 2.0


@dataclass(frozen=True)
class Velocity:
    vx: float = 0.0  # forward, m/s
    vy: float = 0.0  # left, m/s
    wz: float = 0.0  # counterclockwise, rad/s


STOP = Velocity()
DIRECTIONS = {
    "forward": (1, 0, 0),
    "backward": (-1, 0, 0),
    "turn_left": (0, 0, 1),
    "turn_right": (0, 0, -1),
    "strafe_left": (0, 1, 0),
    "strafe_right": (0, -1, 0),
    "stop": (0, 0, 0),
}


def can_ready(status_dict) -> bool:
    """Check only the three CAN status fields. Does not establish freshness or safety."""
    if not isinstance(status_dict, Mapping):
        return False
    fields = ("vehicle_state", "control_mode", "error_code")
    values = tuple(status_dict.get(key) for key in fields)
    return all(type(v) is int for v in values) and values == (0, 1, 0)


def _finite(value) -> float:
    if isinstance(value, bool) or not isinstance(value, Real):
        raise ValueError("速度和时间必须是有限数值")
    try:
        number = float(value)
    except OverflowError as exc:
        raise ValueError("速度或时间超出数值范围") from exc
    if not math.isfinite(number):
        raise ValueError("速度和时间必须是有限数值")
    return number or 0.0  # canonicalize -0.0 for Twist and JSON


def move(action: str, *, speed: float | None = None, seconds: float = 0.4,
         wheels: str = "standard", execute: bool = False) -> Velocity:
    """Select a direction. Speed is a positive magnitude in m/s or rad/s."""
    if action not in DIRECTIONS:
        raise ValueError(f"未知动作 {action!r}，可选 {', '.join(DIRECTIONS)}")
    x, y, z = DIRECTIONS[action]
    if speed is None:
        speed = 0.2 if z else 0.08
    speed = _finite(speed)
    if speed <= 0:
        raise ValueError("速度大小必须是有限正数，停车请用 stop")
    return drive(vx=x * speed, vy=y * speed, wz=z * speed,
                 seconds=seconds, wheels=wheels, execute=execute)


def drive(*, vx: float = 0.0, vy: float = 0.0, wz: float = 0.0,
          seconds: float = 0.4, wheels: str = "standard",
          execute: bool = False) -> Velocity:
    """Preview or send a bounded body-frame velocity. Returns the request, not feedback."""
    if wheels not in WHEELS or type(execute) is not bool:
        raise ValueError("wheels 只能为 standard 或 mecanum，execute 必须是布尔值")
    if wheels == "standard" and vy != 0:
        raise ValueError("普通轮不支持横移。换装麦克纳姆轮并确认 Omni 模式后再使用 mecanum")
    vx, vy, wz, seconds = map(_finite, (vx, vy, wz, seconds))
    if math.hypot(vx, vy) > MAX_LINEAR or abs(wz) > MAX_YAW:
        raise ValueError(f"调试限速为合成线速度 {MAX_LINEAR} m/s，角速度 {MAX_YAW} rad/s")
    if not PERIOD <= seconds <= MAX_SECONDS:
        raise ValueError(f"单次动作时长须在 {PERIOD} 到 {MAX_SECONDS} 秒之间")
    cmd = Velocity(vx, vy, wz)
    if execute:
        _execute_ros(cmd, seconds, wheels)
    return cmd


def build_motion_summary(cmd: Velocity, seconds: float, wheels: str) -> dict:
    """Validated body-frame target, m/s and rad/s. No hardware or ROS access."""
    cmd = drive(vx=cmd.vx, vy=cmd.vy, wz=cmd.wz, seconds=seconds, wheels=wheels)
    return {"wheels": wheels, "seconds": float(seconds), "vx": cmd.vx,
            "vy": cmd.vy, "wz": cmd.wz, "stop": cmd == STOP}


def _pulse(send, cmd: Velocity, seconds: float, *, check=None) -> None:
    try:
        deadline = time.monotonic() + seconds
        started = False
        while cmd != STOP and time.monotonic() < deadline:
            if check is not None:
                check()
                if time.monotonic() >= deadline:
                    break
            send(cmd)
            started = True
            time.sleep(max(0.0, min(PERIOD, deadline - time.monotonic())))
        if cmd != STOP and not started:
            raise RuntimeError("点动时间窗已过，未发布非零速度")
    finally:
        # A failed publish or interrupted wait must not skip the remaining attempts.
        first_error = None
        for _ in range(3):
            try:
                send(STOP)
            except (Exception, KeyboardInterrupt) as exc:
                first_error = first_error or exc
            try:
                time.sleep(PERIOD)
            except (Exception, KeyboardInterrupt) as exc:
                first_error = first_error or exc
        if first_error is not None:
            raise first_error


def _check_driver(node, executor, wheels: str) -> None:
    from rcl_interfaces.msg import ParameterType
    from rcl_interfaces.srv import GetParameters

    client = node.create_client(GetParameters, "/scout/get_parameters")
    if not client.wait_for_service(timeout_sec=2.0):
        raise RuntimeError("找不到松灵 /scout 驱动参数服务")
    names = ["is_scout_mini", "is_omni_wheel", "simulated_robot"]
    future = client.call_async(GetParameters.Request(names=names))
    executor.spin_until_future_complete(future, timeout_sec=2.0)
    if not future.done():
        future.cancel()
        raise RuntimeError("读取 /scout 参数超时")
    response = future.result()
    if response is None:
        raise RuntimeError("读取 /scout 参数失败")
    values = response.values
    if (len(values) != len(names)
            or any(v.type != ParameterType.PARAMETER_BOOL or type(v.bool_value) is not bool
                   for v in values)
            or [v.bool_value for v in values] != [True, wheels == "mecanum", False]):
        raise RuntimeError(f"/scout 参数与 SCOUT MINI 真机 {wheels} 模式不匹配")


def _scout_endpoint(endpoints, topic):
    if (len(endpoints) != 1 or endpoints[0].node_name != "scout"
            or endpoints[0].node_namespace != "/"):
        raise RuntimeError(f"需要 /scout 是 {topic} 的唯一对端，请检查 ROS 域和话题")
    # A restarted driver can have the same name but different parameters.
    return tuple(endpoints[0].endpoint_gid)


def _status_guard(node, executor):
    from scout_msgs.msg import ScoutStatus

    last = None

    def update(msg):
        nonlocal last
        last = (time.monotonic(), msg)

    node.create_subscription(ScoutStatus, "/scout_status", update, 1)
    deadline = time.monotonic() + 2.0
    while last is None and time.monotonic() < deadline:
        executor.spin_once(timeout_sec=PERIOD)

    def publisher_id():
        return _scout_endpoint(node.get_publishers_info_by_topic("/scout_status"), "/scout_status")

    source = publisher_id()

    def check():
        executor.spin_once(timeout_sec=0.0)
        if not source or publisher_id() != source:
            raise RuntimeError("/scout_status 发布者身份异常")
        if last is None or not 0 <= time.monotonic() - last[0] < STATUS_TIMEOUT:
            raise RuntimeError("未收到近期 /scout_status")
        msg = last[1]
        # The driver stamps publication time, not the underlying CAN sample.
        stamp = msg.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        age_ns = node.get_clock().now().nanoseconds - stamp_ns
        if (not 0 <= stamp.nanosec < 1_000_000_000 or stamp_ns <= 0
                or not 0 <= age_ns < STATUS_TIMEOUT * 1e9):
            raise RuntimeError("/scout_status 时间戳过期或异常")
        if not all(math.isfinite(v) for v in
                   (msg.linear_velocity, msg.angular_velocity, msg.battery_voltage)):
            raise RuntimeError("/scout_status 速度或电压非有限")
        if not can_ready({"vehicle_state": msg.vehicle_state, "control_mode": msg.control_mode,
                          "error_code": msg.error_code}):
            raise RuntimeError(f"底盘未就绪，状态 {msg.vehicle_state}，"
                               f"控制模式 {msg.control_mode}，故障 0x{msg.error_code:04X}")

    check()
    return check


def _execute_ros(cmd: Velocity, seconds: float, wheels: str) -> None:
    try:
        import rclpy
        from geometry_msgs.msg import Twist
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.signals import SignalHandlerOptions
    except ImportError as exc:
        raise RuntimeError("实车发送需要先加载 ROS 2 和 scout_ros2 工作空间") from exc

    # Defer signals to a safe point so a second interrupt cannot cut short braking.
    interrupted = False

    def interrupt(signum, frame):
        nonlocal interrupted
        interrupted = True

    def check_interrupt():
        if interrupted:
            raise KeyboardInterrupt

    with ExitStack() as cleanup:
        if threading.current_thread() is threading.main_thread():
            for sig in (signal.SIGINT, signal.SIGTERM):
                previous = signal.signal(sig, interrupt)
                cleanup.callback(signal.signal, sig, previous)
        elif cmd != STOP:
            raise RuntimeError("实车运动须在主线程执行以处理 SIGINT/SIGTERM")

        context = Context()
        rclpy.init(args=[], context=context, signal_handler_options=SignalHandlerOptions.NO)
        cleanup.callback(context.try_shutdown)
        node = rclpy.create_node("scout_mini_jog", context=context)
        cleanup.callback(node.destroy_node)
        executor = SingleThreadedExecutor(context=context)
        cleanup.callback(executor.shutdown)
        executor.add_node(node)
        pub = node.create_publisher(Twist, TOPIC, 1)

        def check_graph():
            if pub.get_subscription_count() != 1:
                raise RuntimeError("需要 /scout 是 /cmd_vel 的唯一订阅者，请检查 ROS 域和话题")
            if cmd != STOP and node.count_publishers(TOPIC) != 1:
                raise RuntimeError("请先停止其他 /cmd_vel 发布者")
            return _scout_endpoint(node.get_subscriptions_info_by_topic(TOPIC), TOPIC)

        deadline = time.monotonic() + 2.0
        while pub.get_subscription_count() == 0 and time.monotonic() < deadline:
            time.sleep(PERIOD)
            if cmd != STOP:
                check_interrupt()
        target = check_graph()
        if cmd != STOP:
            _check_driver(node, executor, wheels)
            check_interrupt()
            check_status = _status_guard(node, executor)

        def check():
            if not target or check_graph() != target:
                raise RuntimeError("/cmd_vel 订阅者身份异常")
            check_status()
            check_interrupt()

        def send(v: Velocity) -> None:
            msg = Twist()
            msg.linear.x, msg.linear.y, msg.angular.z = v.vx, v.vy, v.wz
            if v != STOP:
                check_interrupt()
            pub.publish(msg)

        _pulse(send, cmd, seconds, check=check)
    check_interrupt()


def main() -> None:
    parser = argparse.ArgumentParser(description="SCOUT MINI 底盘点动，默认只预览", allow_abbrev=False)
    parser.add_argument("action", choices=DIRECTIONS)
    parser.add_argument("--wheels", choices=WHEELS, default="standard")
    parser.add_argument("--speed", type=float, help="平移 m/s，旋转 rad/s，均填正数")
    parser.add_argument("--seconds", type=float, default=0.4)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--execute", action="store_true", help="通过 ROS 2 发送实车指令")
    mode.add_argument("--dry-run-json", action="store_true", help="只输出 JSON 预览")
    args = parser.parse_args()
    dry_run_json = vars(args).pop("dry_run_json")
    try:
        cmd = move(**vars(args))
    except (ValueError, RuntimeError) as exc:
        parser.error(str(exc))
    except KeyboardInterrupt:
        raise SystemExit(130) from None
    if dry_run_json:
        print(json.dumps(build_motion_summary(cmd, args.seconds, args.wheels), allow_nan=False))
        return
    label = "已发布" if args.execute else "仅预览"
    duration = "停车" if cmd == STOP else f"{args.seconds:g} s 后发零速"
    print(f"{label} | {args.wheels} {args.action} | vx={cmd.vx:g} vy={cmd.vy:g} m/s "
          f"wz={cmd.wz:g} rad/s | {duration}")


if __name__ == "__main__":
    main()
