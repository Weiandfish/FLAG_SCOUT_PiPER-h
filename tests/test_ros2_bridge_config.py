"""Offline contract tests. No ROS, device access, output files or wall-clock sleeps."""

import ast
import json
import math
from pathlib import Path
import re
import runpy
import sys
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

from deploy.ros2_bridge.cmd_vel_watchdog_node import (
    MAX_LINEAR, MAX_YAW, TIMEOUT_S, WatchdogCore, ZERO,
)


DEPLOY = Path(__file__).resolve().parents[1] / "deploy"
BRIDGE = DEPLOY / "ros2_bridge"


def load_parameters():
    text = (BRIDGE / "nav2_scout_omni.yaml").read_text(encoding="utf-8")
    try:
        import yaml
    except ImportError:
        # Restricted to this file's two-space block mappings and JSON values.
        root = {}
        stack = [root]
        for line in text.splitlines():
            line = line.partition("#")[0].rstrip()
            if not line:
                continue
            match = re.fullmatch(r"((?:  )*)([\w.]+):(?: (.+))?", line)
            if not match:
                raise ValueError(line)
            spaces, key, value = match.groups()
            depth = len(spaces) // 2
            if depth >= len(stack) or key in stack[depth]:
                raise ValueError(line)
            del stack[depth + 1:]
            stack[depth][key] = json.loads(value) if value else {}
            if not value:
                stack.append(stack[depth][key])
        return root
    return yaml.safe_load(text)


def transforms(**overrides):
    """Evaluate the actual launch arguments with inert stand-ins for ROS actions."""
    path = BRIDGE / "mobile_manip_tf.launch.py"
    ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
    values = {}

    def declare(name, default_value, **kwargs):
        values[name] = overrides.get(name, default_value)

    modules = {
        "launch": {"LaunchDescription": list},
        "launch.actions": {"DeclareLaunchArgument": declare},
        "launch.substitutions": {"LaunchConfiguration": values.__getitem__},
        "launch_ros.actions": {"Node": dict},
    }
    from types import SimpleNamespace
    with patch.dict(sys.modules, {k: SimpleNamespace(**v) for k, v in modules.items()}):
        actions = runpy.run_path(str(path))["generate_launch_description"]()
    return [a for a in actions if a is not None]


class BridgeConfigTests(unittest.TestCase):
    def test_holonomic_controller_and_smoother(self):
        config = load_parameters()
        ctrl = config["controller_server"]["ros__parameters"]
        smooth = config["velocity_smoother"]["ros__parameters"]
        dwb = ctrl["FollowPath"]
        self.assertEqual(ctrl["odom_topic"], "odom")
        self.assertEqual(smooth["odom_topic"], "odom")
        self.assertEqual(dwb["plugin"], "dwb_core::DWBLocalPlanner")
        self.assertIn("ObstacleFootprint", dwb["critics"])
        self.assertLess(dwb["min_vel_y"], 0)
        self.assertGreater(dwb["max_vel_y"], ctrl["min_y_velocity_threshold"])
        self.assertGreater(dwb["vy_samples"], 1)
        self.assertGreater(dwb["acc_lim_y"], 0)
        for prefix, key in (("max_vel", "max_velocity"), ("acc_lim", "max_accel"),
                            ("decel_lim", "max_decel")):
            self.assertEqual([dwb[f"{prefix}_{axis}"] for axis in ("x", "y", "theta")],
                             smooth[key])
        self.assertEqual(smooth["max_velocity"], [MAX_LINEAR, MAX_LINEAR, MAX_YAW])
        self.assertEqual(dwb["max_speed_xy"], MAX_LINEAR)
        self.assertEqual(smooth["velocity_timeout"], TIMEOUT_S)

    def test_costmaps(self):
        config = load_parameters()
        footprints = []
        for name, frame in (("local_costmap", "odom"), ("global_costmap", "map")):
            params = config[name][name]["ros__parameters"]
            self.assertEqual(params["global_frame"], frame)
            self.assertEqual(params["robot_base_frame"], "base_footprint")
            self.assertIn("obstacle_layer", params["plugins"])
            self.assertIn("inflation_layer", params["plugins"])
            self.assertEqual(params["obstacle_layer"]["scan"]["topic"], "/scan")
            footprints.append(json.loads(params["footprint"]))
        self.assertEqual(footprints[0], footprints[1])

    def test_tf_matches_scene(self):
        scene = (DEPLOY / "robot_studio/web/scene3d.js").read_text(encoding="utf-8")
        match = re.search(r"const mount\s*=\s*group\(vehicle,([^)]+)\)", scene)
        forward, up, right = map(float, match.group(1).split(","))
        self.assertEqual((forward, -right, up), (0.16, 0.0, 0.29))
        nodes = transforms()
        self.assertEqual(len(nodes), 2)
        edges = [
            ("base_link", "piper_mount_link", [forward, -right, up]),
            ("piper_mount_link", "piper_base_link", [0, 0, 0]),
        ]
        for node, (parent, child, xyz) in zip(nodes, edges):
            self.assertEqual(node["package"], "tf2_ros")
            self.assertEqual(node["executable"], "static_transform_publisher")
            args = node["arguments"]
            options = dict(zip(args[::2], args[1::2]))
            self.assertEqual(options["--frame-id"], parent)
            self.assertEqual(options["--child-frame-id"], child)
            self.assertEqual([float(options["--" + k]) for k in ("x", "y", "z")], xyz)
            self.assertEqual([float(options["--" + k]) for k in ("roll", "pitch", "yaw")],
                             [0, 0, 0])

    def test_tf_matches_axle_based_sim_model(self):
        from deploy.sim_models.generate_mobile_manip_models import generate_mjcf

        model = ET.fromstring(generate_mjcf())
        base = model.find("./worldbody/body[@name='base_link']")
        mount = base.find("./body[@name='mount_link']")
        x, y, z = map(float, mount.get("pos").split())
        axle_z = float(base.get("pos").split()[2])
        self.assertEqual((x, y), (0.16, 0.0))
        self.assertAlmostEqual(axle_z + z, 0.29)
        args = transforms(mount_z=str(z))[0]["arguments"]
        self.assertAlmostEqual(float(args[args.index("--z") + 1]), z)


class WatchdogTests(unittest.TestCase):
    def test_deadline_and_recovery(self):
        gate = WatchdogCore()
        cmd = (0.1, 0.0, -0.2)
        self.assertEqual(gate.output(0), ZERO)
        self.assertEqual(gate.update(*cmd, now=1), cmd)
        self.assertEqual(gate.output(1.249999), cmd)
        self.assertEqual(gate.output(1.25), ZERO)
        self.assertEqual(gate.output(1.251), ZERO)
        self.assertEqual(gate.update(*cmd, now=2), cmd)
        self.assertEqual(gate.output(1.99), ZERO)
        self.assertEqual(gate.output(2.01), ZERO)

    def test_smoother_cannot_mask_source_loss(self):
        gate = WatchdogCore("mecanum", require_source=True)
        cmd = (0.0, 0.1, 0.0)
        self.assertEqual(gate.update(*cmd, now=0), ZERO)
        gate.observe_source(*cmd, now=1)
        self.assertEqual(gate.update(*cmd, now=1.24), cmd)
        self.assertEqual(gate.update(*cmd, now=1.25), ZERO)
        gate.observe_source(*cmd, now=1.26)
        self.assertEqual(gate.output(1.27), ZERO)
        self.assertEqual(gate.update(*cmd, now=2.0), ZERO)
        gate.observe_source(*cmd, now=3.0)
        self.assertEqual(gate.update(*cmd, now=3.0), cmd)
        gate.observe_source(*cmd, now=3.2)
        self.assertEqual(gate.output(3.25), ZERO)

    def test_limits(self):
        gate = WatchdogCore("mecanum")
        self.assertEqual(gate.update(-2, 0, 3, now=0), (-0.15, 0, 0.40))
        self.assertEqual(gate.update(0, 2, -3, now=1), (0, 0.15, -0.40))
        x, y, _ = gate.update(3, -4, 0, now=2)
        self.assertAlmostEqual(math.hypot(x, y), 0.15)
        self.assertAlmostEqual(x / y, -0.75)

    def test_reject_entire_invalid_twist(self):
        with self.assertRaises(ValueError):
            WatchdogCore("unknown")
        gate = WatchdogCore()
        for bad in [(0.1, -1e-12, 0.1), (math.nan, 0, 0), (0, 0, math.inf)]:
            gate.update(0.1, 0, 0, now=0)
            self.assertEqual(gate.update(*bad, now=0.1), ZERO)
            self.assertEqual(gate.output(0.11), ZERO)
        self.assertFalse(gate.observe_source(0, 0.01, 0, now=1))
        self.assertEqual(WatchdogCore("mecanum").update(0, math.nan, 0, now=1), ZERO)


if __name__ == "__main__":
    unittest.main()
