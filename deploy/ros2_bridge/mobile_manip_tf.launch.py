"""Fixed SCOUT MINI to PiPER transforms, in metres and radians."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def static_tf(parent, child, x, y, z):
    return Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name=f"static_{child}",
        arguments=[
            "--x", x, "--y", y, "--z", z,
            "--roll", "0", "--pitch", "0", "--yaw", "0",
            "--frame-id", parent, "--child-frame-id", child,
        ],
    )


def generate_launch_description():
    # scene3d.js uses (forward, up, right). ROS uses (forward, left, up).
    return LaunchDescription([
        DeclareLaunchArgument(
            "mount_z", default_value="0.29",
            description="Height above base_link in metres (0.185 for sim_models axle origin)",
        ),
        static_tf("base_link", "piper_mount_link", "0.16", "0", LaunchConfiguration("mount_z")),
        static_tf("piper_mount_link", "piper_base_link", "0", "0", "0"),
    ])
