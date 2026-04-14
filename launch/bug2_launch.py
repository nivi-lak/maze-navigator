"""
bug2_launch.py
==============
ROS2 launch file for the Bug2 maze-solving controller.

Usage:
    ros2 launch <your_package> bug2_launch.py
    ros2 launch <your_package> bug2_launch.py goal_x:=3.0 goal_y:=2.0
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    # ── Declare overridable arguments ────────────────────────────────────
    goal_x_arg = DeclareLaunchArgument(
        "goal_x",
        default_value="5.0",
        description="Goal x-coordinate (metres)",
    )
    goal_y_arg = DeclareLaunchArgument(
        "goal_y",
        default_value="0.0",
        description="Goal y-coordinate (metres)",
    )

    # ── Bug2 controller node ─────────────────────────────────────────────
    bug2_node = Node(
        package="bug2_maze_solver",          # ← change to your package name
        executable="bug2_controller",
        name="bug2_controller",
        output="screen",
        emulate_tty=True,                    # coloured logger output
        parameters=[
            {
                "goal_x": LaunchConfiguration("goal_x"),
                "goal_y": LaunchConfiguration("goal_y"),
            }
        ],
        remappings=[
            # Uncomment if your topics use different names:
            # ("/scan",    "/your/scan_topic"),
            # ("/odom",    "/your/odom_topic"),
            # ("/cmd_vel", "/your/cmd_vel_topic"),
        ],
    )

    return LaunchDescription(
        [
            goal_x_arg,
            goal_y_arg,
            LogInfo(msg="Launching Bug2 controller…"),
            bug2_node,
        ]
    )
