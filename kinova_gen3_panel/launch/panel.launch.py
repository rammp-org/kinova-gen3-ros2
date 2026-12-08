"""The arm control panel: ros2 launch kinova_gen3_panel panel.launch.py [port:=8090] [host:=0.0.0.0]"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("port", default_value="8090"),
            DeclareLaunchArgument("host", default_value="0.0.0.0"),
            Node(
                package="kinova_gen3_panel",
                executable="arm_panel",
                name="arm_panel",
                output="screen",
                parameters=[
                    {
                        "port": LaunchConfiguration("port"),
                        "host": LaunchConfiguration("host"),
                    }
                ],
            ),
        ]
    )
