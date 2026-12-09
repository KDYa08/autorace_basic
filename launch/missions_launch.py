#!/usr/bin/env python3
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node

# this is the function launch  system will look for
def generate_launch_description():

    # create and return launch description object
    return LaunchDescription(
        [
            ExecuteProcess(
                cmd=["ros2", "run", "autorace_basic", "line_tracing"], output="screen"
            ),
            ExecuteProcess(
                cmd=["ros2", "run", "autorace_basic", "traffic_light"], output="screen"
            ),
            ExecuteProcess(
                cmd=["ros2", "run", "autorace_basic", "intersection"], output="screen"
            ),
            ExecuteProcess(
                cmd=["ros2", "run", "autorace_basic", "construction_sign"], output="screen"
            ),
            ExecuteProcess(
                cmd=["ros2", "run", "autorace_basic", "construction"], output="screen"
            ),
            ExecuteProcess(
                cmd=["ros2", "run", "autorace_basic", "parking_sign"], output="screen"
            ),
            ExecuteProcess(
                cmd=["ros2", "run", "autorace_basic", "parking"], output="screen"
            ),
            ExecuteProcess(
                cmd=["ros2", "run", "autorace_basic", "blockbar"], output="screen"
            ),
            ExecuteProcess(
                cmd=["ros2", "run", "autorace_basic", "tunnel_sign"], output="screen"
            ),
            ExecuteProcess(
                cmd=["ros2", "run", "autorace_basic", "tunnel_nav2"], output="screen"
            )
        ]
    )
