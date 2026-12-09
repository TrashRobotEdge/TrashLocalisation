"""The whole baseline in sim: world + robot + detector + localiser + approach.

    ros2 launch trash_bringup sim.launch.py [variant:=hsv-red] [max_rate_hz:=7.5] [world:=cans.sdf] [rviz:=true] [gui:=false]
    [surface_x:=6] [surface_y:=6] [pickup_s:=10]   (what the robot sweeps and waits; mission.launch.py sets them)

Node settings live in each package's config/*.yaml; only the switches are launch arguments.
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def config(package, name):
    return os.path.join(get_package_share_directory(package), "config", name)


def generate_launch_description():
    sim = os.path.join(get_package_share_directory("trash_description"), "launch", "sim.launch.py")
    sim_time = {"use_sim_time": True}
    with open(config("trash_behaviour", "approach.yaml"), encoding="utf-8") as f:
        sweep = yaml.safe_load(f)["trash_behaviour"]["ros__parameters"]
    with open(config("trash_detector", "detector.yaml"), encoding="utf-8") as f:  # its value is the default: one place to change it
        max_rate_hz = yaml.safe_load(f)["trash_detector"]["ros__parameters"]["max_rate_hz"]

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "variant",
                default_value="yolov8n-coco-640-fp32-onnx",
                description="edgetrash model variant (EdgeTrash models/manifest.yaml), e.g. hsv-red",
            ),
            DeclareLaunchArgument("max_rate_hz", default_value=str(max_rate_hz), description="detector rate cap, 0 = every image"),
            DeclareLaunchArgument("world", default_value="cans.sdf"),
            DeclareLaunchArgument("surface_x", default_value=str(sweep["surface_x"]), description="m, floor size the robot sweeps"),
            DeclareLaunchArgument("surface_y", default_value=str(sweep["surface_y"])),
            DeclareLaunchArgument("pickup_s", default_value=str(sweep["pickup_s"]), description="s stopped at a can"),
            DeclareLaunchArgument("rviz", default_value="false"),
            DeclareLaunchArgument("gui", default_value="true"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(sim),
                launch_arguments={
                    "world": LaunchConfiguration("world"),
                    "rviz": LaunchConfiguration("rviz"),
                    "gui": LaunchConfiguration("gui"),
                }.items(),
            ),
            Node(
                package="trash_detector",
                executable="detector",
                output="screen",
                parameters=[
                    config("trash_detector", "detector.yaml"),
                    {"variant": LaunchConfiguration("variant"), "max_rate_hz": LaunchConfiguration("max_rate_hz")},
                    sim_time,
                ],
            ),
            Node(
                package="trash_localizer",
                executable="localizer",
                output="screen",
                parameters=[config("trash_localizer", "localizer.yaml"), sim_time],
            ),
            Node(
                package="trash_behaviour",
                executable="approach",
                output="screen",
                parameters=[
                    config("trash_behaviour", "approach.yaml"),
                    {name: ParameterValue(LaunchConfiguration(name), value_type=float) for name in ("surface_x", "surface_y", "pickup_s")},
                    sim_time,
                ],
            ),
        ]
    )
