"""The system in sim: world + robot + detector + localiser + behaviour tree (+ safety filter, fake battery).

    ros2 launch trash_bringup sim.launch.py [variant:=hsv-red] [max_rate_hz:=7.5] [world:=cans.sdf] [rviz:=true] [gui:=false]
                                            [behaviour:=false] [fake_cans:=true] [battery_initial:=0.3]

behaviour:=false: perception only, the robot doesn't move. fake_cans:=true: virtual cans instead of detector + localiser,
to test the tree alone. battery_initial: the fake battery's start level (0.3: watch it go home and charge).

Node settings live in each package's config/*.yaml; only the switches are launch arguments.
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def config(package, name):
    return os.path.join(get_package_share_directory(package), "config", name)


def generate_launch_description():
    sim = os.path.join(get_package_share_directory("trash_description"), "launch", "sim.launch.py")
    sim_time = {"use_sim_time": True}
    behaviour_yaml = config("trash_behaviour", "behaviour.yaml")

    def behaviour_node(executable, condition, extra=None):
        params = [behaviour_yaml, sim_time] + ([extra] if extra else [])
        return Node(package="trash_behaviour", executable=executable, output="screen", parameters=params, condition=condition)

    with_behaviour = IfCondition(LaunchConfiguration("behaviour"))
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
            DeclareLaunchArgument("rviz", default_value="false"),
            DeclareLaunchArgument("gui", default_value="true"),
            DeclareLaunchArgument("behaviour", default_value="true", description="behaviour tree + safety filter + fake battery"),
            DeclareLaunchArgument("fake_cans", default_value="false", description="virtual cans instead of detector + localiser"),
            DeclareLaunchArgument("battery_initial", default_value="1.0", description="fake battery start level, 0-1"),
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
                condition=UnlessCondition(LaunchConfiguration("fake_cans")),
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
                condition=UnlessCondition(LaunchConfiguration("fake_cans")),
            ),
            behaviour_node("behaviour", with_behaviour),
            behaviour_node("obstacle_detector", with_behaviour),
            behaviour_node("safety_filter", with_behaviour),
            behaviour_node("fake_battery", with_behaviour, {"initial": LaunchConfiguration("battery_initial")}),  # Gazebo TB3: no battery
            behaviour_node("fake_cans", IfCondition(LaunchConfiguration("fake_cans"))),
        ]
    )
