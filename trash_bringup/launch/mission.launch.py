"""A sim mission (#10): open floor with walls + N cans at seeded positions, then the whole baseline (sim.launch.py).

    ros2 launch trash_bringup mission.launch.py surface:=36 cans:=10 seed:=0 [variant:=hsv-red] [max_rate_hz:=7.5] [rviz:=true] [gui:=false]
                                                [battery_initial:=0.27]

Same seed = same placement. Distances: config/sim_scoring.yaml.
"""

import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from trash_bringup.mission_world import detector_max_rate, load_config, world_sdf


def mission(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    surface, cans, seed = float(arg("surface")), int(arg("cans")), int(arg("seed"))
    world = os.path.join(tempfile.gettempdir(), f"trash_mission_{surface:g}m2_{cans}cans_seed{seed}.sdf")
    with open(world, "w", encoding="utf-8") as f:
        f.write(world_sdf(surface, cans, seed, load_config()))
    sim = os.path.join(get_package_share_directory("trash_bringup"), "launch", "sim.launch.py")
    # sim.launch.py joins world onto trash_description/worlds/: an absolute path replaces it (os.path.join)
    args = {"world": world, "variant": arg("variant"), "rviz": arg("rviz"), "gui": arg("gui")}
    args["max_rate_hz"] = arg("max_rate_hz")
    args["battery_initial"] = arg("battery_initial")  # fake battery; mission_run leaves it full (a charge = false pickup)
    return [IncludeLaunchDescription(PythonLaunchDescriptionSource(sim), launch_arguments=args.items())]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("surface", default_value="36", description="floor area, m² (EdgeTrash bench/mission.yaml)"),
            DeclareLaunchArgument("cans", default_value="10"),
            DeclareLaunchArgument("seed", default_value="0"),
            DeclareLaunchArgument("variant", default_value="yolov8n-coco-640-fp32-onnx"),
            DeclareLaunchArgument("max_rate_hz", default_value=str(detector_max_rate()), description="detector rate cap, Hz"),
            DeclareLaunchArgument("battery_initial", default_value="1.0", description="fake battery start level, 0-1"),
            DeclareLaunchArgument("rviz", default_value="false"),
            DeclareLaunchArgument("gui", default_value="true"),
            OpaqueFunction(function=mission),
        ]
    )
