"""ROS 2 launch file: starts mapper_node and mission_node.

Automatically shuts down all nodes cleanly when mission_node finishes or errors.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory("fpv_course_project")
    default_cfg = os.path.join(pkg_share, "config", "variant18.yaml")

    mapper_node = Node(
        package="fpv_course_project",
        executable="mapper_node",
        name="mapper_node",
        output="screen",
        parameters=[{"config_file": LaunchConfiguration("config_file")}],
    )

    mission_node = Node(
        package="fpv_course_project",
        executable="mission_node",
        name="mission_node",
        output="screen",
        parameters=[
            {
                "config_file": LaunchConfiguration("config_file"),
                "scenario_name": LaunchConfiguration("scenario_name"),
                "algorithm": LaunchConfiguration("algorithm"),
                "smoothing_mode": LaunchConfiguration("smoothing_mode"),
                "obstacle_reaction": LaunchConfiguration("obstacle_reaction"),
                "safety_margin_m": ParameterValue(
                    LaunchConfiguration("safety_margin_m"), value_type=float
                ),
                "max_speed_mps": ParameterValue(
                    LaunchConfiguration("max_speed_mps"), value_type=float
                ),
                "auto_spawn_dynamic_obstacle": ParameterValue(
                    LaunchConfiguration("auto_spawn_dynamic_obstacle"), value_type=bool
                ),
                "results_dir": LaunchConfiguration("results_dir"),
            }
        ],
    )

    shutdown_on_mission_exit = RegisterEventHandler(
        OnProcessExit(
            target_action=mission_node,
            on_exit=[EmitEvent(event=Shutdown(reason="Mission finished"))],
        )
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("config_file", default_value=default_cfg),
            DeclareLaunchArgument("scenario_name", default_value=""),
            DeclareLaunchArgument("algorithm", default_value=""),
            DeclareLaunchArgument("smoothing_mode", default_value=""),
            DeclareLaunchArgument("obstacle_reaction", default_value=""),
            DeclareLaunchArgument("safety_margin_m", default_value="-1.0"),
            DeclareLaunchArgument("max_speed_mps", default_value="-1.0"),
            DeclareLaunchArgument("auto_spawn_dynamic_obstacle", default_value="false"),
            DeclareLaunchArgument("results_dir", default_value="results"),
            mapper_node,
            mission_node,
            shutdown_on_mission_exit,
        ]
    )
