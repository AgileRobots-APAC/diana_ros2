# Copyright (c) 2026 Agile Robots SE
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# Adapted from:
# https://github.com/ros-planning/moveit_resources/blob/ca3f7930c630581b5504f3b22c40b4f82ee6369d/panda_moveit_config/launch/demo.launch.py

"""Run same-model Diana Duo MoveIt planning and execution in Gazebo."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from diana_bringup.launch_utils import parse_string_list
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import (
    PythonLaunchDescriptionSource,
)
from launch.substitutions import LaunchConfiguration

import xacro
import yaml


def launch_simulation(context):
    gazebo_share = Path(
        get_package_share_directory("diana_gazebo_bringup")
    )
    moveit_share = Path(
        get_package_share_directory("diana_moveit_config")
    )
    bringup_share = Path(
        get_package_share_directory("diana_bringup")
    )

    # Read the existing Duo configuration.
    config_file = Path(
        LaunchConfiguration("robot_config_file").perform(context)
    )

    if not config_file.is_absolute():
        if len(config_file.parts) == 1:
            config_file = bringup_share / "config" / config_file
        else:
            config_file = config_file.resolve()

    with config_file.open(encoding="utf-8") as stream:
        config = yaml.safe_load(stream)["DIANA_DUO"]

    robot_types = parse_string_list(str(config["robot_types"]))
    arm_prefixes = parse_string_list(str(config["arm_prefixes"]))

    # Match the existing Duo MoveIt support scope.
    supported_types = ("diana3", "diana7", "diana7g2")

    if robot_types not in [
        [model, model] for model in supported_types
    ]:
        raise ValueError(
            "MoveIt + Gazebo Duo requires two identical "
            "supported Diana models."
        )

    # The current Gazebo Duo launch uses fixed left/right prefixes
    # and the root controller manager namespace.
    if arm_prefixes != ["left", "right"]:
        raise ValueError(
            "Gazebo Duo currently requires "
            "arm_prefixes=['left', 'right']."
        )

    namespace = str(config.get("namespace", "")).strip("/")

    if namespace:
        raise ValueError(
            "Gazebo Duo MoveIt currently requires an empty namespace."
        )

    robot_type = robot_types[0]

    # Expand the Gazebo URDF once and share it between all nodes.
    robot_description_xml = xacro.process_file(
        str(gazebo_share / "urdf/diana_duo.gazebo.urdf.xacro"),
        mappings={
            "robot_types": repr(robot_types),
            "arm_prefixes": repr(arm_prefixes),
            "hand": "false",
            "ee_id": "diana_hand",
            "gazebo_effort": "false",
        },
    ).toxml()

    # Gazebo owns the controller manager and both JTCs.
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(
                gazebo_share
                / "launch"
                / "gazebo_diana_duo_example_controller.launch.py"
            )
        ),
        launch_arguments={
            "robot_type": robot_type,
            "left_robot_type": robot_type,
            "right_robot_type": robot_type,
            "load_gripper": "false",
            "with_sensors": "false",
            "namespace": "",
            "gazebo_effort": "false",
            "controller_mode": "trajectory",
            "rviz": "false",
            "gz_args": LaunchConfiguration("gz_args"),
            "diana_gazebo_description_xml": robot_description_xml,
        }.items(),
    )

    # Reuse the existing MoveIt Duo planning configuration.
    move_group = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(moveit_share / "launch/move_group_duo.launch.py")
        ),
        launch_arguments={
            "robot_config_file": str(config_file),
            "use_sim_time": "true",
            "use_rviz": LaunchConfiguration("use_rviz"),
            "rviz_config_file": "moveit_diana_duo_gazebo.rviz",
            "robot_description_file": "",
            "diana_duo_robot_description_xml": "",
            "diana_gazebo_description_xml": robot_description_xml,
        }.items(),
    )

    return [gazebo, move_group]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "robot_config_file",
            default_value="diana_duo.config.yaml",
            description=(
                "Duo configuration filename in diana_bringup/config "
                "or a filesystem path."
            ),
        ),
        DeclareLaunchArgument(
            "use_rviz",
            default_value="true",
            choices=["true", "false"],
        ),
        DeclareLaunchArgument(
            "gz_args",
            default_value="-r",
        ),
        OpaqueFunction(function=launch_simulation),
    ])