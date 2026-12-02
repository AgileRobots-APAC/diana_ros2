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

"""Run single-arm MoveIt planning and execution against Gazebo."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
import xacro


def launch_simulation(context):
    robot_type = LaunchConfiguration("robot_type").perform(context)
    gazebo_share = Path(get_package_share_directory("diana_gazebo_bringup"))
    moveit_share = Path(get_package_share_directory("diana_moveit_config"))

    # Expand once so Gazebo, robot_state_publisher, MoveIt and RViz use the same URDF.
    robot_description_xml = xacro.process_file(
        str(gazebo_share / "urdf/diana.gazebo.urdf.xacro"),
        mappings={
            "robot_type": robot_type,
            "hand": "false",
            "ee_id": "diana_hand",
            "gazebo_effort": "false",
        },
    ).toxml()
    shared_arguments = {
        "robot_type": robot_type,
        "load_gripper": "false",
        "namespace": "",
        "diana_gazebo_description_xml": robot_description_xml,
    }

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(gazebo_share / "launch/gazebo_diana_arm_example_controller.launch.py")
        ),
        launch_arguments={
            **shared_arguments,
            "controller": f"{robot_type}_arm_controller",
            "gazebo_effort": "false",
            "rviz": "false",
            "gz_args": LaunchConfiguration("gz_args"),
        }.items(),
    )
    move_group = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(moveit_share / "launch/move_group.launch.py")),
        launch_arguments={
            **shared_arguments,
            "arm_prefix": "",
            "use_sim_time": "true",
            "use_rviz": LaunchConfiguration("use_rviz"),
        }.items(),
    )
    return [gazebo, move_group]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "robot_type", default_value="diana3", choices=["diana3", "diana7", "diana7g2"]
        ),
        DeclareLaunchArgument("use_rviz", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("gz_args", default_value="-r empty.sdf"),
        OpaqueFunction(function=launch_simulation),
    ])
