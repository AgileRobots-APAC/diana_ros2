# Copyright 2026 Agile Robots SE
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

############################################################################
# Parameters:
# controller_names: Comma-separated list of controller names to spawn (required, no default)
# robot_config_file: Configuration file name or path. If just a filename is
#                   provided (e.g., 'diana.config.yaml'), it will be
#                   looked up in diana_bringup/config/ directory.
#                   (default: diana.config.yaml)
#
# The diana.example_controllers.launch.py launch file provides a flexible and unified interface
# for launching diana_example_controllers for single robot setups
# via the 'controller_names' parameter, such as 'elbow_example_controller'.
# For dual-arm (duo) setups, use diana_duo.launch.py directly.
# Example:
# ros2 launch diana_bringup diana.example_controllers.launch.py controller_names:=elbow_example_controller
#
# This script "includes" diana.launch.py to declare core component nodes,
# including: robot_state_publisher, ros2_control_node, joint_state_publisher,
# joint_state_broadcaster, diana_robot_state_broadcaster (when supported),
# and optional RViz, with support for namespaced and non-namespaced
# environments as defined in diana.config.yaml. RViz is launched if
# 'use_rviz' is set to true in the configuration file.
#
# The default robot_config_file is diana.config.yaml in the
# diana_bringup/config directory. See that file for its own documentation.
#
# This approach improves upon the earlier individual launch scripts, which
# varied in structure and lacked namespace support, offering a more consistent
# and maintainable solution. While some may favor the older scripts for their
# specific use cases, diana.example_controllers.launch.py enhances scalability and ease of use
# for a wide range of Diana Robotics applications.
#
# Ensure the specified controller_names match controllers defined in
# controllers.yaml to avoid runtime errors.
############################################################################

import os
import sys

from ament_index_python.packages import get_package_share_directory
import diana_bringup.launch_utils as launch_utils
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


load_yaml = launch_utils.load_yaml
get_parameter_for_config = launch_utils.get_parameter_for_config
package_share = get_package_share_directory("diana_bringup")

# Iterates over the uncommented lines in file specified by the robot_config_file parameter.
# 'Includes' diana.launch.py for each active (uncommented) Robot.
# That file is well documented.
# The function also checks if the 'use_rviz' parameter is set to true in the YAML file.
# If so, it includes a node for RViz to visualize the robot's state.
# The function returns a list of nodes to be launched.


def generate_robot_nodes(context):
    config_file = LaunchConfiguration("robot_config_file").perform(context)

    # If config_file is just a filename (no path separators), look in diana_bringup/config/
    if not os.path.isabs(config_file) and os.path.sep not in config_file:
        config_file = os.path.join(package_share, "config", config_file)

    controller_names = LaunchConfiguration("controller_names").perform(context)
    controllers_yaml = LaunchConfiguration("controllers_yaml").perform(context)
    robot_ips = LaunchConfiguration("robot_ips").perform(context)
    configs = load_yaml(config_file)
    nodes = []

    for index, (_, config) in enumerate(configs.items()):
        namespace = config.get("namespace", "")

        if robot_ips:
            robot_ip = get_parameter_for_config(
                robot_ips, num_configs=len(configs), config_index=index
            )
        else:
            robot_ip = str(config["robot_ip"])

        # Single robot configuration: use diana.launch.py
        nodes.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare("diana_bringup"),
                            "launch",
                            "diana.launch.py",
                        ]
                    )
                ),
                launch_arguments={
                    "controllers_yaml": controllers_yaml,
                    "robot_type": str(config["robot_type"]),
                    "arm_prefix": str(config["arm_prefix"]),
                    "namespace": str(namespace),
                    "robot_ip": robot_ip,
                    "load_gripper": str(config["load_gripper"]),
                    "use_fake_hardware": str(config["use_fake_hardware"]),
                    "fake_sensor_commands": str(config["fake_sensor_commands"]),
                    "joint_state_rate": str(config["joint_state_rate"]),
                    "load_diana_robot_state_broadcaster": str(
                        config.get("load_diana_robot_state_broadcaster", "true")
                    ),
                }.items(),
            )
        )

        # Determine which controller to use for this config
        controller_name = get_parameter_for_config(
            controller_names, num_configs=len(configs), config_index=index
        )
        if not controller_name:
            print(
                "Error: No controller names provided. Please provide at least one controller name."
            )
            sys.exit(1)

        nodes.append(
            Node(
                package="controller_manager",
                executable="spawner",
                namespace=namespace,
                arguments=[
                    controller_name,
                    "--controller-manager-timeout",
                    "30",
                    "--param-file",
                    controllers_yaml,
                ],
                output="screen",
            )
        )

    if any(
        str(config.get("use_rviz", "false")).lower() == "true"
        for config in configs.values()
    ):
        nodes.append(
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                arguments=[
                    "--display-config",
                    PathJoinSubstitution(
                        [
                            FindPackageShare("diana_bringup"),
                            "rviz",
                            "diana.visualize.rviz",
                        ]
                    ),
                ],
                output="screen",
            )
        )
    return nodes


# The generate_launch_description function is the entry point (like 'main')
# It is called by the ROS 2 launch system when the launch file is executed.
# via: ros2 launch diana_bringup diana.example_controllers.launch.py ARGS...
# This function must return a LaunchDescription object containing nodes to be launched.
# it calls the generate_robot_nodes function to get the list of nodes to be launched.


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "robot_config_file",
                default_value="diana.config.yaml",
                description="Config file name (looked up in diana_bringup/config/) or full path",
            ),
            DeclareLaunchArgument(
                "controllers_yaml",
                default_value=PathJoinSubstitution(
                    [FindPackageShare("diana_bringup"), "config", "controllers.yaml"]
                ),
                description="Override the default controllers.yaml file",
            ),
            DeclareLaunchArgument(
                "controller_names",
                description="Comma-separated list of controller names to spawn (required)",
            ),
            DeclareLaunchArgument(
                "robot_ips",
                default_value="",
                description="Comma-separated list of IP adresses (optional)."
                " If provided, these will override the robot_ip values in the config file.",
            ),
            OpaqueFunction(function=generate_robot_nodes),
        ]
    )
