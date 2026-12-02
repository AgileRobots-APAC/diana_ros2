#  Copyright (c) 2026 Agile Robot SE
#
#  Licensed under the Apache License, Version 2.0 (the "License");
#  you may not use this file except in compliance with the License.
#  You may obtain a copy of the License at
#
#      http://www.apache.org/licenses/LICENSE-2.0
#
#  Unless required by applicable law or agreed to in writing, software
#  distributed under the License is distributed on an "AS IS" BASIS,
#  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
#  See the License for the specific language governing permissions and
#  limitations under the License.

############################################################################
# Parameters:
# robot_config_file: Configuration file name or path. If just a filename is
#                   provided (e.g., 'diana_duo.config.yaml'), it will be
#                   looked up in diana_bringup/config/ directory.
#                   If provided, robot_ips, robot_types, and arm_prefixes
#                   will be read from this file. (default: 'diana_duo.config.yaml')
# controller_name: Optional motion controller (default: empty).
# controllers_yaml: Optional controller configuration file override.
# use_rviz: Optional override of the RViz setting in the Duo configuration.
# Robot types, IPs, prefixes and hardware settings are read from the YAML file.
#
# The diana_duo.launch.py launch file provides a robust interface for launching
# a Diana dual-arm setup. It generates the robot description from the
# duo URDF xacro file and launches the necessary nodes for controlling both arms.
#
# Usage examples:
# 1. Launch with config file and controller:
#    ros2 launch diana_bringup diana_duo.launch.py \
#      controller_name:=diana_duo_joint_impedance_example_controller
#
# 2. Bring up both robots without a motion controller:
#    ros2 launch diana_bringup diana_duo.launch.py
#
# NOTE: Per-arm DianaRobotStateBroadcaster instances are not automatically spawned.
############################################################################

import os
import sys

from ament_index_python.packages import get_package_share_directory
import diana_bringup.launch_utils as launch_utils
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import xacro

package_share = get_package_share_directory("diana_bringup")

load_yaml = launch_utils.load_yaml
parse_string_list = launch_utils.parse_string_list
validate_duo_arrays_length = launch_utils.validate_duo_arrays_length
validate_arm_prefixes_unique = launch_utils.validate_arm_prefixes_unique
is_duo_config = launch_utils.is_duo_config


def generate_robot_nodes(context):
    robot_config_file = LaunchConfiguration("robot_config_file").perform(context)

    # If config_file is just a filename (no path separators), look in
    # diana_bringup/config/
    if not os.path.isabs(robot_config_file) and os.path.sep not in robot_config_file:
        robot_config_file = os.path.join(package_share, "config", robot_config_file)

    # Load configuration from file
    configs = load_yaml(robot_config_file)
    # Get the first config (assuming single duo config in file)
    config = next(iter(configs.values()))

    # Validate it's a duo config
    if not is_duo_config(config):
        print(
            f"Error: Configuration file {
                robot_config_file
            } does not contain a duo configuration.\n"
            f"Expected keys: robot_types, robot_ips, arm_prefixes\n"
            f"For single robot configurations, use diana.example_controllers.launch.py instead."
        )
        sys.exit(1)

    # Extract parameters from config
    robot_ips_str = str(config["robot_ips"])
    robot_types_str = str(config["robot_types"])
    arm_prefixes_str = str(config["arm_prefixes"])
    use_fake_hardware_str = str(config.get("use_fake_hardware", "false"))
    fake_sensor_commands_str = str(config.get("fake_sensor_commands", "false"))
    load_gripper_str = str(config.get("load_gripper", "false"))
    namespace = str(config.get("namespace", ""))
    joint_state_rate = int(config.get("joint_state_rate", 30))
    use_rviz_override = LaunchConfiguration("use_rviz").perform(context)
    use_rviz = (use_rviz_override or str(config.get("use_rviz", "true"))).strip().lower()
    if use_rviz not in ("true", "false"):
        raise ValueError("use_rviz must be true or false")
    use_rviz = use_rviz == "true"
    thread_priority_str = str(config.get("thread_priority", 98))

    controllers_yaml = LaunchConfiguration("controllers_yaml").perform(context)
    # Parse string list representations into actual Python lists for
    # ros2_control_node
    robot_types_list = parse_string_list(robot_types_str)
    robot_ips_list = parse_string_list(robot_ips_str)
    arm_prefixes_list = parse_string_list(arm_prefixes_str)

    # Validate duo configuration
    validate_duo_arrays_length(robot_types_list, robot_ips_list, arm_prefixes_list)
    validate_arm_prefixes_unique(arm_prefixes_list)

    supported_robot_types = {"diana3", "diana7", "diana7g2"}
    unsupported_types = [
        robot_type
        for robot_type in robot_types_list
        if robot_type not in supported_robot_types
    ]
    if unsupported_types:
        raise RuntimeError(
            f"Unsupported Diana robot types: {unsupported_types}"
        )

    ### Temporarily require identical arm types for Diana Duo. ###
    launch_utils.validate_duo_same_robot_type(robot_types_list)
    ###############################################################

    duo_description_type = f"{robot_types_list[0]}_duo"

    # Build URDF path
    urdf_path = PathJoinSubstitution(
        [
            FindPackageShare("diana_bringup"),
            "urdf",
            "diana_duo.urdf.xacro",
        ]
    ).perform(context)

    robot_description = xacro.process_file(
        urdf_path,
        mappings={
            "robot_types": robot_types_str,
            "robot_ips": robot_ips_str,
            "hand": load_gripper_str,
            "use_fake_hardware": use_fake_hardware_str,
            "fake_sensor_commands": fake_sensor_commands_str,
            "is_async": "true",
            "thread_priority": thread_priority_str,
            "arm_prefixes": arm_prefixes_str,
        },
    ).toprettyxml(indent="  ")

    # Build SRDF path
    srdf_path = PathJoinSubstitution(
        [
            FindPackageShare("diana_description"),
            "robots",
            duo_description_type,
            f"{duo_description_type}.srdf.xacro",
        ]
    ).perform(context)

    robot_description_semantic = xacro.process_file(
        srdf_path,
        mappings={
            "robot_types": robot_types_str,
            "arm_prefixes": arm_prefixes_str,
            "hand": load_gripper_str,
        },
    ).toprettyxml(indent="  ")

    joint_state_publisher_sources = ["diana/joint_states"]
    if str(load_gripper_str).lower() == "true":
        joint_state_publisher_sources.append("diana_gripper/joint_states")

    nodes = [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            namespace=namespace,
            output="screen",
            parameters=[{"robot_description": robot_description}],
        ),
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            namespace=namespace,
            parameters=[
                controllers_yaml,
                {"robot_types": robot_types_list},
                {"arm_prefixes": arm_prefixes_list},
            ],
            remappings=[("joint_states", "diana/joint_states")],
            output={
                "stdout": "screen",
                "stderr": "screen",
            },
            on_exit=Shutdown(),
        ),
        Node(
            package="joint_state_publisher",
            executable="joint_state_publisher",
            name="joint_state_publisher",
            namespace=namespace,
            parameters=[
                {
                    "source_list": joint_state_publisher_sources,
                    "rate": joint_state_rate,
                }
            ],
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            namespace=namespace,
            arguments=["joint_state_broadcaster", "--param-file", controllers_yaml],
            output="screen",
        ),
        # Per-arm DianaRobotStateBroadcaster instances are not automatically spawned.
        # TODO: Gripper feature is not implemented yet.
    ]

    # Spawn controller
    controller_name = LaunchConfiguration("controller_name").perform(context).strip()

    if controller_name:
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

    if use_rviz:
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
                            "diana_duo.visualize.rviz",
                        ]
                    ),
                ],
                output="screen",
            )
        )
    nodes.append(
        Node(
            package="diana_selfcollision",
            executable="self_collision_node",
            name="self_collision_node",
            namespace=namespace,
            parameters=[
                {
                    "robot_description_semantic": robot_description_semantic,
                }
            ],
            output="screen",
        )
    )
    return nodes


def generate_launch_description():
    launch_args = [
        DeclareLaunchArgument(
            "robot_config_file",
            default_value=PathJoinSubstitution(
                [FindPackageShare("diana_bringup"), "config", "diana_duo.config.yaml"]
            ),
            description="Config file name (looked up in diana_bringup/config/) or full path. "
            "If provided, robot_ips, robot_types, and arm_prefixes will be read from this file.",
        ),
        DeclareLaunchArgument(
            "controllers_yaml",
            default_value=PathJoinSubstitution(
                [FindPackageShare("diana_bringup"), "config", "controllers.yaml"]
            ),
            description="Override the default controllers.yaml file",
        ),
        DeclareLaunchArgument(
            "controller_name",
            default_value="",
            description="Optional motion controller to spawn. "
            "If empty, only robot bringup and state broadcasting are started.",
        ),
        DeclareLaunchArgument(
            "use_rviz",
            default_value="",
            description="Override use_rviz from the Duo config when set.",
        ),
    ]

    return LaunchDescription(
        launch_args + [OpaqueFunction(function=generate_robot_nodes)]
    )
