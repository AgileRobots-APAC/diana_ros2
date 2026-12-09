#  Copyright (c) 2024 Franka Robotics GmbH
#  Copyright (c) 2026 Agile Robots SE (modifications: adapted for Diana robots)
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

# This file is an adapted version of
# https://github.com/ros-planning/moveit_resources/blob/ca3f7930c630581b5504f3b22c40b4f82ee6369d/panda_moveit_config/launch/demo.launch.py

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.conditions import IfCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml


def load_yaml(package_name, file_path, robot_type, prefix=None):
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)
    try:
        with open(absolute_file_path, "r") as file:
            yaml_string = file.read()
            if prefix:
                yaml_string = yaml_string.replace(robot_type, prefix + "_" + robot_type)
            return yaml.safe_load(yaml_string)
    except (
        EnvironmentError
    ):  # parent of IOError, OSError *and* Windows Error where available
        return None


def generate_robot_nodes(context, *args, **kwargs):
    robot_type_parameter_name = "robot_type"
    robot_ip_parameter_name = "robot_ip"
    load_gripper_parameter_name = "load_gripper"
    use_fake_hardware_parameter_name = "use_fake_hardware"
    fake_sensor_commands_parameter_name = "fake_sensor_commands"
    namespace_parameter_name = "namespace"
    arm_prefix_parameter_name = "arm_prefix"

    robot_type = LaunchConfiguration(robot_type_parameter_name)
    robot_type_str = LaunchConfiguration(robot_type_parameter_name).perform(context)
    robot_ip = LaunchConfiguration(robot_ip_parameter_name)
    load_gripper = LaunchConfiguration(load_gripper_parameter_name)
    ee_id = LaunchConfiguration("ee_id")
    use_fake_hardware = LaunchConfiguration(use_fake_hardware_parameter_name)
    fake_sensor_commands = LaunchConfiguration(fake_sensor_commands_parameter_name)
    namespace = LaunchConfiguration(namespace_parameter_name)
    arm_prefix = LaunchConfiguration(arm_prefix_parameter_name)
    arm_prefix_str = arm_prefix.perform(context)

    gazebo_description = LaunchConfiguration(
        "diana_gazebo_description_xml", default=""
    ).perform(context)
    robot_description_xml = gazebo_description
    description_file = LaunchConfiguration("robot_description_file").perform(context)
    if description_file and not robot_description_xml:
        with open(description_file, encoding="utf-8") as stream:
            robot_description_xml = stream.read()

    # planning_context
    diana_xacro_file = os.path.join(
        get_package_share_directory("diana_bringup"), "urdf", "diana.urdf.xacro"
    )

    robot_description_command = Command(
        [
            FindExecutable(name="xacro"),
            " ",
            diana_xacro_file,
            " ros2_control:=false",
            " hand:=",
            load_gripper,
            " ee_id:=",
            ee_id,
            " robot_type:=",
            robot_type,
            " arm_prefix:=",
            arm_prefix,
            " robot_ip:=",
            robot_ip,
            " use_fake_hardware:=",
            use_fake_hardware,
            " fake_sensor_commands:=",
            fake_sensor_commands,
        ]
    )

    robot_description = {
        "robot_description": ParameterValue(robot_description_xml or robot_description_command, value_type=str)
    }

    diana_semantic_xacro_file = os.path.join(
        get_package_share_directory("diana_description"),
        "robots",
        robot_type_str,
        robot_type_str + ".srdf.xacro",
    )

    robot_description_semantic_command = Command(
        [
            FindExecutable(name="xacro"),
            " ",
            diana_semantic_xacro_file,
            " hand:=",
            load_gripper,
            " ee_id:=",
            ee_id,
            " arm_prefix:=",
            arm_prefix,
        ]
    )

    # Use ParameterValue here as well if needed
    robot_description_semantic = {
        "robot_description_semantic": ParameterValue(
            robot_description_semantic_command, value_type=str
        )
    }

    kinematics_yaml = load_yaml(
        "diana_moveit_config",
        "config/" + robot_type_str + "/kinematics.yaml",
        robot_type_str,
        arm_prefix_str,
    )

    kinematics_config = {"robot_description_kinematics": kinematics_yaml}

    joint_limits_yaml = load_yaml(
        "diana_moveit_config",
        "config/" + robot_type_str + "/joint_limits.yaml",
        robot_type_str,
        arm_prefix_str,
    )

    joint_limits_config = {"robot_description_planning": joint_limits_yaml}

    # Planning Functionality
    ompl_planning_pipeline_config = {
        "move_group": {
            "planning_plugins": ["ompl_interface/OMPLPlanner"],
            "request_adapters": [
                "default_planning_request_adapters/ResolveConstraintFrames",
                "default_planning_request_adapters/ValidateWorkspaceBounds",
                "default_planning_request_adapters/CheckStartStateBounds",
                "default_planning_request_adapters/CheckStartStateCollision",
            ],
            "response_adapters": [
                "default_planning_response_adapters/AddTimeOptimalParameterization",
                "default_planning_response_adapters/ValidateSolution",
                "default_planning_response_adapters/DisplayMotionPath",
            ],
            "start_state_max_bounds_error": 0.1,
        }
    }

    ompl_planning_yaml = load_yaml(
        "diana_moveit_config",
        "config/" + robot_type_str + "/ompl_planning.yaml",
        robot_type_str,
        arm_prefix_str,
    )
    ompl_planning_pipeline_config["move_group"].update(ompl_planning_yaml)

    # Trajectory Execution Functionality
    moveit_simple_controllers_yaml = load_yaml(
        "diana_moveit_config",
        "config/" + robot_type_str + "/controllers.yaml",
        robot_type_str,
        arm_prefix_str,
    )
    moveit_controllers = {
        "moveit_simple_controller_manager": moveit_simple_controllers_yaml,
        "moveit_controller_manager": "moveit_simple_controller_manager"
        "/MoveItSimpleControllerManager",
    }

    trajectory_execution = {
        "moveit_manage_controllers": True,
        "trajectory_execution.allowed_execution_duration_scaling": 1.2,
        "trajectory_execution.allowed_goal_duration_margin": 0.5,
        "trajectory_execution.allowed_start_tolerance": 0.01,
    }

    planning_scene_monitor_parameters = {
        "publish_planning_scene": True,
        "publish_geometry_updates": True,
        "publish_state_updates": True,
        "publish_transforms_updates": True,
    }

    clock_parameters = {
        "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)
    }

    run_move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        namespace=namespace,
        parameters=[
            robot_description,
            robot_description_semantic,
            kinematics_config,
            joint_limits_config,
            ompl_planning_pipeline_config,
            trajectory_execution,
            moveit_controllers,
            planning_scene_monitor_parameters,
            clock_parameters,
        ],
    )

    rviz_config = os.path.join(
        get_package_share_directory("diana_moveit_config"), "rviz",
        f"moveit_{robot_type_str}.rviz",
    )
    use_rviz = IfCondition(LaunchConfiguration("use_rviz"))
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        namespace=namespace,
        arguments=["-d", rviz_config],
        parameters=[
            robot_description,
            robot_description_semantic,
            kinematics_config,
            ompl_planning_pipeline_config,
            clock_parameters,
        ],
        condition=use_rviz,
        output="screen",
    )

    if not gazebo_description or not use_rviz.evaluate(context):
        return [run_move_group_node, rviz]

    wait_for_scene = Node(
        package="diana_moveit_config",
        executable="wait_for_gazebo_planning_scene.py",
        namespace=namespace,
        arguments=[robot_type_str],
        output="screen",
    )

    def start_rviz_on_ready(event, launch_context):
        if launch_context.is_shutdown:
            return []
        if event.returncode != 0:
            return [LogInfo(msg="Skipping RViz because the Gazebo planning scene is not ready.")]
        return [rviz]

    return [
        run_move_group_node,
        RegisterEventHandler(OnProcessExit(
            target_action=wait_for_scene, on_exit=start_rviz_on_ready
        )),
        wait_for_scene,
    ]


def generate_launch_description():

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "robot_type",
                default_value="diana3",
                choices=["diana3", "diana7", "diana7g2"],
                description="Type of the robot, e.g. diana3, diana7, diana7g2",
            ),
            DeclareLaunchArgument(
                "robot_ip",
                default_value="192.168.10.75",
                description="Hostname or IP address of the robot.",
            ),
            DeclareLaunchArgument(
                "namespace", default_value="", description="Namespace for the robot."
            ),
            DeclareLaunchArgument(
                "load_gripper",
                default_value="false",
                description="Whether to load the gripper or not (true or false)",
            ),
            DeclareLaunchArgument(
                "ee_id",
                default_value="diana_hand",
                description="The end-effector id to use. Available options: none, diana_hand, cobot_pump",
            ),
            DeclareLaunchArgument(
                "use_fake_hardware",
                default_value="false",
                description="Use fake hardware",
            ),
            DeclareLaunchArgument(
                "fake_sensor_commands",
                default_value="false",
                description="Fake sensor commands. Only valid when 'use_fake_hardware' is true",
            ),
            DeclareLaunchArgument(
                "arm_prefix",
                default_value="",
                description="Prefixes for the arms (used to identify each arm)",
            ),
            DeclareLaunchArgument(
                "db", default_value="False", description="Database flag"
            ),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument("use_rviz", default_value="false"),
            DeclareLaunchArgument("robot_description_file", default_value=""),
            OpaqueFunction(function=generate_robot_nodes),
        ]
    )
