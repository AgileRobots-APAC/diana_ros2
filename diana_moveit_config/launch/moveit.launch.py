#  Copyright (c) 2026 Agile Robots SE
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
import atexit
import tempfile
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    Shutdown,
    OpaqueFunction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

import yaml


def load_yaml(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)

    try:
        with open(absolute_file_path, "r") as file:
            return yaml.safe_load(file)
    except (
        EnvironmentError
    ):  # parent of IOError, OSError *and* WindowsError where available
        return None


def generate_robot_nodes(context, *args, **kwargs):
    robot_type_parameter_name = "robot_type"
    robot_ip_parameter_name = "robot_ip"
    use_fake_hardware_parameter_name = "use_fake_hardware"
    fake_sensor_commands_parameter_name = "fake_sensor_commands"
    namespace_parameter_name = "namespace"
    load_gripper_parameter_name = "load_gripper"
    ee_id_parameter_name = "ee_id"

    robot_type = LaunchConfiguration(robot_type_parameter_name)
    robot_type_str = LaunchConfiguration(robot_type_parameter_name).perform(context)
    robot_ip = LaunchConfiguration(robot_ip_parameter_name)
    use_fake_hardware = LaunchConfiguration(use_fake_hardware_parameter_name)
    fake_sensor_commands = LaunchConfiguration(fake_sensor_commands_parameter_name)
    namespace = LaunchConfiguration(namespace_parameter_name)
    load_gripper = LaunchConfiguration(load_gripper_parameter_name)
    ee_id = LaunchConfiguration(ee_id_parameter_name)

    # Command-line arguments

    # planning_context
    diana_xacro_file = os.path.join(
        get_package_share_directory("diana_bringup"), "urdf", "diana.urdf.xacro"
    )

    robot_description_config = Command(
        [
            FindExecutable(name="xacro"),
            " ",
            diana_xacro_file,
            " hand:=",
            load_gripper,
            " robot_type:=",
            robot_type,
            " robot_ip:=",
            robot_ip,
            " ee_id:=",
            ee_id,
            " use_fake_hardware:=",
            use_fake_hardware,
            " fake_sensor_commands:=",
            fake_sensor_commands,
        ]
    )

    robot_description = {
        "robot_description": ParameterValue(robot_description_config, value_type=str)
    }

    diana_semantic_xacro_file = os.path.join(
        get_package_share_directory("diana_description"),
        "robots",
        robot_type_str,
        f"{robot_type_str}.srdf.xacro",
    )

    robot_description_semantic_config = Command(
        [
            FindExecutable(name="xacro"),
            " ",
            diana_semantic_xacro_file,
            " hand:=",
            load_gripper,
            " ee_id:=",
            ee_id,
        ]
    )

    robot_description_semantic = {
        "robot_description_semantic": ParameterValue(
            robot_description_semantic_config, value_type=str
        )
    }

    kinematics_yaml = load_yaml(
        "diana_moveit_config", "config/" + robot_type_str + "/kinematics.yaml"
    )

    kinematics_config = {"robot_description_kinematics": kinematics_yaml}

    joint_limits_yaml = load_yaml(
        "diana_moveit_config", "config/" + robot_type_str + "/joint_limits.yaml"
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
        "diana_moveit_config", "config/" + robot_type_str + "/ompl_planning.yaml"
    )
    ompl_planning_pipeline_config["move_group"].update(ompl_planning_yaml)

    # Trajectory Execution Functionality
    moveit_simple_controllers_yaml = load_yaml(
        "diana_moveit_config", "config/" + robot_type_str + "/controllers.yaml"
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

    # Start the actual move_group node/action server
    run_move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        namespace=namespace,
        output="screen",
        parameters=[
            robot_description,
            robot_description_semantic,
            kinematics_config,
            joint_limits_config,
            ompl_planning_pipeline_config,
            trajectory_execution,
            moveit_controllers,
            planning_scene_monitor_parameters,
        ],
    )

    # RViz
    rviz_base = os.path.join(
        get_package_share_directory("diana_moveit_config"), "rviz"
    )
    rviz_source_config = os.path.join(
        rviz_base, "moveit_" + robot_type_str + ".rviz"
    )

    # Configure MoveIt displays before RViz creates its MoveGroup clients.
    namespace_str = namespace.perform(context).strip("/")
    move_group_namespace = "/" + namespace_str if namespace_str else ""

    with open(rviz_source_config, encoding="utf-8") as stream:
        rviz_config = yaml.safe_load(stream)

    def configure_move_group_namespace(value):
        if isinstance(value, dict):
            for key, child in value.items():
                if key == "Move Group Namespace":
                    value[key] = move_group_namespace
                else:
                    configure_move_group_namespace(child)
        elif isinstance(value, list):
            for child in value:
                configure_move_group_namespace(child)

    configure_move_group_namespace(rviz_config)

    # Keep the temporary directory until the launch process exits.
    rviz_temp_dir = tempfile.TemporaryDirectory(prefix="diana_moveit_rviz_")
    atexit.register(rviz_temp_dir.cleanup)
    rviz_full_config = os.path.join(rviz_temp_dir.name, "moveit.rviz")

    with open(rviz_full_config, "w", encoding="utf-8") as stream:
        yaml.safe_dump(rviz_config, stream, sort_keys=False)

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        namespace=namespace,
        output="log",
        arguments=["-d", rviz_full_config],
        parameters=[
            robot_description,
            robot_description_semantic,
            ompl_planning_pipeline_config,
            kinematics_config,
        ],
        condition=IfCondition(LaunchConfiguration("use_rviz")),
    )

    # Publish TF
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        namespace=namespace,
        output="both",
        parameters=[robot_description],
    )

    controllers_config_name = (
        "ros_controllers_fake.yaml"
        if use_fake_hardware.perform(context).lower() == "true"
        else "ros_controllers.yaml"
    )
    ros2_controllers_path = os.path.join(
        get_package_share_directory("diana_moveit_config"),
        "config",
        robot_type_str,
        controllers_config_name,
    )
    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        namespace=namespace,
        parameters=[robot_description, ros2_controllers_path],
        remappings=[("joint_states", "diana/joint_states")],
        output={
            "stdout": "screen",
            "stderr": "screen",
        },
        on_exit=Shutdown(),
    )

    joint_state_publisher = Node(
        package="joint_state_publisher",
        executable="joint_state_publisher",
        name="joint_state_publisher",
        namespace=namespace,
        parameters=[
            {
                "source_list": ["diana/joint_states"],
                "rate": 30,
            }
        ],
    )

    diana_robot_state_broadcaster = Node(
        package="controller_manager",
        executable="spawner",
        namespace=namespace,
        arguments=["diana_robot_state_broadcaster"],
        output="screen",
        condition=UnlessCondition(use_fake_hardware),
    )

    load_controllers = []
    for controller in [
        f"{robot_type_str}_arm_controller",
        "joint_state_broadcaster",
    ]:
        load_controllers.append(
            Node(
                package="controller_manager",
                executable="spawner",
                namespace=namespace,
                arguments=[
                    controller,
                    "--controller-manager-timeout",
                    "60",
                    "--controller-manager",
                    "controller_manager",
                ],
                output="screen",
            )
        )

    return [
        rviz_node,
        robot_state_publisher,
        run_move_group_node,
        ros2_control_node,
        joint_state_publisher,
        diana_robot_state_broadcaster,
    ] + load_controllers


def generate_launch_description():

    namespace = LaunchConfiguration("namespace")
    robot_ip = LaunchConfiguration("robot_ip")
    use_fake_hardware = LaunchConfiguration("use_fake_hardware")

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
                "db", default_value="False", description="Database flag"
            ),
            DeclareLaunchArgument(
                "use_rviz", default_value="true", description="Launch RViz"
            ),
        ]
        + [OpaqueFunction(function=generate_robot_nodes)]
    )
