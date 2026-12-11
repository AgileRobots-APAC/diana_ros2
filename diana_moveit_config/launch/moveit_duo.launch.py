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

import os

from ament_index_python.packages import get_package_share_directory
from diana_bringup.launch_utils import (
    parse_string_list,
    validate_duo_robot_types,
)
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.actions import OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

import xacro
import yaml


def load_yaml(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    with open(os.path.join(package_path, file_path), encoding="utf-8") as file:
        return yaml.safe_load(file)


def generate_robot_nodes(context, *args, **kwargs):
    for old_arg in ("robot_type", "robot_ip", "robot_ips", "rviz"):
        if old_arg in context.launch_configurations:
            raise RuntimeError(
                f"Unsupported CLI argument '{old_arg}'. "
                "Use robot_config_file and use_rviz. "
                "Set robot_types and robot_ips in the DIANA_DUO YAML section."
            )

    robot_config_file = LaunchConfiguration("robot_config_file").perform(context)
    bringup_share = get_package_share_directory("diana_bringup")
    if not os.path.isabs(robot_config_file) and os.path.sep not in robot_config_file:
        robot_config_file = os.path.join(bringup_share, "config", robot_config_file)
    else:
        robot_config_file = os.path.abspath(robot_config_file)

    config = load_yaml("diana_bringup", robot_config_file)["DIANA_DUO"]
    robot_types = parse_string_list(str(config["robot_types"]))
    arm_prefixes = parse_string_list(str(config["arm_prefixes"]))

    validate_duo_robot_types(robot_types)

    if (
        not isinstance(arm_prefixes, list)
        or len(arm_prefixes) != 2
        or any(not isinstance(prefix, str) or not prefix for prefix in arm_prefixes)
        or arm_prefixes[0] == arm_prefixes[1]
    ):
        raise ValueError("arm_prefixes must contain two distinct non-empty prefixes")

    use_fake_hardware = str(config.get("use_fake_hardware", True)).strip().lower()
    fake_sensor_commands = str(config.get("fake_sensor_commands", False)).strip().lower()
    if use_fake_hardware not in ("true", "false"):
        raise ValueError("DIANA_DUO.use_fake_hardware must be true or false")
    if fake_sensor_commands not in ("true", "false"):
        raise ValueError("DIANA_DUO.fake_sensor_commands must be true or false")

    is_fake = use_fake_hardware == "true"
    hardware_thread_priority = int(config.get("thread_priority", 98))
    joint_state_rate = int(config.get("joint_state_rate", 1000))
    use_rviz = (
        LaunchConfiguration("use_rviz").perform(context)
        or str(config.get("use_rviz", True))
    ).strip().lower()

    namespace = str(config.get("namespace", "")).strip("/")
    namespace_prefix = f"/{namespace}" if namespace else ""
    controller_manager = f"{namespace_prefix}/controller_manager"
    robot_description_topic = f"{namespace_prefix}/robot_description"
    raw_joint_states = f"{namespace_prefix}/diana/joint_states"

    # Expand the hardware URDF and share it with the planning launch.
    urdf_mappings = {
        "robot_types": repr(robot_types),
        "arm_prefixes": repr(arm_prefixes),
        "hand": "false",
        "use_fake_hardware": use_fake_hardware,
        "fake_sensor_commands": fake_sensor_commands,
        "thread_priority": str(hardware_thread_priority),
        "is_async": "false" if is_fake else "true",
    }
    if not is_fake:
        robot_ips = parse_string_list(str(config.get("robot_ips", [])))
        if (
            not isinstance(robot_ips, list)
            or len(robot_ips) != 2
            or any(not isinstance(ip, str) or not ip.strip() for ip in robot_ips)
        ):
            raise ValueError("DIANA_DUO.robot_ips must contain two robot addresses")
        robot_ips = [ip.strip() for ip in robot_ips]
        if robot_ips[0] == robot_ips[1]:
            raise ValueError("DIANA_DUO.robot_ips must contain distinct addresses")
        urdf_mappings["robot_ips"] = repr(robot_ips)

    diana_xacro_file = os.path.join(bringup_share, "urdf", "diana_duo.urdf.xacro")
    robot_description_config = xacro.process_file(
        diana_xacro_file, mappings=urdf_mappings
    ).toxml()
    robot_description = {
        "robot_description": ParameterValue(robot_description_config, value_type=str)
    }

    # Controller manager and trajectory controller parameters.
    # Derive controller names and joints from each arm's own model.
    arm_configs = []

    for prefix, model in zip(arm_prefixes, robot_types):
        source_controller = f"{model}_arm_controller"
        source_joints = [
            f"{model}_joint{index}" for index in range(1, 8)
        ]
        arm_configs.append({
            "controller": f"{prefix}_{source_controller}",
            "model": model,
            "source_controller": source_controller,
            "source_joints": source_joints,
            "joints": [
                f"{prefix}_{joint}" for joint in source_joints
            ],
        })

    controller_joints = {
        arm["controller"]: arm["joints"] for arm in arm_configs
    }
    controller_manager_parameters = {
        "update_rate": 1000,
        "joint_state_broadcaster.type": "joint_state_broadcaster/JointStateBroadcaster",
        **{
            f"{name}.type": "joint_trajectory_controller/JointTrajectoryController"
            for name in controller_joints
        },
    }

    if not is_fake:
        # Each physical arm uses gains from its own model.
        for arm in arm_configs:
            controller_yaml = load_yaml(
                "diana_moveit_config",
                os.path.join(
                    "config",
                    arm["model"],
                    "ros_controllers.yaml",
                ),
            )
            source_controller = arm["source_controller"]
            source_params = controller_yaml["/**"][
                source_controller
            ]["ros__parameters"]

            if source_params["command_interfaces"] != ["effort"]:
                raise ValueError(
                    f"{source_controller} must use the effort interface"
                )

            if source_params["state_interfaces"] != [
                "position", "velocity"
            ]:
                raise ValueError(
                    f"{source_controller} must use position "
                    "and velocity states"
                )

            gains = source_params["gains"]
            if (
                source_params["joints"] != arm["source_joints"]
                or set(gains) != set(arm["source_joints"])
            ):
                raise ValueError(
                    f"{source_controller} must define "
                    "seven matching joints and gains"
                )

            arm["gains"] = gains

        manager_thread_priority = 97
        if not manager_thread_priority < hardware_thread_priority <= 99:
            raise ValueError(
                "For real Duo hardware, thread_priority must be 98 or 99 "
                "because the controller manager uses priority 97"
            )
        controller_manager_parameters[
            "thread_priority"
        ] = manager_thread_priority

    # Publish TF and aggregate joint states.
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        namespace=namespace,
        parameters=[robot_description],
    )
    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        namespace=namespace,
        parameters=[controller_manager_parameters],
        remappings=[("robot_description", robot_description_topic)],
        output="screen",
    )
    joint_state_publisher = Node(
        package="joint_state_publisher",
        executable="joint_state_publisher",
        name="joint_state_publisher",
        namespace=namespace,
        parameters=[{
            "source_list": ["diana/joint_states"],
            "rate": joint_state_rate,
        }],
    )

    # Spawn the joint state broadcaster followed by both trajectory controllers.
    load_controllers = [
        Node(
            package="controller_manager",
            executable="spawner",
            namespace=namespace,
            arguments=[
                "joint_state_broadcaster",
                "--controller-ros-args", f"--ros-args -r joint_states:={raw_joint_states}",
                "--controller-manager", controller_manager,
                "--controller-manager-timeout", "60",
            ],
            output="screen",
        )
    ]

    command_interface = "position" if is_fake else "effort"
    for arm in arm_configs:
        controller = arm["controller"]
        joints = arm["joints"]
        controller_ros_args = [
            "--ros-args",
            "-p", f"joints:=[{','.join(joints)}]",
            "-p", f"command_interfaces:=[{command_interface}]",
            "-p", "state_interfaces:=[position,velocity]",
        ]
        if not is_fake:
            for source_joint, joint in zip(
                arm["source_joints"], joints
            ):
                for gain_name, value in arm["gains"][
                    source_joint
                ].items():
                    controller_ros_args.extend([
                        "-p",
                        f"gains.{joint}.{gain_name}:={float(value)!r}",
                    ])

        load_controllers.append(
            Node(
                package="controller_manager",
                executable="spawner",
                namespace=namespace,
                arguments=[
                    controller,
                    "--controller-manager", "controller_manager",
                    "--controller-manager-timeout", "60",
                    "--controller-ros-args", " ".join(controller_ros_args),
                ],
                output="screen",
            )
        )

    move_group_launch_path = os.path.join(
        get_package_share_directory("diana_moveit_config"),
        "launch",
        "move_group_duo.launch.py",
    )
    move_group_launch = GroupAction([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(move_group_launch_path),
            launch_arguments={
                "robot_config_file": robot_config_file,
                "use_rviz": use_rviz,
                "use_sim_time": "false",
                "rviz_config_file": "moveit_diana_duo.rviz",
                "robot_description_file": "",
                "diana_gazebo_description_xml": "",
                "diana_duo_robot_description_xml": robot_description_config,
            }.items(),
        )
    ])

    return [
        robot_state_publisher,
        move_group_launch,
        ros2_control_node,
        joint_state_publisher,
    ] + load_controllers


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "robot_config_file",
            default_value="diana_duo.config.yaml",
            description="Config filename in diana_bringup/config or an absolute path.",
        ),
        DeclareLaunchArgument(
            "use_rviz",
            default_value="",
            description="Override use_rviz from the Duo config when set.",
        ),
        OpaqueFunction(function=generate_robot_nodes),
    ])