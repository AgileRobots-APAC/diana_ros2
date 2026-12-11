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
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from diana_bringup.launch_utils import (
    parse_string_list,
    validate_duo_robot_types,
)
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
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
    robot_config_file = LaunchConfiguration("robot_config_file").perform(context)
    if not os.path.isabs(robot_config_file) and os.path.sep not in robot_config_file:
        robot_config_file = os.path.join("config", robot_config_file)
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

    robot_type_str = robot_types[0]
    namespace = str(config.get("namespace", "")).strip("/")
    duo_type = f"{robot_type_str}_duo"
    use_rviz = IfCondition(LaunchConfiguration("use_rviz"))

    # Robot description and planning context.
    gazebo_description = LaunchConfiguration(
        "diana_gazebo_description_xml"
    ).perform(context)
    description_file = LaunchConfiguration("robot_description_file").perform(context)
    bringup_description = LaunchConfiguration(
        "diana_duo_robot_description_xml"
    ).perform(context)
    robot_description_config = gazebo_description

    if description_file and not robot_description_config:
        with open(description_file, encoding="utf-8") as file:
            robot_description_config = file.read()

    robot_description_config = robot_description_config or bringup_description

    xacro_mappings = {
        "robot_types": repr(robot_types),
        "arm_prefixes": repr(arm_prefixes),
        "hand": "false",
    }
    description_path = os.path.join(
        get_package_share_directory("diana_description"), "robots", duo_type
    )
    if not robot_description_config:
        diana_xacro_file = os.path.join(description_path, f"{duo_type}.urdf.xacro")
        robot_description_config = xacro.process_file(
            diana_xacro_file, mappings=xacro_mappings
        ).toxml()

    robot_description = {
        "robot_description": ParameterValue(robot_description_config, value_type=str)
    }

    diana_semantic_xacro_file = os.path.join(
        description_path, f"{duo_type}.srdf.xacro"
    )
    srdf = ET.fromstring(
        xacro.process_file(diana_semantic_xacro_file, mappings=xacro_mappings).toxml()
    )
    # The SRDF name must match the URDF supplied by bringup or Gazebo.
    srdf.set("name", ET.fromstring(robot_description_config).attrib["name"])
    robot_description_semantic = {
        "robot_description_semantic": ParameterValue(
            ET.tostring(srdf, encoding="unicode"), value_type=str
        )
    }

    # Load planning parameters separately for each arm.
    kinematics = {}
    joint_limits = {"joint_limits": {}}
    planner_configs = {}
    group_planners = {}

    for prefix, model in zip(arm_prefixes, robot_types):
        config_path = os.path.join("config", model)
        arm_group = f"{model}_arm"
        group_name = f"{prefix}_{arm_group}"

        # Kinematics solver configuration.
        kinematics_yaml = load_yaml(
            "diana_moveit_config",
            os.path.join(config_path, "kinematics.yaml"),
        )
        kinematics[group_name] = kinematics_yaml[arm_group]

        # Joint limits.
        limits_yaml = load_yaml(
            "diana_moveit_config",
            os.path.join(config_path, "joint_limits.yaml"),
        )
        joint_limits["joint_limits"].update({
            f"{prefix}_{joint}": limits
            for joint, limits in limits_yaml["joint_limits"].items()
        })

        # These settings apply to the whole planning configuration.
        # Use the smaller default scaling factor if the models differ.
        for key, value in limits_yaml.items():
            if key == "joint_limits":
                continue

            if key in (
                "default_velocity_scaling_factor",
                "default_acceleration_scaling_factor",
            ):
                joint_limits[key] = min(
                    joint_limits.get(key, value), value
                )
            elif key in joint_limits and joint_limits[key] != value:
                raise ValueError(
                    f"Conflicting joint-limit setting: {key}"
                )
            else:
                joint_limits[key] = value

        # OMPL planner configuration.
        ompl_yaml = load_yaml(
            "diana_moveit_config",
            os.path.join(config_path, "ompl_planning.yaml"),
        )

        # Give planner IDs a prefix so settings from different
        # models cannot overwrite each other.
        planner_id_map = {
            name: f"{prefix}_{name}"
            for name in ompl_yaml["planner_configs"]
        }
        planner_configs.update({
            planner_id_map[name]: settings
            for name, settings in ompl_yaml["planner_configs"].items()
        })

        group_config = dict(ompl_yaml[arm_group])
        group_config["planner_configs"] = [
            planner_id_map[name]
            for name in group_config["planner_configs"]
        ]
        if "default_planner_config" in group_config:
            group_config["default_planner_config"] = planner_id_map[
                group_config["default_planner_config"]
            ]

        group_planners[group_name] = group_config

    kinematics_config = {
        "robot_description_kinematics": kinematics
    }
    joint_limits_config = {
        "robot_description_planning": joint_limits
    }

    # Planning functionality.
    ompl_planning_pipeline_config = {
        "planning_pipelines": ["ompl"],
        "default_planning_pipeline": "ompl",
        "ompl": {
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
            "planner_configs": planner_configs,
            **group_planners,
        },
    }

    # Trajectory execution functionality.
    controller_joints = {
        f"{prefix}_{model}_arm_controller": [
            f"{prefix}_{model}_joint{index}"
            for index in range(1, 8)
        ]
        for prefix, model in zip(arm_prefixes, robot_types)
    }
    moveit_controllers = {
        "moveit_controller_manager": (
            "moveit_simple_controller_manager/MoveItSimpleControllerManager"
        ),
        "moveit_simple_controller_manager": {
            "controller_names": list(controller_joints),
            **{
                name: {
                    "type": "FollowJointTrajectory",
                    "action_ns": "follow_joint_trajectory",
                    "joints": joints,
                }
                for name, joints in controller_joints.items()
            },
        },
    }
    trajectory_execution = {
        "allow_trajectory_execution": True,
        "moveit_manage_controllers": False,
    }
    planning_scene_monitor_parameters = {
        "publish_planning_scene": True,
        "publish_geometry_updates": True,
        "publish_state_updates": True,
        "publish_transforms_updates": True,
    }
    clock_parameters = {
        "use_sim_time": ParameterValue(
            LaunchConfiguration("use_sim_time"), value_type=bool
        )
    }
    model_parameters = [
        robot_description,
        robot_description_semantic,
        {**kinematics_config, **joint_limits_config},
        ompl_planning_pipeline_config,
    ]

    run_move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        namespace=namespace,
        output="screen",
        parameters=[
            *model_parameters,
            moveit_controllers,
            {**trajectory_execution, **planning_scene_monitor_parameters},
            clock_parameters,
        ],
    )

    # RViz.
    rviz_config = os.path.join(
        get_package_share_directory("diana_moveit_config"),
        "rviz",
        LaunchConfiguration("rviz_config_file").perform(context),
    )
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        namespace=namespace,
        arguments=["-d", rviz_config],
        parameters=[*model_parameters, clock_parameters],
        condition=use_rviz,
    )

    # Wait for Gazebo joint states and the MoveIt scene before opening RViz.
    use_sim_time = IfCondition(LaunchConfiguration("use_sim_time")).evaluate(context)
    wait_for_gazebo = bool(gazebo_description or (description_file and use_sim_time))
    if not wait_for_gazebo or not use_rviz.evaluate(context):
        return [rviz_node, run_move_group_node]

    wait_for_scene = Node(
        package="diana_moveit_config",
        executable="wait_for_gazebo_duo_planning_scene.py",
        namespace=namespace,
        arguments=[joint for joints in controller_joints.values() for joint in joints],
        output="screen",
    )

    def start_rviz_on_ready(event, launch_context):
        if launch_context.is_shutdown:
            return []
        if event.returncode != 0:
            return [
                LogInfo(msg="Skipping RViz because the Gazebo Duo planning scene is not ready.")
            ]
        return [rviz_node]

    return [
        run_move_group_node,
        RegisterEventHandler(
            OnProcessExit(target_action=wait_for_scene, on_exit=start_rviz_on_ready)
        ),
        wait_for_scene,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "robot_config_file",
            default_value="diana_duo.config.yaml",
            description="Config filename in diana_bringup/config or a filesystem path.",
        ),
        DeclareLaunchArgument(
            "rviz_config_file",
            default_value="moveit_diana_duo.rviz",
            description="RViz configuration filename for Diana Duo.",
        ),
        DeclareLaunchArgument("use_rviz", default_value="false"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("robot_description_file", default_value=""),
        DeclareLaunchArgument("diana_gazebo_description_xml", default_value=""),
        DeclareLaunchArgument("diana_duo_robot_description_xml", default_value=""),
        OpaqueFunction(function=generate_robot_nodes),
    ])