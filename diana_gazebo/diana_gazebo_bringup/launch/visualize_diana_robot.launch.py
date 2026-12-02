# Copyright (c) 2024 Franka Robotics GmbH
# Copyright (c) 2026 Agile Robots SE (modifications: adapted for Diana robots)
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import os
import xacro

from ament_index_python.packages import get_package_share_directory

from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
)
from launch import LaunchContext, LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def get_robot_description(context: LaunchContext, robot_type, load_gripper, diana_hand):
    robot_type_str = context.perform_substitution(robot_type)
    load_gripper_str = context.perform_substitution(load_gripper)
    diana_hand_str = context.perform_substitution(diana_hand)

    diana_xacro_file = os.path.join(
        get_package_share_directory("diana_description"),
        "robots",
        robot_type_str,
        robot_type_str + ".urdf.xacro",
    )

    robot_description_config = xacro.process_file(
        diana_xacro_file,
        mappings={
            "robot_type": robot_type_str,
            "hand": load_gripper_str,
            "ee_id": diana_hand_str,
            "gazebo": "true",
        },
    )

    robot_description = {"robot_description": robot_description_config.toxml()}

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="both",
        parameters=[
            robot_description,
            {"use_sim_time": True},
        ],
    )

    return [robot_state_publisher]


def generate_launch_description():
    # Configure ROS nodes for launch
    load_gripper_name = "load_gripper"
    diana_hand_name = "diana_hand"
    robot_type_name = "robot_type"
    namespace_name = "namespace"

    load_gripper = LaunchConfiguration(load_gripper_name)
    diana_hand = LaunchConfiguration(diana_hand_name)
    robot_type = LaunchConfiguration(robot_type_name)
    namespace = LaunchConfiguration(namespace_name)

    load_gripper_launch_argument = DeclareLaunchArgument(
        load_gripper_name,
        default_value="false",
        description="true/false for activating the gripper",
    )
    diana_hand_launch_argument = DeclareLaunchArgument(
        diana_hand_name,
        default_value="diana_hand",
        description="Default value: diana_hand",
    )
    robot_type_launch_argument = DeclareLaunchArgument(
        robot_type_name,
        default_value="diana3",
        description="Available values: diana3, diana7, diana7g2",
    )
    namespace_launch_argument = DeclareLaunchArgument(
        namespace_name,
        default_value="",
        description="Namespace for the robot. If not set, the robot will be launched in the root namespace.",
    )

    # Get robot description
    robot_state_publisher = OpaqueFunction(
        function=get_robot_description, args=[robot_type, load_gripper, diana_hand]
    )

    # Gazebo Sim
    os.environ["GZ_SIM_RESOURCE_PATH"] = os.path.dirname(
        get_package_share_directory("diana_description")
    )
    pkg_ros_gz_sim = get_package_share_directory("ros_gz_sim")
    gazebo_empty_world = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, "launch", "gz_sim.launch.py")
        ),
        launch_arguments={
            "gz_args": "empty.sdf -r",
        }.items(),
    )

    # Spawn
    ros_gz_sim = Node(
        package="ros_gz_sim",
        executable="create",
        namespace=namespace,
        arguments=["-topic", "/robot_description"],
        output="screen",
    )

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
        output="screen",
    )

    joint_state_publisher_spawner = Node(
        package="joint_state_publisher",
        executable="joint_state_publisher",
        name="joint_state_publisher",
        namespace=namespace,
        parameters=[{"rate": 30, "use_sim_time": True}],
    )

    # Visualize in RViz
    rviz_file = os.path.join(
        get_package_share_directory("diana_gazebo_bringup"),
        "rviz",
        "diana.visualize.rviz",
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        namespace=namespace,
        arguments=["--display-config", rviz_file, "-f", "world"],
        parameters=[{"use_sim_time": True}],
    )

    return LaunchDescription(
        [
            load_gripper_launch_argument,
            diana_hand_launch_argument,
            robot_type_launch_argument,
            namespace_launch_argument,
            gazebo_empty_world,
            robot_state_publisher,
            rviz,
            ros_gz_sim,
            bridge,
            joint_state_publisher_spawner,
        ]
    )
