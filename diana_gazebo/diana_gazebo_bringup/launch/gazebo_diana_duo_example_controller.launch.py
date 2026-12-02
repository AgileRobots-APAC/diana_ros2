# Copyright (c) 2026 Franka Robotics GmbH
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

from functools import partial
import os
import xacro
import xml.dom.minidom
from pathlib import Path
import yaml

from ament_index_python.packages import get_package_share_directory

from launch import LaunchContext, LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, 
    IncludeLaunchDescription, 
    ExecuteProcess, 
    OpaqueFunction, 
    RegisterEventHandler
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

def get_robot_types(context):
    default_type = LaunchConfiguration('robot_type').perform(context)
    robot_types = [
        LaunchConfiguration(arg).perform(context) or default_type
        for arg in ('left_robot_type', 'right_robot_type')
    ]
    supported = {'diana3', 'diana7', 'diana7g2'}
    if any(robot_type not in supported for robot_type in robot_types):
        raise RuntimeError(f'Unsupported Diana Duo robot types: {robot_types}')

    ### Temporarily require identical arm types for Diana Duo. ###
    if robot_types[0] != robot_types[1]:
        raise RuntimeError(
            'Diana Duo currently requires two arms of the same robot type. '
            f'Got: {robot_types}. Mixed arm types are not supported '
            'until libfranka supports dynamic robot type selection.'
        )
    ###############################################################

    return robot_types

### Temporarily require identical arm types for Diana Duo. ###
def validate_duo_robot_types(context):
    get_robot_types(context)
    return []
###############################################################

def validate_root_namespace(context: LaunchContext):
    """Reject namespaces that are not supported by the Duo Gazebo interfaces."""
    namespace = LaunchConfiguration('namespace').perform(context)
    inherited_namespace = LaunchConfiguration('ros_namespace', default='').perform(context)
    if namespace not in ('', '/') or inherited_namespace not in ('', '/'):
        raise ValueError(
            'Diana Duo Gazebo requires the root ROS namespace (namespace:=/ or empty).'
        )
    return []


def get_robot_description(context: LaunchContext, load_gripper, diana_hand, with_sensors):
    robot_description_xml = LaunchConfiguration("diana_gazebo_description_xml", default="").perform(context)

    if not robot_description_xml:
        robot_types = get_robot_types(context)
        load_gripper_str = context.perform_substitution(load_gripper)
        diana_hand_str = context.perform_substitution(diana_hand)
        with_sensors_val = context.perform_substitution(with_sensors).lower()
        gazebo_effort_str = LaunchConfiguration(
            "gazebo_effort"
        ).perform(context)

        if with_sensors_val == "true":
            diana_xacro_file = os.path.join(
                get_package_share_directory("diana_gazebo_bringup"),
                "urdf",
                "diana_duo_with_sensors.gazebo.urdf.xacro",
            )
            load_gripper_str = "false"
        else:
            diana_xacro_file = os.path.join(
                get_package_share_directory("diana_gazebo_bringup"),
                "urdf",
                "diana_duo.gazebo.urdf.xacro",
            )

        robot_description_config = xacro.process_file(
            diana_xacro_file,
            mappings={
                "robot_types": repr(robot_types),
                "hand": load_gripper_str,
                "ee_id": diana_hand_str,
                "gazebo_effort": gazebo_effort_str,
            },
        )

        if not isinstance(
            robot_description_config, xml.dom.minidom.Document
        ):
            raise RuntimeError(
                f"The given xacro file {diana_xacro_file} "
                "is not a valid xml format."
            )

        robot_description_xml = robot_description_config.toxml()

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="both",
        parameters=[
            {"robot_description": robot_description_xml},
            {"use_sim_time": True},
        ],
    )

    return [robot_state_publisher]

def load_gazebo_impedance_gains(robot_type):
    config_file = (
        Path(get_package_share_directory("diana_gazebo_bringup"))
        / "config"
        / f"{robot_type}_gazebo_controllers.yaml"
    )
    with config_file.open(encoding="utf-8") as stream:
        config = yaml.safe_load(stream)

    params = config["/**"]["joint_impedance_example_controller"]["ros__parameters"]
    k_gains = [float(value) for value in params["k_gains"]]
    d_gains = [float(value) for value in params["d_gains"]]

    if len(k_gains) != 7 or len(d_gains) != 7:
        raise ValueError(f"{config_file}: expected 7 values in k_gains and d_gains")

    return k_gains, d_gains

def get_collision_stub(context: LaunchContext):
    # Simulation-only compatibility stub for the Duo impedance example.
    # This does not perform collision detection and must not be used on real hardware.

    constant_false_collision_publisher = ExecuteProcess(
        cmd=[
            'ros2', 'topic', 'pub',
            '-r', '10',
            '--qos-reliability', 'best_effort',
            '/collision_detected',
            'std_msgs/msg/Bool',
            'data: false',
        ],
        name='gazebo_collision_detected_stub',
        output='log',
    )

    return [constant_false_collision_publisher]


def set_gz_sim_resource_path(context, with_sensors):
    with_sensors_val = context.perform_substitution(with_sensors).lower()
    resource_paths = [
        os.path.dirname(get_package_share_directory('diana_description')),
    ]
    if with_sensors_val == 'true':
        resource_paths.extend([
            os.path.dirname(
                get_package_share_directory('franka_vision_and_manipulation_kit')),
            os.path.dirname(get_package_share_directory('robotiq_description')),
            os.path.dirname(get_package_share_directory('zed_description')),
            os.path.dirname(get_package_share_directory('realsense2_description')),
        ])

    resource_paths.extend(
        os.environ.get('GZ_SIM_RESOURCE_PATH', '').split(os.pathsep))
    os.environ['GZ_SIM_RESOURCE_PATH'] = os.pathsep.join(
        dict.fromkeys(path for path in resource_paths if path))
    return []


def get_gz_world(context: LaunchContext, with_sensors, world, gz_args):
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    with_sensors_val = context.perform_substitution(with_sensors).lower()
    world_val = context.perform_substitution(world).strip()
    gz_args_val = context.perform_substitution(gz_args)

    if world_val:
        world_path = os.path.join(
            get_package_share_directory('diana_gazebo_bringup'),
            'worlds', world_val)
    elif with_sensors_val == 'true':
        world_path = os.path.join(
            get_package_share_directory('diana_gazebo_bringup'),
            'worlds', 'robot_with_sensors.sdf')
    else:
        world_path = 'empty.sdf'

    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': f'{world_path} {gz_args_val}'}.items(),
    )]


def get_bridge(context, with_sensors):
    with_sensors_val = context.perform_substitution(with_sensors).lower()

    bridge_args = ['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']
    remappings = []

    if with_sensors_val == 'true':
        bridge_args.extend([
            # Vision and Manipulation Kit Cameras (D405 + ZED)
            '/left_wrist_camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            '/left_wrist_camera/image_raw/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            '/right_wrist_camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            '/right_wrist_camera/image_raw/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            # Head Camera (ZED)
            '/head_camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            '/head_camera/image_raw/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        ])

    return [Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=bridge_args,
        remappings=remappings,
        output='screen'
    )]

def spawn_duo_impedance_controller(context):
    left_type, right_type = get_robot_types(context)
    left_k, left_d = load_gazebo_impedance_gains(left_type)
    right_k, right_d = load_gazebo_impedance_gains(right_type)

    robot_types = f'[{left_type},{right_type}]'
    k_gains = '[' + ','.join(map(str, left_k + right_k)) + ']'
    d_gains = '[' + ','.join(map(str, left_d + right_d)) + ']'

    return [Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'diana_duo_joint_impedance_example_controller',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '120',
            '--service-call-timeout', '60',
            '--controller-ros-args',
            (
                f'--ros-args -p robot_types:={robot_types} '
                f'-p k_gains:={k_gains} -p d_gains:={d_gains}'
            ),
        ],
        output='screen',
    )]

def spawn_duo_trajectory_controllers(context):
    left_type, right_type = get_robot_types(context)

    if left_type != right_type:
        raise ValueError(
            "Diana Duo trajectory mode currently requires "
            "two identical robot models."
        )

    gazebo_effort = LaunchConfiguration(
        "gazebo_effort"
    ).perform(context).lower()

    if gazebo_effort != "false":
        raise ValueError(
            "Duo trajectory mode requires gazebo_effort:=false."
        )

    controllers_file = os.path.join(
        get_package_share_directory("diana_gazebo_bringup"),
        "config",
        "duo_trajectory_controllers.yaml",
    )

    return [
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                f"left_{left_type}_arm_controller",
                f"right_{right_type}_arm_controller",
                "--controller-manager",
                "/controller_manager",
                "--controller-manager-timeout",
                "120",
                "--service-call-timeout",
                "60",
                "--param-file",
                controllers_file,
            ],
            output="screen",
        )
    ]

def spawn_duo_controller(context):
    controller_mode = LaunchConfiguration(
        "controller_mode"
    ).perform(context)

    if controller_mode == "impedance":
        return spawn_duo_impedance_controller(context)

    if controller_mode == "trajectory":
        return spawn_duo_trajectory_controllers(context)

    raise ValueError(
        f"Unsupported Duo controller mode: {controller_mode}"
    )

def spawn_broadcaster_after_robot(event, context, broadcaster):
    if context.is_shutdown:
        return []

    if event.returncode != 0:
        raise RuntimeError(
            f"Failed to spawn the Diana Duo in Gazebo (exit code {event.returncode})."
        )

    return [broadcaster]


def spawn_duo_controller_after_broadcaster(event, context):
    if context.is_shutdown:
        return []

    if event.returncode != 0:
        raise RuntimeError(
            "Failed to start the Duo joint state broadcaster."
        )

    return spawn_duo_controller(context)

def generate_launch_description():
    robot_type_name = 'robot_type'
    load_gripper_name = 'load_gripper'
    diana_hand_name = 'diana_hand'
    namespace_name = 'namespace'
    with_sensors_name = 'with_sensors'
    world_name = 'world'
    rviz_name = 'rviz'
    gz_args_name = 'gz_args'

    load_gripper = LaunchConfiguration(load_gripper_name)
    diana_hand = LaunchConfiguration(diana_hand_name)
    namespace = LaunchConfiguration(namespace_name)
    with_sensors = LaunchConfiguration(with_sensors_name)
    world = LaunchConfiguration(world_name)
    rviz = LaunchConfiguration(rviz_name)
    gz_args = LaunchConfiguration(gz_args_name)

    robot_type_launch_argument = DeclareLaunchArgument(
        robot_type_name,
        default_value="diana7",
        description="Available values: diana3, diana7, diana7g2",
    )
    load_gripper_launch_argument = DeclareLaunchArgument(
        load_gripper_name,
        default_value='false',
        description='true/false for activating the gripper')
    diana_hand_launch_argument = DeclareLaunchArgument(
        diana_hand_name,
        default_value='diana_hand',
        description='Default value: diana_hand')
    namespace_launch_argument = DeclareLaunchArgument(
        namespace_name,
        default_value='',
        description='Root ROS namespace only (empty or /).')
    with_sensors_launch_argument = DeclareLaunchArgument(
        with_sensors_name,
        default_value='false',
        description='If true, use sensor-enhanced description with Vision and Manipulation Kit sensors (2x D405 wrist cameras)')
    world_launch_argument = DeclareLaunchArgument(
        world_name,
        default_value='',
        description='SDF world filename inside diana_gazebo_bringup/worlds/ to load. '
                    'Overrides the default world selection. '
                    'Example: sensor_demo_world.sdf')
    gz_args_launch_argument = DeclareLaunchArgument(
        gz_args_name,
        default_value='-r',
        description='Extra args to be forwared to gazebo')
    rviz_launch_argument = DeclareLaunchArgument(
        rviz_name,
        default_value='true',
        description='true/false for visualizing the robot in rviz')
    gazebo_effort_launch_argument = DeclareLaunchArgument(
        "gazebo_effort",
        default_value="true",
        description="true/false for activating effort in command interface",
    )

    controller_mode_launch_argument = DeclareLaunchArgument(
        "controller_mode",
        default_value="impedance",
        choices=["impedance", "trajectory"],
        description="Duo controller mode.",
    )
    gazebo_description_launch_argument = DeclareLaunchArgument(
        "diana_gazebo_description_xml",
        default_value="",
        description="Optional shared Gazebo robot description.",
    )

    robot_state_publisher = OpaqueFunction(
        function=get_robot_description,
        args=[load_gripper, diana_hand, with_sensors])

    collision_stub = OpaqueFunction(function=get_collision_stub)

    set_gz_sim_resource_path_action = OpaqueFunction(
        function=set_gz_sim_resource_path, args=[with_sensors])
    gazebo_world = OpaqueFunction(function=get_gz_world, args=[
                                  with_sensors, world, gz_args])
    bridge = OpaqueFunction(function=get_bridge, args=[with_sensors])

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        namespace=namespace,
        arguments=['-topic', '/robot_description',
                   '-x', '0', '-y', '0', '-z', '0.05'],
        output='screen',
    )

    rviz_file = os.path.join(get_package_share_directory('diana_gazebo_bringup'), 'rviz',
                             'diana_duo.visualize.rviz')
    rviz_node = Node(package='rviz2',
                     executable='rviz2',
                     parameters=[{"use_sim_time": True}],
                     name='rviz2',
                     namespace=namespace,
                     arguments=['--display-config', rviz_file, '-f', 'world'],
                     condition=IfCondition(rviz))

    joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
                   '--controller-manager-timeout', '120',
                   '--service-call-timeout', '60'],
        parameters=[PathJoinSubstitution([
            FindPackageShare('diana_gazebo_bringup'),
            'config',
            'controllers.yaml'
        ])],
        output='screen',
    )

    return LaunchDescription([
        robot_type_launch_argument,
        DeclareLaunchArgument(
            'left_robot_type', default_value='',
            description='Left arm model. Defaults to robot_type.',
        ),
        DeclareLaunchArgument(
            'right_robot_type', default_value='',
            description='Right arm model. Defaults to robot_type.',
        ),
        load_gripper_launch_argument,
        diana_hand_launch_argument,
        namespace_launch_argument,
        with_sensors_launch_argument,
        world_launch_argument,
        gz_args_launch_argument,
        rviz_launch_argument,
        gazebo_effort_launch_argument,
        controller_mode_launch_argument,
        gazebo_description_launch_argument,
        OpaqueFunction(function=validate_root_namespace),

        ### Temporarily require identical arm types for Diana Duo. ###
        OpaqueFunction(function=validate_duo_robot_types),
        ###############################################################

        set_gz_sim_resource_path_action,
        gazebo_world,
        robot_state_publisher,
        collision_stub,
        rviz_node,
        bridge,
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=joint_state_broadcaster,
                on_exit=spawn_duo_controller_after_broadcaster,
            )
        ),
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=spawn,
                on_exit=partial(
                    spawn_broadcaster_after_robot, broadcaster=joint_state_broadcaster
                ),
            )
        ),
        spawn,
    ])
