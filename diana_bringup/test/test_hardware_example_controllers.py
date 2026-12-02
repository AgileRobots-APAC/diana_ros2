# Copyright 2026 Franka Robotics GmbH
# Copyright (c) 2026 Agile Robots SE (modifications: adapted for Diana robots)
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

from pathlib import Path
import tempfile
import unittest

from ament_index_python.packages import get_package_share_directory
import yaml

from launch import (
    actions,
    event_handlers,
    launch_description_sources,
    LaunchDescription,
    substitutions,
)
import launch_ros.substitutions
import launch_testing
import launch_testing.actions
import rclpy


def put_parameter_in_between_parameters(parameter, parameters):
    """Put the parameter in between the list to ensure it runs first."""
    result = []
    for element in parameters:
        result.extend([parameter, element])
    return result


initialize_step = {
    'controller_name': 'move_to_start_example_controller',
    'config_file_name': 'test_0.config.yaml',
}

parameters = [
    {
        'controller_name': 'cartesian_pose_elbow_example_controller',
        'config_file_name': 'test_0.config.yaml',
    },
    {
        'controller_name': 'cartesian_orientation_example_controller',
        'config_file_name': 'test_0.config.yaml',
    },
    {
        'controller_name': 'cartesian_orientation_example_controller',
        'config_file_name': 'test_1.config.yaml',
    },
    {
        'controller_name': 'cartesian_pose_example_controller',
        'config_file_name': 'test_0.config.yaml',
    },
    {
        'controller_name': 'cartesian_pose_example_controller',
        'config_file_name': 'test_1.config.yaml',
    },
    {
        'controller_name': 'cartesian_velocity_example_controller',
        'config_file_name': 'test_0.config.yaml',
    },
    {
        'controller_name': 'elbow_example_controller',
        'config_file_name': 'test_0.config.yaml',
    },
    {
        'controller_name': 'gravity_compensation_example_controller',
        'config_file_name': 'test_0.config.yaml',
    },
    {
        'controller_name': 'gravity_compensation_example_controller',
        'config_file_name': 'test_1.config.yaml',
    },
    {
        'controller_name': 'joint_impedance_example_controller',
        'config_file_name': 'test_0.config.yaml',
    },
    {
        'controller_name': 'joint_impedance_with_ik_example_controller',
        'config_file_name': 'test_0.config.yaml',
    },
    {
        'controller_name': 'joint_impedance_with_ik_example_controller',
        'config_file_name': 'test_1.config.yaml',
    },
    {
        'controller_name': 'joint_position_example_controller',
        'config_file_name': 'test_0.config.yaml',
    },
    {
        'controller_name': 'joint_velocity_example_controller',
        'config_file_name': 'test_0.config.yaml',
    },
    {
        'controller_name': 'model_example_controller',
        'config_file_name': 'test_0.config.yaml',
    },
    {
        'controller_name': 'model_example_controller',
        'config_file_name': 'test_1.config.yaml',
    },
    {
        'controller_name': 'gravity_compensation_example_controller',
        'config_file_name': 'test_use_fake_hardware.config.yaml',
    },
    {
        'controller_name': 'joint_impedance_example_controller',
        'config_file_name': 'test_use_fake_hardware.config.yaml',
    },
    {
        'controller_name': 'joint_position_example_controller',
        'config_file_name': 'test_use_fake_hardware.config.yaml',
    },
    {
        'controller_name': 'move_to_start_example_controller',
        'config_file_name': 'test_use_fake_hardware.config.yaml',
    },
]

full_test_parameters = put_parameter_in_between_parameters(initialize_step, parameters)


def include_example_launch(context, controller_name, config_file_name):
    """Select the requested arm model without editing installed test fixtures."""
    robot_type = substitutions.LaunchConfiguration('robot_type').perform(context)
    config_path = Path(get_package_share_directory('diana_bringup')) / 'test' / 'config' / config_file_name
    with config_path.open(encoding='utf-8') as stream:
        configs = yaml.safe_load(stream)
    for config in configs.values():
        config['robot_type'] = robot_type
    with tempfile.NamedTemporaryFile(mode='w', prefix='diana_hardware_test_',
                                     suffix='.yaml', delete=False) as config_file:
        yaml.safe_dump(configs, config_file)
    temporary_path = Path(config_file.name)
    return [
        actions.RegisterEventHandler(event_handlers.OnShutdown(
            on_shutdown=lambda *_: temporary_path.unlink(missing_ok=True))),
        actions.IncludeLaunchDescription(
            launch_description_sources.PythonLaunchDescriptionSource(
                substitutions.PathJoinSubstitution([
                    launch_ros.substitutions.FindPackageShare('diana_bringup'),
                    'launch', 'diana.example_controllers.launch.py',
                ])),
            launch_arguments={
                'robot_config_file': str(temporary_path),
                'controller_names': controller_name,
                'robot_ips': substitutions.LaunchConfiguration('robot_ip'),
            }.items(),
        ),
    ]


@launch_testing.parametrize('test_parameter', full_test_parameters)
def generate_test_description(test_parameter):
    """Generate the test launch descriptions."""
    robot_ip_parameter_name = 'robot_ip'
    example_launch_description = actions.OpaqueFunction(
        function=include_example_launch,
        args=[test_parameter['controller_name'], test_parameter['config_file_name']],
    )

    test_description = (
        LaunchDescription(
            [
                actions.DeclareLaunchArgument(
                    robot_ip_parameter_name,
                    description='Hostname or IP address of the robot (required).',
                ),
                actions.DeclareLaunchArgument(
                    'robot_type', choices=['diana3', 'diana7', 'diana7g2'],
                    description='Diana model for the real hardware test.',
                ),
                example_launch_description,
                actions.TimerAction(period=3.0, actions=[launch_testing.actions.ReadyToTest()]),
            ],
        ),
        {'example_launch_description': example_launch_description},
    )
    print('Generated test description')
    return test_description


class TestExampleController(unittest.TestCase):
    """Class for testing an Example Controller."""

    @classmethod
    def setUpClass(cls):
        """Initialize the ROS context."""
        rclpy.init(args=[])

    @classmethod
    def tearDownClass(cls):
        """Shutdown the ROS context."""
        rclpy.shutdown()

    def test_has_no_error(self, proc_output):
        """Check if any error messages have been logged."""
        # Collect all output text from all processes
        output_lines = []
        for event in proc_output:
            text = event.text.decode('utf-8', errors='replace') \
                if isinstance(event.text, bytes) else event.text
            output_lines.append(text)

        all_output = '\n'.join(output_lines)

        lines_with_errors = [
            line for line in all_output.split('\n')
            if '[ERROR]' in line
        ]

        assert len(lines_with_errors) == 0, \
            f'Found [ERROR] log messages in launch output: {lines_with_errors}'
