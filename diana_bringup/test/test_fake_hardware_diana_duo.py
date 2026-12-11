#  Copyright (c) 2026 Franka Robotics GmbH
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

"""Fake-hardware integration test for Diana Duo (dual-arm) configuration."""

import unittest

from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
import rclpy
import yaml

from diana_bringup.testing.fake_hardware_test_base import (
    collect_unexpected_error_lines,
    CONTROLLER_STATE_TIMEOUT,
    DEFAULT_SHUTDOWN_IGNORE_PATTERNS,
    FakeHardwareTestBase,
)

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution

from launch_ros.substitutions import FindPackageShare

import launch_testing
import launch_testing.actions


CONTROLLER_NAME = 'diana_duo_joint_impedance_example_controller'
DUO_TEST_MODELS = ('diana3', 'diana7', 'diana7g2')



class TestFakeHardwareDianaDuo(FakeHardwareTestBase):
    """Verify Diana Duo stack activates with fake hardware."""

    NODE_NAME = 'fake_hardware_diana_duo_test'

    @classmethod
    def setUpClass(cls):
        """Do not pass launch-testing arguments to the ROS context."""
        rclpy.init(args=[])

    def test_duo_controller_activates(self, test_args):
        """Verify dual-arm controller activates and both arms publish."""
        self.wait_for_stack_ready()
        self.assertTrue(
            self.controller_client.wait_for_controller_state(
                CONTROLLER_NAME, ['active'],
                timeout_sec=CONTROLLER_STATE_TIMEOUT,
            ),
            f'{CONTROLLER_NAME} did not reach active state',
        )

        joint_state = self.wait_for_joint_states(min_joints=14)
        left_type = test_args.get('test_robot_type', 'diana3')
        right_type = (
            test_args.get('test_right_robot_type', '') or left_type
        )
        expected_joint_names = {
            f'{arm_prefix}_{robot_type}_joint{joint_index}'
            for arm_prefix, robot_type in (
                ('left', left_type),
                ('right', right_type),
            )
            for joint_index in range(1, 8)
        }
        self.assertTrue(
            expected_joint_names.issubset(set(joint_state.name))
        )


@launch_testing.post_shutdown_test()
class TestFakeHardwareDianaDuoShutdown(unittest.TestCase):
    """Verify the Diana Duo launch exits without unexpected errors."""

    def test_has_no_error(self, proc_output):
        """Check no unexpected [ERROR] messages appear across the full run."""
        error_lines = collect_unexpected_error_lines(
            proc_output, DEFAULT_SHUTDOWN_IGNORE_PATTERNS
        )
        self.assertEqual(
            error_lines, [],
            f'Found unexpected [ERROR] log messages: {error_lines}',
        )

def generate_test_description():
    """Create the Diana Duo fake-hardware launch for integration tests."""
    def launch_case(context):
        left_type = LaunchConfiguration('test_robot_type').perform(context)
        right_type = (LaunchConfiguration('test_right_robot_type').perform(context) or left_type)
        config_path = (Path(get_package_share_directory('diana_bringup')) /
                       'test' / 'config' / 'test_fake_hardware_diana_duo.config.yaml')
        with config_path.open(encoding='utf-8') as stream:
            configs = yaml.safe_load(stream)
        configs['DIANA_DUO']['robot_types'] = repr([left_type, right_type])
        with tempfile.NamedTemporaryFile(mode='w', prefix='diana_duo_fake_test_',
                                         suffix='.yaml', delete=False) as stream:
            yaml.safe_dump(configs, stream)
        temporary_path = Path(stream.name)
        return [
            RegisterEventHandler(OnShutdown(
                on_shutdown=lambda *_: temporary_path.unlink(missing_ok=True))),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([
                        FindPackageShare('diana_bringup'), 'launch', 'diana_duo.launch.py',
                    ])),
                launch_arguments={
                    'robot_config_file': str(temporary_path),
                    'controller_name': CONTROLLER_NAME,
                }.items(),
            ),
        ]

    return (
        LaunchDescription([
            DeclareLaunchArgument(
                'test_robot_type',
                default_value='diana3',
                choices=DUO_TEST_MODELS,
            ),
            DeclareLaunchArgument(
                'test_right_robot_type',
                default_value='',
                choices=('', *DUO_TEST_MODELS),
            ),
            OpaqueFunction(function=launch_case),
            launch_testing.actions.ReadyToTest(),
        ]),
        {},
    )
