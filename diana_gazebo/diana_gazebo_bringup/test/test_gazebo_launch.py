#  Copyright (c) 2026 Franka Robotics GmbH
#  Copyright (c) 2026 Agile Robots SE (modifications: adapted for Diana robots)
#
#  Licensed under the Apache License, Version 2.0 (the 'License');
#  you may not use this file except in compliance with the License.
#  You may obtain a copy of the License at
#
#      http://www.apache.org/licenses/LICENSE-2.0
#
#  Unless required by applicable law or agreed to in writing, software
#  distributed under the License is distributed on an 'AS IS' BASIS,
#  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
#  See the License for the specific language governing permissions and
#  limitations under the License.

"""Headless single-arm and Duo Gazebo integration tests."""

import math
from pathlib import Path
import time
import unittest
import uuid

from ament_index_python.packages import get_package_share_directory
from controller_manager_msgs.msg import ControllerManagerActivity
from controller_manager_msgs.srv import ListControllers
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
import launch_testing.actions
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import JointState

MODELS = ('diana3', 'diana7', 'diana7g2')


def generate_test_description():
    """Use one isolated launch per CTest case; no global process cleanup."""
    def launch_case(context):
        left = LaunchConfiguration('test_left').perform(context)
        right = LaunchConfiguration('test_right').perform(context)
        mode = LaunchConfiguration('test_mode').perform(context)
        arguments = {'robot_type': left, 'load_gripper': 'false', 'rviz': 'false',
                     'gazebo_effort': 'false' if mode == 'trajectory' else 'true'}
        if right:
            filename = 'gazebo_diana_duo_example_controller.launch.py'
            arguments.update(left_robot_type=left, right_robot_type=right,
                             with_sensors='false', controller_mode=mode,
                             gz_args='-r -s --headless-rendering')
            if mode in ('velocity', 'gravity') or (mode == 'trajectory' and left != right):
                raise ValueError('Unsupported Duo test combination')
        else:
            filename = 'gazebo_diana_arm_example_controller.launch.py'
            if mode == 'trajectory':
                raise ValueError('Single-arm trajectory execution is tested in MoveIt')
            arguments.update(controller=('gravity_compensation_example_controller' if mode == 'gravity'
                                         else f'joint_{mode}_example_controller'),
                             gz_args='empty.sdf -r -s --headless-rendering')
        path = Path(get_package_share_directory('diana_gazebo_bringup')) / 'launch' / filename
        return [IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)),
                                         launch_arguments=arguments.items())]

    return LaunchDescription([
        DeclareLaunchArgument('test_left', default_value='diana3', choices=MODELS),
        DeclareLaunchArgument('test_right', default_value='', choices=('', *MODELS)),
        DeclareLaunchArgument('test_mode', default_value='impedance',
                              choices=('impedance', 'velocity', 'trajectory', 'gravity')),
        SetEnvironmentVariable('GZ_PARTITION', f'diana_test_{uuid.uuid4().hex}'),
        OpaqueFunction(function=launch_case),
        launch_testing.actions.ReadyToTest(),
    ])


class TestGazeboLaunch(unittest.TestCase):
    """Verify active controllers, claimed interfaces and simulated motion."""

    def setUp(self):
        rclpy.init(args=[])
        self.addCleanup(rclpy.try_shutdown)
        self.node = rclpy.create_node('diana_gazebo_integration_test')
        self.addCleanup(self.node.destroy_node)
        self.positions = {}
        self.efforts = {}
        self.stamp = None
        self.node.create_subscription(JointState, '/joint_states', self.on_state,
                                      qos_profile_sensor_data)
        self.controller_states = {}
        self.node.create_subscription(
            ControllerManagerActivity,
            '/controller_manager/activity',
            self.on_controller_activity,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE))

    def on_controller_activity(self, msg):
        self.controller_states = {controller.name: controller.state.label
                                  for controller in msg.controllers}

    def on_state(self, msg):
        if len(msg.name) == len(msg.position):
            self.positions = dict(zip(msg.name, msg.position))
            self.efforts = (dict(zip(msg.name, msg.effort))
                            if len(msg.name) == len(msg.effort) else {})
            self.stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)

    def wait_controllers(self, expected):
        deadline = time.monotonic() + 150.0
        required = ['joint_state_broadcaster', *expected]

        # Avoid polling ListControllers while spawners are activating controllers.
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            if all(self.controller_states.get(name) == 'active' for name in required):
                break
        else:
            self.fail(f'Controllers not active: {self.controller_states}')

        # Query the actual claimed interfaces once all controllers are active.
        client = self.node.create_client(ListControllers, '/controller_manager/list_controllers')
        self.addCleanup(self.node.destroy_client, client)
        remaining = deadline - time.monotonic()
        self.assertGreater(remaining, 0.0, 'Controller readiness deadline exceeded')
        self.assertTrue(client.wait_for_service(timeout_sec=remaining),
                        'ListControllers service not available')
        remaining = deadline - time.monotonic()
        self.assertGreater(remaining, 0.0, 'Controller readiness deadline exceeded')
        future = client.call_async(ListControllers.Request())
        rclpy.spin_until_future_complete(self.node, future,
                                         timeout_sec=min(10.0, remaining))
        self.assertTrue(future.done(), 'ListControllers service timed out')
        response = future.result()
        self.assertIsNotNone(response)
        last = {controller.name: controller for controller in response.controller}
        for name in required:
            self.assertIn(name, last)
            self.assertEqual(last[name].state, 'active', f'Controller not active: {name}')
        for name, interfaces in expected.items():
            self.assertEqual(set(last[name].claimed_interfaces), interfaces)

    def test_gazebo_controller_and_feedback(self, test_args):
        left = test_args.get('test_left', 'diana3')
        right = test_args.get('test_right', '')
        mode = test_args.get('test_mode', 'impedance')
        arms = ([f'left_{left}', f'right_{right}'] if right else [left])
        joints = [[f'{arm}_joint{i}' for i in range(1, 8)] for arm in arms]
        all_joints = [j for group in joints for j in group]
        interface = {'impedance': 'effort', 'velocity': 'velocity',
                     'trajectory': 'position', 'gravity': 'effort'}[mode]
        if mode == 'trajectory':
            expected = {f'{arm}_arm_controller': {f'{j}/{interface}' for j in group}
                        for arm, group in zip(arms, joints)}
        else:
            controller = ('diana_duo_joint_impedance_example_controller' if right else
                          ('gravity_compensation_example_controller' if mode == 'gravity'
                           else f'joint_{mode}_example_controller'))
            expected = {controller: {f'{j}/{interface}' for j in all_joints}}
        self.wait_controllers(expected)
        deadline = time.monotonic() + 25.0
        start = None
        start_stamp = None
        moved = [False] * len(arms)
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            if not all(j in self.positions and math.isfinite(self.positions[j])
                       for j in all_joints) or self.stamp in (None, (0, 0)):
                continue
            if start is None:
                start = dict(self.positions)
                start_stamp = self.stamp
                continue
            if self.stamp <= start_stamp:
                continue
            if mode == 'gravity':
                # Zero added torque: verify fresh finite effort feedback, not movement.
                if all(j in self.efforts and math.isfinite(self.efforts[j]) for j in all_joints):
                    return
                continue
            if mode == 'trajectory':
                # No motion is commanded here. Actual execution is covered by MoveIt.
                return
            for i, group in enumerate(joints):
                if max(abs(self.positions[j] - start[j]) for j in group) > 0.01:
                    moved[i] = True
            if all(moved):
                if mode == 'impedance' and not all(
                        j in self.efforts and math.isfinite(self.efforts[j]) for j in all_joints):
                    continue
                return
        self.fail(f'No fresh joint feedback or insufficient motion: arms={arms}, moved={moved}')
