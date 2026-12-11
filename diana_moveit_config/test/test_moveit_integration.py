# Copyright (c) 2026 Franka Robotics GmbH
# Copyright (c) 2026 Agile Robots SE (modifications: adapted for Diana robots)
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

"""Exercise MoveIt planning and trajectory execution without real hardware."""

from copy import deepcopy
import math
from pathlib import Path
import tempfile
import time
import unittest
import uuid
import xml.etree.ElementTree as ET

from action_msgs.msg import GoalStatus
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
import launch_testing
import launch_testing.actions
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (
    Constraints,
    JointConstraint,
    MoveItErrorCodes,
    PlanningSceneComponents,
    RobotState,
)
from moveit_msgs.srv import GetPlanningScene, GetStateValidity
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import JointState
import xacro
import yaml

MODELS = ('diana3', 'diana7', 'diana7g2')
CASES = ('arm_fake', 'duo_fake', 'arm_gazebo', 'duo_gazebo')
FOLDED_POSE = [0.0, 1.5, 0.0, 3.05, 0.0, 0.0, 0.0]


def load_group_states(robot_type):
    """Read the arm's named joint states from its installed SRDF."""
    srdf_xacro = Path(get_package_share_directory('diana_description')) / (
        f'robots/{robot_type}/{robot_type}.srdf.xacro'
    )
    srdf = ET.fromstring(
        xacro.process_file(str(srdf_xacro), mappings={'hand': 'false'}).toxml()
    )
    return {
        group_state.get('name'): {
            joint.get('name'): float(joint.get('value'))
            for joint in group_state.findall('joint')
        }
        for group_state in srdf.findall('group_state')
        if group_state.get('group') == f'{robot_type}_arm'
    }

def generate_test_description():
    """Launch an isolated case; never allow real hardware in a test."""
    temporary = tempfile.TemporaryDirectory(prefix='diana_moveit_test_')

    def launch_case(context):
        model = LaunchConfiguration('test_model').perform(context)
        right_model = (
            LaunchConfiguration('test_right_model').perform(context)
            or model
        )
        case = LaunchConfiguration('test_case').perform(context)
        duo = case.startswith('duo')
        gazebo = case.endswith('gazebo')
        arguments = {'use_rviz': 'false'}
        if duo:
            config = Path(temporary.name) / 'duo.yaml'
            config.write_text(yaml.safe_dump({'DIANA_DUO': {
                'robot_types': repr([model, right_model]),
                'arm_prefixes': repr(['left', 'right']),
                'use_fake_hardware': 'true',
                'fake_sensor_commands': 'false',
                'load_gripper': 'false',
                'use_rviz': 'false',
                'namespace': '',
                'thread_priority': 98,
                'joint_state_rate': 1000,
            }}), encoding='utf-8')
            arguments['robot_config_file'] = str(config)
            filename = 'moveit_duo_gazebo.launch.py' if gazebo else 'moveit_duo.launch.py'
        else:
            arguments['robot_type'] = model
            filename = 'moveit_gazebo.launch.py' if gazebo else 'moveit.launch.py'
            if not gazebo:
                arguments.update(robot_ip='dont-care', use_fake_hardware='true',
                                 load_gripper='false')
        actions = []
        if gazebo:
            arguments['gz_args'] = ('-r -s --headless-rendering' if duo else
                                    'empty.sdf -r -s --headless-rendering')
            actions.append(SetEnvironmentVariable('GZ_PARTITION',
                                                  f'diana_test_{uuid.uuid4().hex}'))
        path = Path(get_package_share_directory('diana_moveit_config')) / 'launch' / filename
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)),
                                               launch_arguments=arguments.items()))
        return actions

    return LaunchDescription([
        DeclareLaunchArgument('test_model', default_value='diana3', choices=MODELS),
        DeclareLaunchArgument('test_right_model',default_value='',choices=('', *MODELS),),
        DeclareLaunchArgument('test_case', default_value='arm_fake', choices=CASES),
        OpaqueFunction(function=launch_case),
        launch_testing.actions.ReadyToTest(),
    ]), {'temporary': temporary}


@launch_testing.post_shutdown_test()
class TestCleanup(unittest.TestCase):
    def test_remove_temporary_configuration(self, temporary):
        temporary.cleanup()


class TestMoveItIntegration(unittest.TestCase):
    """Verify complete planning state, controller readiness and real feedback."""

    def setUp(self):
        rclpy.init(args=[])
        self.addCleanup(rclpy.try_shutdown)
        self.node = rclpy.create_node('diana_moveit_integration_test')
        self.addCleanup(self.node.destroy_node)
        self.positions = {}
        self.stamp = None
        self.sequence = 0
        self.node.create_subscription(JointState, '/joint_states', self.on_state,
                                      qos_profile_sensor_data)
        self.controller_states = {}
        self.node.create_subscription(
            ControllerManagerActivity,
            '/controller_manager/activity',
            self.on_controller_activity,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE))
        self.scene = self.node.create_client(GetPlanningScene, '/get_planning_scene')
        self.validity = self.node.create_client(GetStateValidity, '/check_state_validity')

    def on_controller_activity(self, msg):
        self.controller_states = {controller.name: controller.state.label
                                  for controller in msg.controllers}

    def on_state(self, msg):
        if len(msg.name) == len(msg.position):
            self.positions = dict(zip(msg.name, msg.position))
            self.stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
            self.sequence += 1

    def call(self, client, request, timeout=5.0):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout)
        self.assertTrue(future.done(), f'Service timed out: {client.srv_name}')
        self.assertIsNotNone(future.result())
        return future.result()

    def action_client(self, action_type, names):
        clients = [ActionClient(self.node, action_type, name) for name in names]
        for client in clients:
            self.addCleanup(client.destroy)
        deadline = time.monotonic() + 40.0
        while time.monotonic() < deadline:
            for client in clients:
                if client.wait_for_server(timeout_sec=0.3):
                    return client
        self.fail(f'Action server not available: {names}')

    def action_result(self, client, goal, timeout):
        future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=10.0)
        self.assertTrue(future.done(), 'Action goal response timed out')
        handle = future.result()
        self.assertIsNotNone(handle)
        self.assertTrue(handle.accepted, 'Action goal rejected')
        future = handle.get_result_async()
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout)
        if not future.done():
            cancel = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self.node, cancel, timeout_sec=3.0)
            self.fail('Action result timed out')
        response = future.result()
        self.assertIsNotNone(response)
        self.assertEqual(response.result.error_code.val, MoveItErrorCodes.SUCCESS)
        self.assertEqual(response.status, GoalStatus.STATUS_SUCCEEDED)
        return response.result

    def wait_controllers(self, groups, expected_interface):
        deadline = time.monotonic() + 120.0
        required = ['joint_state_broadcaster', *groups]

        # Wait for lifecycle notifications instead of polling services while
        # the controller spawners are loading and activating controllers.
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            if all(self.controller_states.get(name) == 'active' for name in required):
                break
        else:
            self.fail(f'Controllers not active: {self.controller_states}')

        # Only create the service client after all required controllers are active.
        client = self.node.create_client(ListControllers, '/controller_manager/list_controllers')
        self.addCleanup(self.node.destroy_client, client)
        remaining = deadline - time.monotonic()
        self.assertGreater(remaining, 0.0, 'Controller readiness deadline exceeded')
        self.assertTrue(client.wait_for_service(timeout_sec=remaining),
                        'ListControllers service not available')
        remaining = deadline - time.monotonic()
        self.assertGreater(remaining, 0.0, 'Controller readiness deadline exceeded')
        response = self.call(client, ListControllers.Request(), timeout=min(10.0, remaining))
        last = {controller.name: controller for controller in response.controller}
        for name in required:
            self.assertIn(name, last)
            self.assertEqual(last[name].state, 'active', f'Controller not active: {name}')
        for name, joints in groups.items():
            self.assertEqual(last[name].type,
                             'joint_trajectory_controller/JointTrajectoryController')
            self.assertEqual(set(last[name].claimed_interfaces),
                             {f'{joint}/{expected_interface}' for joint in joints})

    def snapshot(self, joints):
        if all(j in self.positions and math.isfinite(self.positions[j]) for j in joints):
            return {j: self.positions[j] for j in joints}
        return None

    def wait_scene(self, joints):
        deadline = time.monotonic() + 60.0
        request = GetPlanningScene.Request()
        request.components.components = PlanningSceneComponents.ROBOT_STATE
        initial_sequence = self.sequence
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            actual = self.snapshot(joints)
            if (actual is None or self.sequence <= initial_sequence or
                    self.stamp in (None, (0, 0)) or not self.scene.service_is_ready()):
                continue
            state = self.call(self.scene, request).scene.robot_state
            reported = dict(zip(state.joint_state.name, state.joint_state.position))
            if all(j in reported and abs(reported[j] - actual[j]) <= 0.01 for j in joints):
                return state, actual
        self.fail('Planning scene did not synchronize with all joint states')

    def target(self, state, current, joints, group):
        """Find a small nonzero valid goal near the current configuration."""
        self.assertTrue(self.validity.wait_for_service(timeout_sec=15.0))
        # J1/J3/J5 have symmetric ranges in all three supported Diana models.
        # Move toward zero, or away from zero when near it.
        for index in (0, 2, 4):
            joint = joints[index]
            sign = -1 if current[joint] > 0.12 else 1
            for direction in (sign, -sign):
                position = current[joint] + direction * 0.12
                if abs(position) > 3.0:
                    continue
                goal = dict(current)
                goal[joint] = position
                request = GetStateValidity.Request()
                request.robot_state = deepcopy(state)
                request.robot_state.joint_state.position = [
                    goal.get(j, v) for j, v in zip(state.joint_state.name,
                                                  state.joint_state.position)]
                request.group_name = ''  # Check the whole robot, not just the active group.
                # Copy only the active arm positions into the returned goal.
                if self.call(self.validity, request).valid:
                    return {j: goal[j] for j in joints}
        self.fail(f'No collision-free nearby goal for {group}')

    def check_state_validity(self, model, robot_state):
        """Query the existing MoveIt state validity service."""
        self.assertTrue(self.validity.wait_for_service(timeout_sec=30.0))
        request = GetStateValidity.Request()
        request.group_name = f'{model}_arm'
        request.robot_state = robot_state
        return self.call(self.validity, request, timeout=10.0)

    @staticmethod
    def contact_pairs(response):
        """Return the link pairs reported in collision."""
        return sorted({
            tuple(sorted((contact.contact_body_1, contact.contact_body_2)))
            for contact in response.contacts
        })

    def check_srdf_self_collision(self, model, state):
        """Apply Humble's three collision checks to the single-arm fake case."""
        with self.subTest(collision_check='start_state'):
            response = self.check_state_validity(model, state)
            self.assertTrue(
                response.valid,
                f'Start state is in collision: {self.contact_pairs(response)}',
            )

        group_states = load_group_states(model)
        self.assertIn('ready', group_states)
        for state_name, positions in group_states.items():
            with self.subTest(srdf_state=state_name):
                robot_state = RobotState(joint_state=JointState(
                    name=list(positions), position=list(positions.values())
                ))
                response = self.check_state_validity(model, robot_state)
                self.assertTrue(
                    response.valid,
                    f'SRDF state "{state_name}" is in self-collision: '
                    f'{self.contact_pairs(response)}',
                )

        with self.subTest(collision_check='folded_pose'):
            joints = [f'{model}_joint{i}' for i in range(1, 8)]
            robot_state = RobotState(joint_state=JointState(
                name=joints, position=FOLDED_POSE
            ))
            response = self.check_state_validity(model, robot_state)
            self.assertFalse(
                response.valid,
                'Folded pose was not reported as self-collision',
            )
            self.assertTrue(
                response.contacts,
                'Folded pose is invalid but no contacts were reported',
            )

    def wait_feedback(self, goal, other):
        deadline = time.monotonic() + 15.0
        initial_sequence = self.sequence
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            actual = self.snapshot([*goal, *other])
            if actual is None or self.sequence <= initial_sequence:
                continue
            if all(abs(actual[j] - goal[j]) <= 0.025 for j in goal):
                for j, position in other.items():
                    self.assertAlmostEqual(actual[j], position, delta=0.025,
                                           msg=f'Inactive arm drifted: {j}')
                return
        self.fail(f'Gazebo did not reach goal: expected {goal}; actual {self.positions}')

    def test_plan_and_optional_execution(self, test_args):
        model = test_args.get('test_model', 'diana3')
        right_model = test_args.get('test_right_model', '') or model
        case = test_args.get('test_case', 'arm_fake')
        duo = case.startswith('duo')
        gazebo = case.endswith('gazebo')

        arms = (
            (('left_', model), ('right_', right_model))
            if duo else
            (('', model),)
        )
        groups = {
            f'{prefix}{arm_model}_arm': [
                f'{prefix}{arm_model}_joint{i}'
                for i in range(1, 8)
            ]
            for prefix, arm_model in arms
        }
        all_joints = [j for joints in groups.values() for j in joints]
        self.wait_controllers({f'{group}_controller': joints
                               for group, joints in groups.items()}, 'position')
        planner = self.action_client(MoveGroup, ('/move_action', '/move_group'))
        executor = self.action_client(ExecuteTrajectory, ('/execute_trajectory',)) if gazebo else None
        for group, joints in groups.items():
            with self.subTest(group=group):
                state, actual = self.wait_scene(all_joints)
                if case == 'arm_fake':
                    self.check_srdf_self_collision(model, state)
                other = {j: actual[j] for j in all_joints if j not in joints}
                target = self.target(state, actual, joints, group)
                self.assertGreater(max(abs(target[j] - actual[j]) for j in joints), 0.08)
                goal = MoveGroup.Goal()
                goal.request.group_name = group
                goal.request.start_state.is_diff = True
                goal.request.num_planning_attempts = 5
                goal.request.allowed_planning_time = 5.0
                goal.request.max_velocity_scaling_factor = 0.2
                goal.request.max_acceleration_scaling_factor = 0.2
                goal.request.goal_constraints = [Constraints(joint_constraints=[
                    JointConstraint(joint_name=j, position=target[j], tolerance_above=0.001,
                                    tolerance_below=0.001, weight=1.0) for j in joints])]
                goal.planning_options.plan_only = True
                result = self.action_result(planner, goal, 30.0)
                trajectory = result.planned_trajectory.joint_trajectory
                self.assertEqual(set(trajectory.joint_names), set(joints))
                self.assertGreater(len(trajectory.points), 1)
                endpoint = dict(zip(trajectory.joint_names, trajectory.points[-1].positions))
                for j in joints:
                    self.assertAlmostEqual(endpoint[j], target[j], delta=0.01)
                if gazebo:
                    execute = ExecuteTrajectory.Goal()
                    execute.trajectory = result.planned_trajectory
                    self.action_result(executor, execute, 60.0)
                    self.wait_feedback(target, other)
                    _, final = self.wait_scene(all_joints)
                    for j in joints:
                        self.assertAlmostEqual(final[j], target[j], delta=0.025)
                    for j, position in other.items():
                        self.assertAlmostEqual(final[j], position, delta=0.025)
