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

"""
MoveIt planning smoke test for one Diana arm on fake hardware.

The arm is selected with the robot_type launch argument, e.g.
  launch_test test_moveit_planning_smoke.py robot_type:=diana7
CMake registers one test per supported arm type.

The goal is the SRDF "ready" pose of the arm, so it is always within that arm's
joint limits. The test checks that the plan actually ends at the goal, because
MoveIt silently clamps a goal outside the joint limits and still reports success.

Self-collision is checked with move_group's /check_state_validity service, which
uses the arm's collision geometry and the SRDF disable_collisions list: the start
state and every SRDF group state must be collision-free, and a pose with the arm
folded back onto its base must be reported as a self-collision.
"""

import os
import time
import unittest
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution

from launch_ros.substitutions import FindPackageShare

import launch_testing.actions

from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    Constraints,
    JointConstraint,
    MotionPlanRequest,
    MoveItErrorCodes,
    PlanningOptions,
    RobotState,
)
from moveit_msgs.srv import GetStateValidity

import rclpy
from rclpy.action import ActionClient

from sensor_msgs.msg import JointState

import xacro


ARM_ROBOT_TYPES = ['diana3', 'diana7', 'diana7g2']
MOVE_GROUP_ACTION_NAMES = ('/move_group', '/move_action')
GOAL_TOLERANCE = 1e-3
# The last trajectory point may differ from the goal by the goal tolerance plus
# a little numerical slack from time parameterization.
FINAL_POINT_TOLERANCE = 2 * GOAL_TOLERANCE
# A request to move_group is repeated when its response does not arrive in time
# (see _plan). Seconds: per attempt, and in total.
RESPONSE_RETRY_PERIOD = 1.0
STATE_VALIDITY_TIMEOUT = 10.0
# Planning itself may take up to allowed_planning_time (5 s) per attempt.
PLAN_RESULT_RETRY_PERIOD = 10.0
PLAN_TIMEOUT = 30.0
# Arm folded back onto its base (joint2 forward, elbow fully bent). Within the joint
# limits of every Diana arm, and link5-7 hit link0/link1 on all of them.
FOLDED_POSE = [0.0, 1.5, 0.0, 3.05, 0.0, 0.0, 0.0]


def load_group_states(robot_type):
    """Return {state_name: {joint_name: position}} of the SRDF group states of an arm."""
    srdf_xacro = os.path.join(
        get_package_share_directory('diana_description'),
        'robots', robot_type, f'{robot_type}.srdf.xacro',
    )
    srdf = ET.fromstring(
        xacro.process_file(srdf_xacro, mappings={'hand': 'false'}).toxml()
    )
    return {
        group_state.get('name'): {
            joint.get('name'): float(joint.get('value'))
            for joint in group_state.findall('joint')
        }
        for group_state in srdf.findall('group_state')
        if group_state.get('group') == f'{robot_type}_arm'
    }


def load_ready_pose(robot_type):
    """Return {joint_name: position} of the SRDF "ready" group state of an arm."""
    group_states = load_group_states(robot_type)
    if 'ready' not in group_states:
        raise AssertionError(
            f'{robot_type}.srdf.xacro has no "ready" state for {robot_type}_arm'
        )
    return group_states['ready']


class TestMoveItPlanningSmoke(unittest.TestCase):
    """Verify MoveIt plans the arm and detects its self-collisions."""

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node('moveit_planning_smoke_test')
        self.move_group_clients = {
            action_name: ActionClient(self.node, MoveGroup, action_name)
            for action_name in MOVE_GROUP_ACTION_NAMES
        }
        self.move_group_client = None
        self.state_validity_client = self.node.create_client(
            GetStateValidity, '/check_state_validity'
        )

    def tearDown(self):
        for client in self.move_group_clients.values():
            client.destroy()
        self.node.destroy_client(self.state_validity_client)
        self.node.destroy_node()

    def test_start_state_is_collision_free(self, arm):
        """The fake-hardware start state of the arm is not in self-collision."""
        robot_type = arm['robot_type']
        self._wait_for_joint_states([f'{robot_type}_joint{index}' for index in range(1, 8)])
        # An empty diff state means "move_group's current state".
        response = self._check_state_validity(robot_type, RobotState(is_diff=True))
        self.assertTrue(
            response.valid,
            f'Start state is in collision: {self._contact_pairs(response)}',
        )

    def test_srdf_group_states_are_collision_free(self, arm):
        """Every SRDF group state of <robot_type>_arm is free of self-collision."""
        robot_type = arm['robot_type']
        group_states = load_group_states(robot_type)
        self.assertIn('ready', group_states)
        for state_name, positions in group_states.items():
            with self.subTest(state=state_name):
                response = self._check_state_validity(
                    robot_type, self._robot_state(positions)
                )
                self.assertTrue(
                    response.valid,
                    f'SRDF state "{state_name}" is in self-collision: '
                    f'{self._contact_pairs(response)}',
                )

    def test_folded_pose_is_self_collision(self, arm):
        """A pose with the arm folded onto its base is detected as self-collision."""
        robot_type = arm['robot_type']
        joint_names = [f'{robot_type}_joint{index}' for index in range(1, 8)]
        response = self._check_state_validity(
            robot_type, self._robot_state(dict(zip(joint_names, FOLDED_POSE)))
        )
        self.assertFalse(
            response.valid,
            'Folded pose was not reported as self-collision; collision checking '
            'from the SRDF and collision geometry is not working',
        )
        self.assertTrue(
            response.contacts, 'Folded pose is invalid but no contacts were reported'
        )

    def test_move_group_plans_to_ready_pose(self, arm):
        """Plan <robot_type>_arm to the ready pose; the trajectory must end there."""
        robot_type = arm['robot_type']
        self.assertIn(robot_type, ARM_ROBOT_TYPES)
        group_name = f'{robot_type}_arm'
        joint_names = [f'{robot_type}_joint{index}' for index in range(1, 8)]

        target = load_ready_pose(robot_type)
        self.assertEqual(sorted(target), sorted(joint_names))

        self.move_group_client = self._wait_for_move_group_action()
        self.assertIsNotNone(
            self.move_group_client,
            'MoveGroup action server did not become available within 30s',
        )
        self._wait_for_joint_states(joint_names)

        motion_plan_request = MotionPlanRequest()
        motion_plan_request.group_name = group_name
        # Plan from move_group's current state rather than an empty start state.
        motion_plan_request.start_state.is_diff = True
        motion_plan_request.num_planning_attempts = 5
        motion_plan_request.allowed_planning_time = 5.0
        motion_plan_request.goal_constraints = [self._build_joint_goal(target)]

        request = MoveGroup.Goal()
        request.request = motion_plan_request
        request.planning_options = PlanningOptions()
        request.planning_options.plan_only = True

        result = self._plan(request)
        self.assertEqual(
            result.error_code.val,
            MoveItErrorCodes.SUCCESS,
            f'Planning failed with MoveIt error code {result.error_code.val}',
        )

        trajectory = result.planned_trajectory.joint_trajectory
        self.assertGreater(len(trajectory.points), 0, 'MoveIt returned an empty trajectory')
        self.assertEqual(sorted(trajectory.joint_names), sorted(joint_names))

        final_positions = dict(zip(trajectory.joint_names, trajectory.points[-1].positions))
        for joint_name, target_position in target.items():
            self.assertAlmostEqual(
                final_positions[joint_name],
                target_position,
                delta=FINAL_POINT_TOLERANCE,
                msg=f'{joint_name} ends at {final_positions[joint_name]:.4f}, '
                    f'goal is {target_position:.4f}',
            )

    # Why requests are repeated in the two methods below: wait_for_service() and
    # wait_for_server() only cover the request direction. move_group drops a response
    # when the response direction of a new client is not matched yet ("failed to send
    # response ... client will not receive response"), and the client then waits forever.

    def _plan(self, goal):
        """Send a plan-only MoveGroup goal and return its result."""
        deadline = time.monotonic() + PLAN_TIMEOUT
        while time.monotonic() < deadline:
            goal_future = self.move_group_client.send_goal_async(goal)
            rclpy.spin_until_future_complete(
                self.node, goal_future, timeout_sec=RESPONSE_RETRY_PERIOD
            )
            if not goal_future.done():
                continue
            goal_handle = goal_future.result()
            self.assertIsNotNone(goal_handle, 'MoveGroup did not return a goal handle')
            self.assertTrue(goal_handle.accepted, 'MoveGroup goal was not accepted')

            result_future = goal_handle.get_result_async()
            rclpy.spin_until_future_complete(
                self.node, result_future, timeout_sec=PLAN_RESULT_RETRY_PERIOD
            )
            if not result_future.done():
                continue
            self.assertIsNotNone(result_future.result(), 'MoveGroup did not return a result')
            return result_future.result().result
        self.fail(f'MoveGroup did not answer the plan request within {PLAN_TIMEOUT}s')

    def _check_state_validity(self, robot_type, robot_state):
        """Ask move_group whether robot_state is valid for <robot_type>_arm."""
        self.assertTrue(
            self.state_validity_client.wait_for_service(timeout_sec=30.0),
            '/check_state_validity service did not become available within 30s',
        )
        request = GetStateValidity.Request()
        request.group_name = f'{robot_type}_arm'
        request.robot_state = robot_state
        deadline = time.monotonic() + STATE_VALIDITY_TIMEOUT
        while time.monotonic() < deadline:
            future = self.state_validity_client.call_async(request)
            rclpy.spin_until_future_complete(
                self.node, future, timeout_sec=RESPONSE_RETRY_PERIOD
            )
            if future.done():
                return future.result()
            self.state_validity_client.remove_pending_request(future)
        self.fail(
            f'/check_state_validity did not answer within {STATE_VALIDITY_TIMEOUT}s'
        )

    @staticmethod
    def _robot_state(positions):
        """Create a RobotState from {joint_name: position}."""
        return RobotState(
            joint_state=JointState(name=list(positions), position=list(positions.values()))
        )

    @staticmethod
    def _contact_pairs(response):
        """Return the sorted, de-duplicated link pairs in a GetStateValidity response."""
        return sorted({
            tuple(sorted((contact.contact_body_1, contact.contact_body_2)))
            for contact in response.contacts
        })

    def _build_joint_goal(self, target):
        """Create joint constraints for the given {joint_name: position} target."""
        goal_constraints = Constraints()
        goal_constraints.joint_constraints = [
            JointConstraint(
                joint_name=joint_name,
                position=position,
                tolerance_above=GOAL_TOLERANCE,
                tolerance_below=GOAL_TOLERANCE,
                weight=1.0,
            )
            for joint_name, position in target.items()
        ]
        return goal_constraints

    def _wait_for_move_group_action(self):
        """Wait for a compatible MoveGroup action server to become available."""
        deadline = time.monotonic() + 30.0
        while time.monotonic() < deadline:
            for action_name in MOVE_GROUP_ACTION_NAMES:
                client = self.move_group_clients[action_name]
                if client.wait_for_server(timeout_sec=0.5):
                    return client
        return None

    def _wait_for_joint_states(self, joint_names, timeout_sec=30.0):
        """Wait until /joint_states reports every arm joint, so MoveIt has a start state."""
        received = []

        def on_joint_state(message):
            if set(joint_names) <= set(message.name):
                received.append(message)

        subscription = self.node.create_subscription(
            JointState, '/joint_states', on_joint_state, 10
        )
        try:
            deadline = time.monotonic() + timeout_sec
            while time.monotonic() < deadline and not received:
                rclpy.spin_once(self.node, timeout_sec=0.1)
        finally:
            self.node.destroy_subscription(subscription)
        self.assertTrue(
            received, f'/joint_states did not report {joint_names} within {timeout_sec}s'
        )


def generate_test_description():
    # Filled in by the OpaqueFunction below before ReadyToTest, then passed to the
    # test methods as the `arm` argument.
    arm = {}

    def record_robot_type(context):
        arm['robot_type'] = LaunchConfiguration('robot_type').perform(context)
        return []

    moveit_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                PathJoinSubstitution(
                    [
                        FindPackageShare('diana_moveit_config'),
                        'launch',
                        'moveit.launch.py',
                    ]
                )
            ]
        ),
        launch_arguments={
            'robot_ip': 'dont-care',
            'use_fake_hardware': 'true',
            'load_gripper': 'false',
            'use_rviz': 'false',
            'robot_type': LaunchConfiguration('robot_type'),
        }.items(),
    )

    return (
        LaunchDescription(
            [
                DeclareLaunchArgument(
                    'robot_type',
                    choices=ARM_ROBOT_TYPES,
                    description='Diana arm type to plan for',
                ),
                OpaqueFunction(function=record_robot_type),
                moveit_launch,
                launch_testing.actions.ReadyToTest(),
            ]
        ),
        {'arm': arm},
    )
