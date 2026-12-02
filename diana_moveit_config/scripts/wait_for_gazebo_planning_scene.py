#!/usr/bin/env python3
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

"""Wait for MoveIt to receive the simulated arm's initial joint state."""

import math
import sys
import time

from moveit_msgs.msg import PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState


def arm_positions(state, joints):
    if len(state.name) != len(state.position):
        return None
    positions = dict(zip(state.name, state.position))
    if all(joint in positions and math.isfinite(positions[joint]) for joint in joints):
        return tuple(positions[joint] for joint in joints)
    return None


def wait_for_planning_scene(node, joints):
    latest = None

    def update_joint_state(state):
        nonlocal latest
        positions = arm_positions(state, joints)
        if positions is not None and (state.header.stamp.sec or state.header.stamp.nanosec):
            latest = positions

    node.create_subscription(
        JointState, "joint_states", update_joint_state, qos_profile_sensor_data
    )
    scene = node.create_client(GetPlanningScene, "get_planning_scene")
    request = GetPlanningScene.Request()
    request.components.components = PlanningSceneComponents.ROBOT_STATE

    deadline = time.monotonic() + 60.0
    pending = None
    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        if latest is None or not scene.service_is_ready():
            continue
        if pending is None:
            pending = scene.call_async(request)
        elif pending.done():
            state = pending.result().scene.robot_state.joint_state
            planned = arm_positions(state, joints)
            if planned is not None and all(
                abs(actual - reported) <= 0.001 for actual, reported in zip(latest, planned)
            ):
                node.get_logger().info("MoveIt planning scene matches Gazebo joint state.")
                return True
            pending = None
    node.get_logger().error(
        "Timed out waiting for matching /joint_states and MoveIt planning-scene state."
    )
    return False


def main():
    robot_type = sys.argv[1]
    joints = [f"{robot_type}_joint{index}" for index in range(1, 8)]
    rclpy.init(args=[sys.argv[0], *sys.argv[2:]])
    node = rclpy.create_node("wait_for_gazebo_planning_scene")
    try:
        return 0 if wait_for_planning_scene(node, joints) else 1
    except (KeyboardInterrupt, ExternalShutdownException):
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
