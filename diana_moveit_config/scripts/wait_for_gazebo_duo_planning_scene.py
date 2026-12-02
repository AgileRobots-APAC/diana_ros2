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

import sys
import time

from moveit_msgs.msg import PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState


def main():
    expected_joints = set(remove_ros_args(sys.argv)[1:])
    if len(expected_joints) != 14:
        print("Expected 14 distinct Diana Duo joint names.", file=sys.stderr)
        return 2

    rclpy.init()
    node = rclpy.create_node("wait_for_gazebo_duo_planning_scene")

    try:
        complete_joint_state = False

        def on_joint_state(message):
            nonlocal complete_joint_state
            joints_with_positions = set(message.name[:len(message.position)])
            if expected_joints.issubset(joints_with_positions):
                complete_joint_state = True

        node.create_subscription(
            JointState, "joint_states", on_joint_state, qos_profile_sensor_data
        )
        scene_client = node.create_client(GetPlanningScene, "get_planning_scene")
        request = GetPlanningScene.Request()
        request.components.components = PlanningSceneComponents.ROBOT_STATE

        deadline = time.monotonic() + 30.0
        pending = None
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)

            if pending is not None and pending.done():
                response = pending.result()
                pending = None
                scene_state = response.scene.robot_state.joint_state
                joints_with_positions = set(scene_state.name[:len(scene_state.position)])
                if expected_joints.issubset(joints_with_positions):
                    node.get_logger().info("Gazebo Duo planning scene is ready.")
                    return 0

            if complete_joint_state and pending is None and scene_client.service_is_ready():
                pending = scene_client.call_async(request)

        node.get_logger().error("Timed out waiting for the Gazebo Duo planning scene.")
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())