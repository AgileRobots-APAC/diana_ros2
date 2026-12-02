// Copyright (c) 2023 Franka Robotics GmbH
// Copyright (c) 2026 Agile Robots SE (modifications: adapted for Diana robots)
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "diana_robot_state_test.hpp"

#include <research_interface/robot/error.h>
#include <research_interface/robot/rbk_types.h>

#include <array>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

void DianaRobotStateTest::TearDown() { diana_state_friend.reset(nullptr); }

void DianaRobotStateTest::SetUp()
{
  full_interface_names.reserve(size);
  full_interface_names.emplace_back(robot_name + "/" + diana_state_interface_name);
  diana_state_friend =
    std::make_unique<DianaRobotStateTestFriend>(robot_name + "/" + diana_state_interface_name);

  std::vector<std::string> interface_names = diana_state_friend->get_state_interface_names();

  robot_state.q = joint_angles;
  robot_state.q_d = joint_velocities;
  robot_state.O_T_EE = end_effector_pose;
  robot_state.robot_mode = robot_mode;
  robot_state_box.set(robot_state);

  hardware_interface::StateInterface diana_hw_state{
    robot_name, diana_state_interface_name, reinterpret_cast<double *>(&robot_state_box_ptr)};
  std::vector<hardware_interface::LoanedStateInterface> temp_state_interfaces;

  temp_state_interfaces.reserve(size);

  temp_state_interfaces.emplace_back(diana_hw_state);
  ASSERT_TRUE(diana_state_friend->assign_loaned_state_interfaces(temp_state_interfaces));
  diana_state_friend->initialize_robot_state_msg(diana_robot_state_msg);
  ASSERT_TRUE(diana_state_friend->get_values_as_message(diana_robot_state_msg));
}

TEST_F(DianaRobotStateTest, validate_state_names_and_size)
{
  ASSERT_EQ(diana_state_friend->name_, robot_name + "/" + diana_state_interface_name);

  ASSERT_EQ(diana_state_friend->interface_names_.size(), size);
  ASSERT_EQ(diana_state_friend->state_interfaces_.capacity(), size);

  ASSERT_TRUE(std::equal(
    diana_state_friend->interface_names_.begin(), diana_state_friend->interface_names_.end(),
    full_interface_names.begin(), full_interface_names.end()));
  ASSERT_EQ(diana_state_friend->state_interfaces_.size(), size);
  diana_state_friend->release_interfaces();
  // validate the count of state_interfaces_
  ASSERT_EQ(diana_state_friend->state_interfaces_.size(), 0u);
}

TEST_F(DianaRobotStateTest, robot_state_ptr_uncasted_correctly)
{
  auto robot_state_ptr = diana_state_friend->get_robot_state();
  ASSERT_NE(robot_state_ptr, nullptr);
  ASSERT_EQ(robot_state_ptr->q, robot_state.q);
  diana_state_friend->release_interfaces();
  // validate the count of state_interfaces_
  ASSERT_EQ(diana_state_friend->state_interfaces_.size(), 0u);
}

TEST_F(
  DianaRobotStateTest, givenDianaSemanticStateInitialized_whenMessageReturnedExpectsCorrectValues)
{
  ASSERT_THAT(
    joint_angles, ::testing::ElementsAreArray(diana_robot_state_msg.measured_joint_state.position));
  ASSERT_THAT(
    joint_velocities,
    ::testing::ElementsAreArray(diana_robot_state_msg.desired_joint_state.position));

  ASSERT_EQ(end_effector_pose[12], diana_robot_state_msg.o_t_ee.pose.position.x);
  ASSERT_EQ(end_effector_pose[13], diana_robot_state_msg.o_t_ee.pose.position.y);
  ASSERT_EQ(end_effector_pose[14], diana_robot_state_msg.o_t_ee.pose.position.z);

  ASSERT_EQ(
    diana_msgs::msg::DianaRobotState::ROBOT_MODE_USER_STOPPED, diana_robot_state_msg.robot_mode);
  diana_state_friend->release_interfaces();
  // validate the count of state_interfaces_
  ASSERT_EQ(diana_state_friend->state_interfaces_.size(), 0u);
}

TEST_F(DianaRobotStateTest, a_released_buffer_stops_the_message_from_being_built)
{
  diana_state_friend->release_interfaces();

  ASSERT_FALSE(diana_state_friend->get_values_as_message(diana_robot_state_msg));
}

TEST_F(DianaRobotStateTest, a_null_state_box_fails_assignment)
{
  diana_state_friend->release_interfaces();

  realtime_tools::RealtimeThreadSafeBox<franka::RobotState> * null_box_ptr = nullptr;
  hardware_interface::StateInterface diana_hw_state{
    robot_name, diana_state_interface_name, reinterpret_cast<double *>(&null_box_ptr)};
  std::vector<hardware_interface::LoanedStateInterface> temp_state_interfaces;
  temp_state_interfaces.emplace_back(diana_hw_state);

  ASSERT_FALSE(diana_state_friend->assign_loaned_state_interfaces(temp_state_interfaces));
  ASSERT_EQ(diana_state_friend->state_interfaces_.size(), 0u);
}

TEST_F(DianaRobotStateTest, the_cached_box_keeps_serving_fresh_state)
{
  // The interface is only consulted at assignment, so later writes have to
  // reach the message through the cached box rather than through another
  // lookup.
  std::array<double, 7> moved_angles = {0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7};
  robot_state.q = moved_angles;
  robot_state_box.set(robot_state);

  ASSERT_TRUE(diana_state_friend->get_values_as_message(diana_robot_state_msg));
  ASSERT_THAT(
    moved_angles, ::testing::ElementsAreArray(diana_robot_state_msg.measured_joint_state.position));
}

TEST_F(
  DianaRobotStateTest,
  givenReflexRobotStateWithErrors_whenMessageReturned_thenReflexModeAndErrorsArePublished)
{
  auto current_error_flags =
    std::array<bool, sizeof(research_interface::robot::RobotState::errors)>{};
  current_error_flags[static_cast<size_t>(research_interface::robot::Error::kJointReflex)] = true;
  current_error_flags[static_cast<size_t>(
    research_interface::robot::Error::kForceControlSafetyViolation)] = true;

  auto last_motion_error_flags =
    std::array<bool, sizeof(research_interface::robot::RobotState::errors)>{};
  last_motion_error_flags[static_cast<size_t>(research_interface::robot::Error::kCartesianReflex)] =
    true;
  last_motion_error_flags[static_cast<size_t>(
    research_interface::robot::Error::kControllerTorqueDiscontinuity)] = true;

  robot_state.robot_mode = franka::RobotMode::kReflex;
  robot_state.current_errors = franka::Errors(current_error_flags);
  robot_state.last_motion_errors = franka::Errors(last_motion_error_flags);
  robot_state_box.set(robot_state);

  ASSERT_TRUE(diana_state_friend->get_values_as_message(diana_robot_state_msg));

  EXPECT_EQ(diana_msgs::msg::DianaRobotState::ROBOT_MODE_REFLEX, diana_robot_state_msg.robot_mode);
  EXPECT_TRUE(diana_robot_state_msg.current_errors.joint_reflex);
  EXPECT_TRUE(diana_robot_state_msg.current_errors.force_control_safety_violation);
  EXPECT_TRUE(diana_robot_state_msg.last_motion_errors.cartesian_reflex);
  EXPECT_TRUE(diana_robot_state_msg.last_motion_errors.controller_torque_discontinuity);

  diana_state_friend->release_interfaces();
}

TEST_F(DianaRobotStateTest, givenInitializedRobotStateMsg_thenCorrectFrameIDs)
{
  diana_state_friend->initialize_robot_state_msg(diana_robot_state_msg);

  ASSERT_EQ(diana_robot_state_msg.o_t_ee.header.frame_id, "diana3_link0");
  ASSERT_EQ(diana_robot_state_msg.ee_t_k.header.frame_id, "diana3_hand_tcp");
  ASSERT_EQ(diana_robot_state_msg.measured_joint_state.name[1], "diana3_joint2");
  ASSERT_EQ(diana_robot_state_msg.k_f_ext_hat_k.header.frame_id, "diana3_hand_tcp");
  ASSERT_EQ(diana_robot_state_msg.o_f_ext_hat_k.header.frame_id, "diana3_link0");
  ASSERT_EQ(diana_robot_state_msg.o_dp_ee_c.header.frame_id, "diana3_link0");
  ASSERT_EQ(diana_robot_state_msg.o_ddp_ee_c.header.frame_id, "diana3_link0");
}

TEST_F(DianaRobotStateTest, givenInitializedRobotStateMsg_thenCorrectlySizedDynamicVectors)
{
  diana_state_friend->initialize_robot_state_msg(diana_robot_state_msg);
  auto expected_size = diana_robot_state_msg.measured_joint_state.name.size();

  ASSERT_EQ(diana_robot_state_msg.desired_joint_state.position.size(), expected_size);
  ASSERT_EQ(diana_robot_state_msg.desired_joint_state.velocity.size(), expected_size);
  ASSERT_EQ(diana_robot_state_msg.desired_joint_state.effort.size(), expected_size);
  ASSERT_EQ(diana_robot_state_msg.measured_joint_state.position.size(), expected_size);
  ASSERT_EQ(diana_robot_state_msg.measured_joint_state.velocity.size(), expected_size);
  ASSERT_EQ(diana_robot_state_msg.measured_joint_state.effort.size(), expected_size);
  ASSERT_EQ(diana_robot_state_msg.measured_joint_motor_state.position.size(), expected_size);
  ASSERT_EQ(diana_robot_state_msg.measured_joint_motor_state.velocity.size(), expected_size);
  ASSERT_EQ(diana_robot_state_msg.measured_joint_motor_state.effort.size(), expected_size);
  ASSERT_EQ(diana_robot_state_msg.tau_ext_hat_filtered.position.size(), expected_size);
  ASSERT_EQ(diana_robot_state_msg.tau_ext_hat_filtered.velocity.size(), expected_size);
  ASSERT_EQ(diana_robot_state_msg.tau_ext_hat_filtered.effort.size(), expected_size);
}

namespace
{

std::string make_duo_robot_description()
{
  std::ostringstream urdf;

  urdf << R"(
    <robot name="diana_duo">
      <link name="duo_base"/>
  )";

  const std::array<std::string, 2> arm_names = {"left_diana3", "right_diana7"};

  for (const auto & arm : arm_names) {
    // Arm base and its connection to the common support.
    urdf << "<link name=\"" << arm << "_link0\"/>";

    urdf << "<joint name=\"" << arm << "_mount_joint\" type=\"fixed\">"
         << "<parent link=\"duo_base\"/>" << "<child link=\"" << arm << "_link0\"/>" << "</joint>";

    // Seven revolute joints.
    for (size_t i = 1; i <= 7; ++i) {
      urdf << "<link name=\"" << arm << "_link" << i << "\"/>";

      urdf << "<joint name=\"" << arm << "_joint" << i << "\" type=\"revolute\">"
           << "<parent link=\"" << arm << "_link" << i - 1 << "\"/>" << "<child link=\"" << arm
           << "_link" << i << "\"/>" << "<axis xyz=\"0 0 1\"/>"
           << "<limit lower=\"-3.14\" upper=\"3.14\" " << "effort=\"100\" velocity=\"2\"/>"
           << "</joint>";
    }

    // Flange.
    urdf << "<link name=\"" << arm << "_link8\"/>" << "<joint name=\"" << arm
         << "_joint8\" type=\"fixed\">" << "<parent link=\"" << arm << "_link7\"/>"
         << "<child link=\"" << arm << "_link8\"/>" << "</joint>";
  }

  // Only the left arm has a hand TCP.
  urdf << R"(
    <link name="left_diana3_hand_tcp"/>

    <joint name="left_diana3_hand_tcp_joint" type="fixed">
      <parent link="left_diana3_link8"/>
      <child link="left_diana3_hand_tcp"/>
    </joint>

    </robot>
  )";

  return urdf.str();
}

}  // namespace

TEST(DianaRobotStateDuoTest, joint_names_and_frames_are_arm_local)
{
  const auto urdf = make_duo_robot_description();

  const std::array<std::string, 2> arm_names = {"left_diana3", "right_diana7"};

  for (const auto & arm : arm_names) {
    SCOPED_TRACE(arm);

    diana_semantic_components::DianaRobotState component(arm + "/robot_state", urdf);

    diana_msgs::msg::DianaRobotState message;
    component.initialize_robot_state_msg(message);

    const std::string base = arm + "_link0";
    const std::string flange = arm + "_link8";

    const std::string ee = arm == "left_diana3" ? arm + "_hand_tcp" : flange;

    // Verify the state interface name.
    EXPECT_EQ(
      component.get_state_interface_names(), std::vector<std::string>{arm + "/robot_state"});

    // Verify all joint names.
    std::vector<std::string> expected_joint_names;

    for (size_t i = 1; i <= 7; ++i) {
      expected_joint_names.push_back(arm + "_joint" + std::to_string(i));
    }

    // Verify all joint state groups.
    for (const auto * joint_state :
         {&message.measured_joint_state, &message.desired_joint_state,
          &message.measured_joint_motor_state, &message.tau_ext_hat_filtered}) {
      EXPECT_EQ(joint_state->name, expected_joint_names);
      EXPECT_EQ(joint_state->position.size(), 7u);
      EXPECT_EQ(joint_state->velocity.size(), 7u);
      EXPECT_EQ(joint_state->effort.size(), 7u);
      EXPECT_EQ(joint_state->header.frame_id, base);
    }

    // Verify Cartesian frames.
    EXPECT_EQ(message.o_t_ee.header.frame_id, base);
    EXPECT_EQ(message.o_t_ee_d.header.frame_id, base);
    EXPECT_EQ(message.o_t_ee_c.header.frame_id, base);

    EXPECT_EQ(message.f_t_ee.header.frame_id, flange);
    EXPECT_EQ(message.ee_t_k.header.frame_id, ee);

    // Verify wrench frames.
    EXPECT_EQ(message.o_f_ext_hat_k.header.frame_id, base);
    EXPECT_EQ(message.k_f_ext_hat_k.header.frame_id, ee);

    // Verify velocity and acceleration frames.
    EXPECT_EQ(message.o_dp_ee_d.header.frame_id, base);
    EXPECT_EQ(message.o_dp_ee_c.header.frame_id, base);
    EXPECT_EQ(message.o_ddp_ee_c.header.frame_id, base);

    // Verify inertia frames.
    EXPECT_EQ(message.inertia_ee.header.frame_id, ee);
    EXPECT_EQ(message.inertia_load.header.frame_id, flange);
    EXPECT_EQ(message.inertia_total.header.frame_id, ee);
  }
}

TEST(DianaRobotStateDuoTest, robot_state_values_are_arm_local)
{
  const auto urdf = make_duo_robot_description();

  // Independent robot states.
  franka::RobotState left_state{};
  franka::RobotState right_state{};

  left_state.q = {0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7};
  right_state.q = {-0.1, -0.2, -0.3, -0.4, -0.5, -0.6, -0.7};

  left_state.q_d.fill(1.0);
  right_state.q_d.fill(-1.0);

  // Independent state boxes.
  realtime_tools::RealtimeThreadSafeBox<franka::RobotState> left_box;
  realtime_tools::RealtimeThreadSafeBox<franka::RobotState> right_box;

  left_box.set(left_state);
  right_box.set(right_state);

  auto * left_box_ptr = &left_box;
  auto * right_box_ptr = &right_box;

  hardware_interface::StateInterface left_hw_state{
    "left_diana3", "robot_state", reinterpret_cast<double *>(&left_box_ptr)};

  hardware_interface::StateInterface right_hw_state{
    "right_diana7", "robot_state", reinterpret_cast<double *>(&right_box_ptr)};

  // Both state interfaces are available to the controller.
  std::vector<hardware_interface::LoanedStateInterface> interfaces;
  interfaces.reserve(2);

  // Reverse the order deliberately to verify name-based selection.
  interfaces.emplace_back(right_hw_state);
  interfaces.emplace_back(left_hw_state);

  diana_semantic_components::DianaRobotState left_component("left_diana3/robot_state", urdf);

  diana_semantic_components::DianaRobotState right_component("right_diana7/robot_state", urdf);

  ASSERT_TRUE(left_component.assign_loaned_state_interfaces(interfaces));

  ASSERT_TRUE(right_component.assign_loaned_state_interfaces(interfaces));

  diana_msgs::msg::DianaRobotState left_message;
  diana_msgs::msg::DianaRobotState right_message;

  left_component.initialize_robot_state_msg(left_message);
  right_component.initialize_robot_state_msg(right_message);

  ASSERT_TRUE(left_component.get_values_as_message(left_message));
  ASSERT_TRUE(right_component.get_values_as_message(right_message));

  EXPECT_THAT(
    left_message.measured_joint_state.position, ::testing::ElementsAreArray(left_state.q));

  EXPECT_THAT(
    right_message.measured_joint_state.position, ::testing::ElementsAreArray(right_state.q));

  EXPECT_THAT(
    left_message.desired_joint_state.position, ::testing::ElementsAreArray(left_state.q_d));

  EXPECT_THAT(
    right_message.desired_joint_state.position, ::testing::ElementsAreArray(right_state.q_d));

  left_component.release_interfaces();
  right_component.release_interfaces();
}

TEST(DianaRobotStateDuoTest, joint_copy_is_bounded)
{
  const auto urdf = make_duo_robot_description();

  franka::RobotState state{};
  state.q = {0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7};

  realtime_tools::RealtimeThreadSafeBox<franka::RobotState> state_box;
  state_box.set(state);

  auto * state_box_ptr = &state_box;

  hardware_interface::StateInterface hw_state{
    "left_diana3", "robot_state", reinterpret_cast<double *>(&state_box_ptr)};

  std::vector<hardware_interface::LoanedStateInterface> interfaces;
  interfaces.emplace_back(hw_state);

  diana_semantic_components::DianaRobotState component("left_diana3/robot_state", urdf);

  ASSERT_TRUE(component.assign_loaned_state_interfaces(interfaces));

  diana_msgs::msg::DianaRobotState message;
  component.initialize_robot_state_msg(message);

  constexpr double untouched = -1234.5;

  // Simulate an incorrectly sized message.
  for (auto * joint_state :
       {&message.measured_joint_state, &message.desired_joint_state,
        &message.measured_joint_motor_state, &message.tau_ext_hat_filtered}) {
    joint_state->position.assign(14, untouched);
    joint_state->velocity.assign(14, untouched);
    joint_state->effort.assign(14, untouched);
  }

  ASSERT_TRUE(component.get_values_as_message(message));

  // Only the first seven entries may be overwritten.
  for (size_t i = 0; i < 7; ++i) {
    EXPECT_DOUBLE_EQ(message.measured_joint_state.position[i], state.q[i]);
  }

  for (size_t i = 7; i < 14; ++i) {
    EXPECT_DOUBLE_EQ(message.measured_joint_state.position[i], untouched);
  }

  // A shorter destination must also bound the copy.
  message.measured_joint_state.position.assign(14, untouched);
  message.tau_ext_hat_filtered.effort.assign(3, untouched);

  ASSERT_TRUE(component.get_values_as_message(message));

  for (size_t i = 0; i < 3; ++i) {
    EXPECT_DOUBLE_EQ(message.measured_joint_state.position[i], state.q[i]);
  }

  for (size_t i = 3; i < 14; ++i) {
    EXPECT_DOUBLE_EQ(message.measured_joint_state.position[i], untouched);
  }

  component.release_interfaces();
}

TEST(DianaRobotStateDuoTest, unknown_arm_is_rejected)
{
  EXPECT_THROW(
    diana_semantic_components::DianaRobotState(
      "nonexistent_diana/robot_state", make_duo_robot_description()),
    std::runtime_error);
}