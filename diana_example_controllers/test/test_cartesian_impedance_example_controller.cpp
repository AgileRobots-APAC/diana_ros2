// Copyright (c) 2026 Franka Robotics GmbH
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

#include <Eigen/Dense>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "gtest/gtest.h"

#include "diana_example_controllers/diana/cartesian_impedance_example_controller.hpp"
#include "diana_hardware/model.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/utilities.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "realtime_tools/realtime_thread_safe_box.hpp"
#include "ros2_control_test_assets/descriptions.hpp"

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
using hardware_interface::CommandInterface;
using hardware_interface::HW_IF_EFFORT;
using hardware_interface::HW_IF_POSITION;
using hardware_interface::HW_IF_VELOCITY;
using hardware_interface::LoanedCommandInterface;
using hardware_interface::LoanedStateInterface;
using hardware_interface::StateInterface;

namespace {
// Deterministic stand-in for the libfranka model behind the robot_model state interface.
// Only the two calls the controller makes are overridden; everything else is unused.
class FakeDianaModel : public diana_hardware::Model {
 public:
  FakeDianaModel() : diana_hardware::Model() {}

  [[nodiscard]] std::array<double, 7> coriolis(
      const franka::RobotState& /*robot_state*/) const override {
    return {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  }

  [[nodiscard]] std::array<double, 42> zeroJacobian(
      franka::Frame /*frame*/,
      const franka::RobotState& /*robot_state*/) const override {
    // Full row rank: first six columns identity, last column zero (column-major).
    std::array<double, 42> jacobian{};
    for (size_t i = 0; i < 6; ++i) {
      jacobian[i * 6 + i] = 1.0;
    }
    return jacobian;
  }
};

double encodePointer(const void* pointer) {
  double encoded = 0.0;
  static_assert(sizeof(pointer) == sizeof(encoded));
  std::memcpy(&encoded, &pointer, sizeof(encoded));
  return encoded;
}

constexpr double kTorqueNonzeroThreshold = 1e-9;

using CartesianImpedanceExampleController =
    diana_example_controllers::CartesianImpedanceExampleController;

}  // namespace

class CartesianImpedanceExampleControllerTest : public ::testing::Test {
 public:
  static void SetUpTestSuite();
  static void TearDownTestSuite();

  void SetUp();
  void TearDown();

  void SetUpController(const std::string& robot_type, const std::string& arm_prefix);

  void AssignDianaInterfaces();

 protected:
  std::unique_ptr<diana_example_controllers::CartesianImpedanceExampleController> controller_;

  // Effort command storage, poisoned with NaN in SetUp() so a missing write is visible.
  std::array<double, 7> effort_commands_;
  // Valid diana3 joint state: a nonsingular pose with a small joint-1 velocity so the
  // impedance law must produce nonzero torques.
  std::array<double, 7> joint_positions_ = {0.0, -0.785398, 0.0, 2.356194, 0.0, 1.570796, 0.0};
  std::array<double, 7> joint_velocities_ = {0.05, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  // Valid end-effector pose: identity rotation, 0.3/0.1/0.5 m translation (column-major).
  std::array<double, 16> cartesian_pose_ = {1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0,
                                            0.0, 0.0, 1.0, 0.0, 0.3, 0.1, 0.5, 1.0};

  FakeDianaModel fake_model_;
  realtime_tools::RealtimeThreadSafeBox<franka::RobotState> robot_state_box_;
  double encoded_model_pointer_ = 0.0;
  double encoded_state_box_pointer_ = 0.0;

  std::vector<CommandInterface> command_handles_;
  std::vector<StateInterface> state_handles_;
};

void CartesianImpedanceExampleControllerTest::SetUpTestSuite() {
  rclcpp::init(0, nullptr);
}

void CartesianImpedanceExampleControllerTest::TearDownTestSuite() {
  rclcpp::shutdown();
}

void CartesianImpedanceExampleControllerTest::SetUp() {
  controller_ = std::make_unique<diana_example_controllers::CartesianImpedanceExampleController>();
  effort_commands_.fill(std::numeric_limits<double>::quiet_NaN());
}

void CartesianImpedanceExampleControllerTest::TearDown() {
  controller_.reset(nullptr);
}

void CartesianImpedanceExampleControllerTest::SetUpController(const std::string& robot_type,
                                                              const std::string& arm_prefix) {
  const auto result = controller_->init("test_cartesian_impedance_example",
                                        ros2_control_test_assets::minimal_robot_urdf, 30, "",
                                        rclcpp::NodeOptions()
                                            .allow_undeclared_parameters(true)
                                            .automatically_declare_parameters_from_overrides(true));
  ASSERT_EQ(result, controller_interface::return_type::OK);
  controller_->get_node()->set_parameter({"robot_type", robot_type});
  controller_->get_node()->set_parameter({"arm_prefix", arm_prefix});
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
}

TEST_F(CartesianImpedanceExampleControllerTest, interface_names_follow_robot_type) {
  SetUpController("diana3", "");

  std::vector<std::string> expected_command_interfaces;
  std::vector<std::string> expected_state_interfaces;
  for (int i = 1; i <= 7; ++i) {
    expected_command_interfaces.push_back("diana3_joint" + std::to_string(i) + "/effort");
    expected_state_interfaces.push_back("diana3_joint" + std::to_string(i) + "/position");
    expected_state_interfaces.push_back("diana3_joint" + std::to_string(i) + "/velocity");
  }

  const auto command_config = controller_->command_interface_configuration();
  EXPECT_EQ(command_config.names, expected_command_interfaces);

  const auto state_config = controller_->state_interface_configuration();
  ASSERT_GE(state_config.names.size(), expected_state_interfaces.size());
  for (size_t i = 0; i < expected_state_interfaces.size(); ++i) {
    EXPECT_EQ(state_config.names[i], expected_state_interfaces[i]);
  }
}

TEST_F(CartesianImpedanceExampleControllerTest, interface_names_follow_arm_prefix) {
  SetUpController("diana3", "left");

  const auto command_config = controller_->command_interface_configuration();
  ASSERT_EQ(command_config.names.size(), 7U);
  for (int i = 1; i <= 7; ++i) {
    EXPECT_EQ(command_config.names[i - 1], "left_diana3_joint" + std::to_string(i) + "/effort");
  }
}

void CartesianImpedanceExampleControllerTest::AssignDianaInterfaces() {
  command_handles_.reserve(7);
  for (int i = 0; i < 7; ++i) {
    command_handles_.emplace_back("diana3_joint" + std::to_string(i + 1), HW_IF_EFFORT,
                                  &effort_commands_[i]);
  }

  // Declaration order of state_interface_configuration(): joint position/velocity pairs,
  // then the 16 cartesian pose entries, then robot_model and robot_state.
  state_handles_.reserve(32);
  for (int i = 0; i < 7; ++i) {
    state_handles_.emplace_back("diana3_joint" + std::to_string(i + 1), HW_IF_POSITION,
                                &joint_positions_[i]);
    state_handles_.emplace_back("diana3_joint" + std::to_string(i + 1), HW_IF_VELOCITY,
                                &joint_velocities_[i]);
  }
  for (int i = 0; i < 16; ++i) {
    state_handles_.emplace_back(std::to_string(i), "cartesian_pose_state", &cartesian_pose_[i]);
  }

  franka::RobotState box_state;
  box_state.q = joint_positions_;
  box_state.dq = joint_velocities_;
  box_state.O_T_EE = cartesian_pose_;
  robot_state_box_.set(box_state);

  const auto* model_pointer = static_cast<const diana_hardware::Model*>(&fake_model_);
  encoded_model_pointer_ = encodePointer(model_pointer);
  const auto* box_pointer =
      static_cast<const realtime_tools::RealtimeThreadSafeBox<franka::RobotState>*>(
          &robot_state_box_);
  encoded_state_box_pointer_ = encodePointer(box_pointer);
  state_handles_.emplace_back("diana3", "robot_model", &encoded_model_pointer_);
  state_handles_.emplace_back("diana3", "robot_state", &encoded_state_box_pointer_);

  std::vector<LoanedCommandInterface> command_ifs;
  command_ifs.reserve(command_handles_.size());
  for (auto& handle : command_handles_) {
    command_ifs.emplace_back(handle);
  }
  std::vector<LoanedStateInterface> state_ifs;
  state_ifs.reserve(state_handles_.size());
  for (auto& handle : state_handles_) {
    state_ifs.emplace_back(handle);
  }
  controller_->assign_interfaces(std::move(command_ifs), std::move(state_ifs));
}

TEST_F(CartesianImpedanceExampleControllerTest,
       givenValidDianaState_whenFirstUpdate_thenFiniteNonzeroTorquesOnAllEffortInterfaces) {
  SetUpController("diana3", "");
  AssignDianaInterfaces();
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);

  ASSERT_EQ(controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.001)),
            controller_interface::return_type::OK);

  double max_abs_torque = 0.0;
  for (int i = 0; i < 7; ++i) {
    ASSERT_TRUE(std::isfinite(effort_commands_[i])) << "effort interface " << i << " not finite";
    max_abs_torque = std::max(max_abs_torque, std::abs(effort_commands_[i]));
  }
  // The joint-1 velocity must show up in the impedance law: all-zero output would mean the
  // controller computes nothing while the hardware keeps sending the switch-time zero fill.
  EXPECT_GT(max_abs_torque, kTorqueNonzeroThreshold);
}
