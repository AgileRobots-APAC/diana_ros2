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

#include <gmock/gmock.h>

#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <realtime_tools/realtime_thread_safe_box.hpp>
#include "controller_interface/controller_interface.hpp"
#include "diana_robot_state_broadcaster/diana_robot_state_broadcaster.hpp"
#include "diana_semantic_components/diana_robot_state.hpp"
#include "franka/robot_state.h"
#include "hardware_interface/loaned_state_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"

namespace {

std::string make_test_robot_description() {
  std::ostringstream urdf;

  urdf << R"(
    <robot name="diana3">
      <link name="diana3_link0"/>
  )";

  for (size_t i = 1; i <= 7; ++i) {
    urdf << "<link name=\"diana3_link" << i << "\"/>"
         << "<joint name=\"diana3_joint" << i << "\" type=\"revolute\">"
         << "<parent link=\"diana3_link" << i - 1 << "\"/>"
         << "<child link=\"diana3_link" << i << "\"/>"
         << "<axis xyz=\"0 0 1\"/>"
         << "<limit lower=\"-3.14\" upper=\"3.14\" "
         << "effort=\"100\" velocity=\"2\"/>"
         << "</joint>";
  }

  urdf << R"(
      <link name="diana3_link8"/>

      <joint name="diana3_joint8" type="fixed">
        <parent link="diana3_link7"/>
        <child link="diana3_link8"/>
      </joint>
    </robot>
  )";

  return urdf.str();
}

}  // namespace

class MockDianaRobotState : public diana_semantic_components::DianaRobotState {
 public:
  MockDianaRobotState(const std::string& name, const std::string& robot_description)
      : DianaRobotState(name, robot_description) {};

  MOCK_METHOD(void, initialize_robot_state_msg, (diana_msgs::msg::DianaRobotState&), (override));
  MOCK_METHOD(bool, get_values_as_message, (diana_msgs::msg::DianaRobotState&), (override));
};

using namespace diana_robot_state_broadcaster;
class TestDianaRobotStateBroadcaster : public ::testing::Test {
 protected:
  void SetUp() override {
    const auto robot_description = make_test_robot_description();

    std::unique_ptr<MockDianaRobotState> diana_robot_state =
        std::make_unique<MockDianaRobotState>("diana3/robot_state", robot_description);
    diana_robot_state_raw_ = diana_robot_state.get();  // Save raw pointer for mocking

    broadcaster_ = std::make_unique<DianaRobotStateBroadcaster>(std::move(diana_robot_state));
    broadcaster_->init("test_broadcaster", robot_description, 30, "",
                       rclcpp::NodeOptions()
                           .allow_undeclared_parameters(true)
                           .automatically_declare_parameters_from_overrides(true));
    broadcaster_->get_node()->set_parameter({"robot_description", robot_description});

    // The broadcaster claims the robot state interface on activation, so offer one that
    // carries the address of a state box the way the hardware does.
    std::vector<hardware_interface::LoanedStateInterface> loaned_state_interfaces;
    loaned_state_interfaces.emplace_back(robot_state_interface_);
    broadcaster_->assign_interfaces({}, std::move(loaned_state_interfaces));
  }

  realtime_tools::RealtimeThreadSafeBox<franka::RobotState> robot_state_box_;
  realtime_tools::RealtimeThreadSafeBox<franka::RobotState>* robot_state_box_ptr_ =
      &robot_state_box_;
  hardware_interface::StateInterface robot_state_interface_{
      "diana3", "robot_state", reinterpret_cast<double*>(&robot_state_box_ptr_)};
  // AsyncBuffer has three slots; each is initialized once in on_configure().
  void expectMessageInitialized() {
    EXPECT_CALL(*diana_robot_state_raw_, initialize_robot_state_msg(::testing::_)).Times(3);
  }

  std::unique_ptr<DianaRobotStateBroadcaster> broadcaster_;
  MockDianaRobotState* diana_robot_state_raw_;
};

TEST_F(TestDianaRobotStateBroadcaster, test_init_return_success) {
  EXPECT_EQ(broadcaster_->on_init(), controller_interface::CallbackReturn::SUCCESS);
}

TEST_F(TestDianaRobotStateBroadcaster, test_configure_return_success) {
  expectMessageInitialized();
  EXPECT_EQ(broadcaster_->on_configure(rclcpp_lifecycle::State()),
            controller_interface::CallbackReturn::SUCCESS);
}

TEST_F(TestDianaRobotStateBroadcaster, test_activate_return_success) {
  expectMessageInitialized();
  EXPECT_EQ(broadcaster_->on_configure(rclcpp_lifecycle::State()),
            controller_interface::CallbackReturn::SUCCESS);
  EXPECT_EQ(broadcaster_->on_activate(rclcpp_lifecycle::State()),
            controller_interface::CallbackReturn::SUCCESS);
}

TEST_F(TestDianaRobotStateBroadcaster, an_unclaimable_state_interface_fails_activation) {
  expectMessageInitialized();
  broadcaster_->release_interfaces();

  EXPECT_EQ(broadcaster_->on_configure(rclcpp_lifecycle::State()),
            controller_interface::CallbackReturn::SUCCESS);
  EXPECT_EQ(broadcaster_->on_activate(rclcpp_lifecycle::State()),
            controller_interface::CallbackReturn::ERROR);
}

TEST_F(TestDianaRobotStateBroadcaster, an_unresolvable_state_buffer_fails_activation) {
  expectMessageInitialized();
  robot_state_box_ptr_ = nullptr;

  EXPECT_EQ(broadcaster_->on_configure(rclcpp_lifecycle::State()),
            controller_interface::CallbackReturn::SUCCESS);
  EXPECT_EQ(broadcaster_->on_activate(rclcpp_lifecycle::State()),
            controller_interface::CallbackReturn::ERROR);
}

TEST_F(TestDianaRobotStateBroadcaster, test_deactivate_return_success) {
  expectMessageInitialized();
  EXPECT_EQ(broadcaster_->on_configure(rclcpp_lifecycle::State()),
            controller_interface::CallbackReturn::SUCCESS);
  EXPECT_EQ(broadcaster_->on_deactivate(rclcpp_lifecycle::State()),
            controller_interface::CallbackReturn::SUCCESS);
}

TEST_F(TestDianaRobotStateBroadcaster, test_update_without_diana_state_interface_returns_error) {
  expectMessageInitialized();

  // Simulate failure: no valid state interface
  EXPECT_CALL(*diana_robot_state_raw_, get_values_as_message(::testing::_))
      .Times(1)
      .WillOnce(::testing::Return(false));

  EXPECT_EQ(broadcaster_->on_configure(rclcpp_lifecycle::State()),
            controller_interface::CallbackReturn::SUCCESS);
  EXPECT_EQ(broadcaster_->on_activate(rclcpp_lifecycle::State()),
            controller_interface::CallbackReturn::SUCCESS);
  rclcpp::Time time(0.0, 0.0);
  rclcpp::Duration period(0, 0);

  EXPECT_EQ(broadcaster_->update(time, period), controller_interface::return_type::ERROR);
}

TEST_F(TestDianaRobotStateBroadcaster, test_update_with_diana_state_returns_success) {
  expectMessageInitialized();

  // Simulate success: valid state interface
  EXPECT_CALL(*diana_robot_state_raw_, get_values_as_message(::testing::_))
      .Times(1)
      .WillOnce(::testing::Return(true));

  EXPECT_EQ(broadcaster_->on_configure(rclcpp_lifecycle::State()),
            controller_interface::CallbackReturn::SUCCESS);
  EXPECT_EQ(broadcaster_->on_activate(rclcpp_lifecycle::State()),
            controller_interface::CallbackReturn::SUCCESS);

  rclcpp::Time time(0.0, 0.0);
  rclcpp::Duration period(0, 0);

  EXPECT_EQ(broadcaster_->update(time, period), controller_interface::return_type::OK);
}

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
