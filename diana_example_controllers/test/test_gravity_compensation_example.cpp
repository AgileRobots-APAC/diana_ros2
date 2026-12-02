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

#include <gtest/gtest.h>
#include <memory>
#include <string>
#include <vector>

#include "diana_example_controllers/diana/gravity_compensation_example_controller.hpp"
#include "rclcpp/rclcpp.hpp"

#include "hardware_interface/handle.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/utilities.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"

using hardware_interface::CommandInterface;
using hardware_interface::HW_IF_EFFORT;
using hardware_interface::LoanedCommandInterface;

class TestGravityCompensationExample : public ::testing::Test {
 public:
  static void SetUpTestSuite();
  static void TearDownTestSuite();

  void SetUp();
  void TearDown();

  void SetUpController(const std::string& model = "diana3",
                       const std::string& prefix = "",
                       const std::string& configured_model = "",
                       const std::string& configured_prefix = "");

 protected:
  std::unique_ptr<diana_example_controllers::GravityCompensationExampleController> controller_;

  // dummy joint state values used for tests
  const std::vector<std::string> joint_names_ = {"diana3_joint1", "diana3_joint2", "diana3_joint3",
                                                 "diana3_joint4", "diana3_joint5", "diana3_joint6",
                                                 "diana3_joint7"};
  std::vector<double> joint_commands_ = {1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0};

  CommandInterface joint_1_pos_cmd_{joint_names_[0], HW_IF_EFFORT, &joint_commands_[0]};
  CommandInterface joint_2_pos_cmd_{joint_names_[1], HW_IF_EFFORT, &joint_commands_[1]};
  CommandInterface joint_3_pos_cmd_{joint_names_[2], HW_IF_EFFORT, &joint_commands_[2]};
  CommandInterface joint_4_pos_cmd_{joint_names_[3], HW_IF_EFFORT, &joint_commands_[3]};
  CommandInterface joint_5_pos_cmd_{joint_names_[4], HW_IF_EFFORT, &joint_commands_[4]};
  CommandInterface joint_6_pos_cmd_{joint_names_[5], HW_IF_EFFORT, &joint_commands_[5]};
  CommandInterface joint_7_pos_cmd_{joint_names_[6], HW_IF_EFFORT, &joint_commands_[6]};
};

void TestGravityCompensationExample::SetUpTestSuite() {
  rclcpp::init(0, nullptr);
}

void TestGravityCompensationExample::TearDownTestSuite() {
  rclcpp::shutdown();
}

void TestGravityCompensationExample::SetUp() {
  controller_ = std::make_unique<diana_example_controllers::GravityCompensationExampleController>();
}

void TestGravityCompensationExample::TearDown() {
  controller_.reset(nullptr);
}

void TestGravityCompensationExample::SetUpController(
    const std::string& model, const std::string& prefix,
    const std::string& configured_model, const std::string& configured_prefix) {
  // ControllerInterface receives the same hardware identity parameters as the
  // real and Gazebo single-arm Xacro wrappers.
  std::string urdf = "<robot name=\"" + model + "\"><link name=\"base\"/>";
  std::string parent = "base";
  std::string control_joints;
  for (int i = 1; i <= 7; ++i) {
    const std::string joint = prefix + model + "_joint" + std::to_string(i);
    const std::string link = prefix + model + "_link" + std::to_string(i);
    urdf += "<link name=\"" + link + "\"/><joint name=\"" + joint + "\" type=\"revolute\">"
        "<parent link=\"" + parent + "\"/><child link=\"" + link + "\"/>"
        "<axis xyz=\"0 0 1\"/><limit lower=\"-3.0\" upper=\"3.0\" effort=\"100\" velocity=\"2\"/>"
        "</joint>";
    control_joints += "<joint name=\"" + joint + "\"><command_interface name=\"effort\"/>"
        "<state_interface name=\"position\"/></joint>";
    parent = link;
  }
  urdf += "<ros2_control name=\"arm\" type=\"system\"><hardware>"
      "<plugin>mock_components/GenericSystem</plugin><param name=\"robot_type\">" + model +
      "</param><param name=\"prefix\">" + prefix + "</param></hardware>" + control_joints +
      "</ros2_control></robot>";
  const auto result = controller_->init("test_gravity_compensation_example", urdf, 30, "",
                                        rclcpp::NodeOptions()
                                            .allow_undeclared_parameters(true)
                                            .automatically_declare_parameters_from_overrides(true));
  ASSERT_EQ(result, controller_interface::return_type::OK);
  ASSERT_TRUE(controller_->get_node()->set_parameter({"robot_type", configured_model}).successful);
  ASSERT_TRUE(controller_->get_node()->set_parameter({"arm_prefix", configured_prefix}).successful);
  std::vector<LoanedCommandInterface> command_ifs;
  command_ifs.emplace_back(joint_1_pos_cmd_);
  command_ifs.emplace_back(joint_2_pos_cmd_);
  command_ifs.emplace_back(joint_3_pos_cmd_);
  command_ifs.emplace_back(joint_4_pos_cmd_);
  command_ifs.emplace_back(joint_5_pos_cmd_);
  command_ifs.emplace_back(joint_6_pos_cmd_);
  command_ifs.emplace_back(joint_7_pos_cmd_);

  controller_->assign_interfaces(std::move(command_ifs), {});
}

TEST_F(TestGravityCompensationExample, given_correct_number_of_joints_configure_returns_success) {
  SetUpController();

  // configure successful
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
}

TEST_F(TestGravityCompensationExample, given_joints_and_interface_when_update_expect_zero_values) {
  SetUpController();

  // configure successful
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  ASSERT_EQ(controller_->on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  // update successful though no command has been send yet
  ASSERT_EQ(controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0.01)),
            controller_interface::return_type::OK);

  // check joint commands are updated to zero torque value
  ASSERT_EQ(joint_1_pos_cmd_.get_optional<double>().value_or(-1), 0.0);
  ASSERT_EQ(joint_2_pos_cmd_.get_optional<double>().value_or(-1), 0.0);
  ASSERT_EQ(joint_3_pos_cmd_.get_optional<double>().value_or(-1), 0.0);
  ASSERT_EQ(joint_4_pos_cmd_.get_optional<double>().value_or(-1), 0.0);
  ASSERT_EQ(joint_5_pos_cmd_.get_optional<double>().value_or(-1), 0.0);
  ASSERT_EQ(joint_6_pos_cmd_.get_optional<double>().value_or(-1), 0.0);
  ASSERT_EQ(joint_7_pos_cmd_.get_optional<double>().value_or(-1), 0.0);
}

TEST_F(TestGravityCompensationExample, resolves_diana7_from_description) {
  SetUpController("diana7");
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  const auto commands = controller_->command_interface_configuration().names;
  ASSERT_EQ(commands.size(), 7u);
  for (size_t i = 0; i < commands.size(); ++i) {
    EXPECT_EQ(commands[i], "diana7_joint" + std::to_string(i + 1) + "/effort");
  }
  const auto states = controller_->state_interface_configuration().names;
  EXPECT_EQ(states, (std::vector<std::string>{"diana7_tcp/force.x", "diana7_tcp/force.y",
      "diana7_tcp/force.z", "diana7_tcp/torque.x", "diana7_tcp/torque.y", "diana7_tcp/torque.z"}));
}

TEST_F(TestGravityCompensationExample, resolves_prefixed_diana7g2_from_description) {
  SetUpController("diana7g2", "left_");
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  const auto commands = controller_->command_interface_configuration().names;
  ASSERT_EQ(commands.size(), 7u);
  for (size_t i = 0; i < commands.size(); ++i) {
    EXPECT_EQ(commands[i], "left_diana7g2_joint" + std::to_string(i + 1) + "/effort");
  }
  EXPECT_EQ(controller_->state_interface_configuration().names,
      (std::vector<std::string>{"left_diana7g2_tcp/force.x", "left_diana7g2_tcp/force.y",
       "left_diana7g2_tcp/force.z", "left_diana7g2_tcp/torque.x", "left_diana7g2_tcp/torque.y",
       "left_diana7g2_tcp/torque.z"}));
}

TEST_F(TestGravityCompensationExample, accepts_matching_explicit_parameters) {
  SetUpController("diana7g2", "right_", "diana7g2", "right");
  ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  EXPECT_EQ(controller_->command_interface_configuration().names.front(),
            "right_diana7g2_joint1/effort");
}

TEST_F(TestGravityCompensationExample, rejects_wrong_model) {
  SetUpController("diana7", "", "diana3");
  EXPECT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), CallbackReturn::FAILURE);
}

TEST_F(TestGravityCompensationExample, rejects_wrong_prefix) {
  SetUpController("diana7", "left_", "diana7", "right");
  EXPECT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), CallbackReturn::FAILURE);
}

TEST_F(TestGravityCompensationExample, rejects_duo_model) {
  SetUpController("diana_duo");
  EXPECT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), CallbackReturn::FAILURE);
}
