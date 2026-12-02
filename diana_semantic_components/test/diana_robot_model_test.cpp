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

#include "diana_robot_model_test.hpp"
#include <exception>

#include <memory>
#include <string>
#include <vector>

void DianaRobotModelTest::TearDown() {
  diana_robot_model_friend.reset(nullptr);
}

void DianaRobotModelTest::SetUp() {
  full_interface_names.reserve(size);
  full_interface_names.emplace_back(robot_name + "/" + diana_model_interface_name);
  full_interface_names.emplace_back(robot_name + "/" + diana_state_interface_name);
  diana_robot_model_friend =
      std::make_unique<DianaRobotModelTestFriend>(robot_name + "/" + diana_model_interface_name,
                                                   robot_name + "/" + diana_state_interface_name);
}

TEST_F(DianaRobotModelTest, given_diana_semantic_model_initialized_when_get_coriolis_expect_one) {
  std::vector<std::string> interface_names = diana_robot_model_friend->get_state_interface_names();
  hardware_interface::StateInterface diana_hw_model{robot_name, diana_model_interface_name,
                                                     reinterpret_cast<double*>(&model_address)};
  hardware_interface::StateInterface diana_hw_state{
      robot_name, diana_state_interface_name, reinterpret_cast<double*>(&robot_state_box_ptr)};
  std::vector<hardware_interface::LoanedStateInterface> temp_state_interfaces;
  temp_state_interfaces.reserve(size);
  temp_state_interfaces.emplace_back(diana_hw_state);
  temp_state_interfaces.emplace_back(diana_hw_model);

  diana_robot_model_friend->assign_loaned_state_interfaces(temp_state_interfaces);

  std::array<double, 7> expected_coriolis{1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0};
  EXPECT_CALL(mock_model, coriolis(testing::_)).WillOnce(testing::Return(expected_coriolis));
  ASSERT_EQ(diana_robot_model_friend->getCoriolisForceVector(), expected_coriolis);
  diana_robot_model_friend->release_interfaces();
  // validate the count of state_interfaces_
  ASSERT_EQ(diana_robot_model_friend->state_interfaces_.size(), 0u);
}

TEST_F(DianaRobotModelTest, validate_state_names_and_size) {
  std::vector<std::string> interface_names = diana_robot_model_friend->get_state_interface_names();
  hardware_interface::StateInterface diana_hw_model{robot_name, diana_model_interface_name,
                                                     reinterpret_cast<double*>(&model_address)};
  hardware_interface::StateInterface diana_hw_state{
      robot_name, diana_state_interface_name, reinterpret_cast<double*>(&robot_state_box_ptr)};
  std::vector<hardware_interface::LoanedStateInterface> temp_state_interfaces;
  temp_state_interfaces.reserve(size);
  temp_state_interfaces.emplace_back(diana_hw_state);
  temp_state_interfaces.emplace_back(diana_hw_model);

  diana_robot_model_friend->assign_loaned_state_interfaces(temp_state_interfaces);

  diana_robot_model_friend->initialize();
  ASSERT_EQ(diana_robot_model_friend->interface_names_.size(), size);
  ASSERT_EQ(diana_robot_model_friend->state_interfaces_.capacity(), size);

  ASSERT_TRUE(std::equal(diana_robot_model_friend->interface_names_.begin(),
                         diana_robot_model_friend->interface_names_.end(),
                         full_interface_names.begin(), full_interface_names.end()));
  ASSERT_EQ(diana_robot_model_friend->state_interfaces_.size(), size);
  diana_robot_model_friend->release_interfaces();
  // validate the count of state_interfaces_
  ASSERT_EQ(diana_robot_model_friend->state_interfaces_.size(), 0u);
}

TEST_F(DianaRobotModelTest, given_diana_semantic_model_initialized_when_get_gravity_expect_one) {
  std::vector<std::string> interface_names = diana_robot_model_friend->get_state_interface_names();
  hardware_interface::StateInterface diana_hw_model{robot_name, diana_model_interface_name,
                                                     reinterpret_cast<double*>(&model_address)};
  hardware_interface::StateInterface diana_hw_state{
      robot_name, diana_state_interface_name, reinterpret_cast<double*>(&robot_state_box_ptr)};

  std::vector<hardware_interface::LoanedStateInterface> temp_state_interfaces;
  temp_state_interfaces.reserve(size);
  temp_state_interfaces.emplace_back(diana_hw_state);
  temp_state_interfaces.emplace_back(diana_hw_model);

  diana_robot_model_friend->assign_loaned_state_interfaces(temp_state_interfaces);

  std::array<double, 7> expected_gravity{1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0};
  EXPECT_CALL(mock_model, gravity(testing::_)).WillOnce(testing::Return(expected_gravity));

  ASSERT_EQ(diana_robot_model_friend->getGravityForceVector(), expected_gravity);

  diana_robot_model_friend->release_interfaces();
  // validate the count of state_interfaces_
  ASSERT_EQ(diana_robot_model_friend->state_interfaces_.size(), 0u);
}

TEST_F(DianaRobotModelTest, given_diana_semantic_model_initialized_when_get_pose_expect_one) {
  std::vector<std::string> interface_names = diana_robot_model_friend->get_state_interface_names();
  hardware_interface::StateInterface diana_hw_model{robot_name, diana_model_interface_name,
                                                     reinterpret_cast<double*>(&model_address)};
  hardware_interface::StateInterface diana_hw_state{
      robot_name, diana_state_interface_name, reinterpret_cast<double*>(&robot_state_box_ptr)};

  std::vector<hardware_interface::LoanedStateInterface> temp_state_interfaces;
  temp_state_interfaces.reserve(size);
  temp_state_interfaces.emplace_back(diana_hw_state);
  temp_state_interfaces.emplace_back(diana_hw_model);

  diana_robot_model_friend->assign_loaned_state_interfaces(temp_state_interfaces);

  std::array<double, 16> expected_pose{1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0,
                                       1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0};
  EXPECT_CALL(mock_model, pose(testing::_, testing::_)).WillOnce(testing::Return(expected_pose));
  ASSERT_EQ(diana_robot_model_friend->getPoseMatrix(franka::Frame::kEndEffector), expected_pose);

  diana_robot_model_friend->release_interfaces();
  // validate the count of state_interfaces_
  ASSERT_EQ(diana_robot_model_friend->state_interfaces_.size(), 0u);
}

TEST_F(DianaRobotModelTest, given_diana_semantic_model_initialized_when_get_mass_expect_correct) {
  std::vector<std::string> interface_names = diana_robot_model_friend->get_state_interface_names();
  hardware_interface::StateInterface diana_hw_model{robot_name, diana_model_interface_name,
                                                     reinterpret_cast<double*>(&model_address)};
  hardware_interface::StateInterface diana_hw_state{
      robot_name, diana_state_interface_name, reinterpret_cast<double*>(&robot_state_box_ptr)};

  std::vector<hardware_interface::LoanedStateInterface> temp_state_interfaces;
  temp_state_interfaces.reserve(size);
  temp_state_interfaces.emplace_back(diana_hw_state);
  temp_state_interfaces.emplace_back(diana_hw_model);
  diana_robot_model_friend->assign_loaned_state_interfaces(temp_state_interfaces);

  std::array<double, 49> expected_mass;
  expected_mass.fill(1.0);

  EXPECT_CALL(mock_model, mass(testing::_)).WillOnce(testing::Return(expected_mass));
  ASSERT_EQ(diana_robot_model_friend->getMassMatrix(), expected_mass);
  diana_robot_model_friend->release_interfaces();
  // validate the count of state_interfaces_
  ASSERT_EQ(diana_robot_model_friend->state_interfaces_.size(), 0u);
}

TEST_F(DianaRobotModelTest, given_diana_semantic_model_not_initialized_expect_exception) {
  EXPECT_THROW(diana_robot_model_friend->getMassMatrix(), std::runtime_error);
  diana_robot_model_friend->release_interfaces();
  // validate the count of state_interfaces_
  ASSERT_EQ(diana_robot_model_friend->state_interfaces_.size(), 0u);
}

TEST_F(DianaRobotModelTest,
       given_diana_semantic_model_not_initialized_when_get_gravity_called_expect_exception) {
  EXPECT_THROW(diana_robot_model_friend->getGravityForceVector(), std::runtime_error);
  diana_robot_model_friend->release_interfaces();
  // validate the count of state_interfaces_
  ASSERT_EQ(diana_robot_model_friend->state_interfaces_.size(), 0u);
}

TEST_F(DianaRobotModelTest,
       given_diana_semantic_model_not_initialized_when_get_pose_called_expect_exception) {
  EXPECT_THROW(diana_robot_model_friend->getPoseMatrix(franka::Frame::kEndEffector),
               std::runtime_error);
  diana_robot_model_friend->release_interfaces();
  // validate the count of state_interfaces_
  ASSERT_EQ(diana_robot_model_friend->state_interfaces_.size(), 0u);
}

TEST_F(DianaRobotModelTest,
       given_diana_semantic_model_not_initialized_when_get_body_jacobian_called_expect_exception) {
  EXPECT_THROW(diana_robot_model_friend->getBodyJacobian(franka::Frame::kEndEffector),
               std::runtime_error);
  diana_robot_model_friend->release_interfaces();
  // validate the count of state_interfaces_
  ASSERT_EQ(diana_robot_model_friend->state_interfaces_.size(), 0u);
}

TEST_F(DianaRobotModelTest,
       given_diana_semantic_model_not_initialized_when_get_zero_jacobian_called_expect_exception) {
  EXPECT_THROW(diana_robot_model_friend->getZeroJacobian(franka::Frame::kEndEffector),
               std::runtime_error);
  diana_robot_model_friend->release_interfaces();
  // validate the count of state_interfaces_
  ASSERT_EQ(diana_robot_model_friend->state_interfaces_.size(), 0u);
}
