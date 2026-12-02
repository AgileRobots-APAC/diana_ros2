// Copyright (c) 2026 Agile Robots SE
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

#include <fstream>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>

#include "diana_selfcollision/self_collision_checker.hpp"

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

std::string readFileToString(const std::string& filename) {
  auto file = std::ifstream(filename);
  if (!file.is_open()) {
    std::cerr << "Error opening file: " << filename << std::endl;
    return "";
  }
  auto oss = std::ostringstream();
  oss << file.rdbuf();
  file.close();
  return oss.str();
}

// ---------------------------------------------------------------------------
// Diana7 Duo
// ---------------------------------------------------------------------------

class SelfCollisionCheckerTest : public ::testing::Test {
 protected:
  static constexpr double kSecurityMargin = 0.001;
  static constexpr size_t kNumJoints = 14;

  void SetUp() override {
    try {
      std::string test_dir = TEST_DIR;
      std::string urdf_xml = readFileToString(test_dir + "/diana_duo.urdf");
      std::string srdf_xml = readFileToString(test_dir + "/diana_duo.srdf");
      auto clock = std::make_shared<rclcpp::Clock>();
      checker_ = std::make_unique<diana_selfcollision::SelfCollisionChecker>(
          urdf_xml, srdf_xml, kSecurityMargin, rclcpp::get_logger("test_logger"), clock);
    } catch (const std::exception& e) {
      FAIL() << "Setup failed: " << e.what();
    }

    ASSERT_EQ(checker_->getModelNq(), kNumJoints);
    ASSERT_EQ(checker_->getModelNjoints(), kNumJoints + 1);
    for (size_t i = 0; i < kNumJoints; ++i) {
      const auto joint_id = i + 1;
      const std::string expected_name =
          std::string(i < 7 ? "left_diana7_joint" : "right_diana7_joint") +
          std::to_string(i % 7 + 1);
      ASSERT_EQ(checker_->getModelJointName(joint_id), expected_name);
      ASSERT_EQ(checker_->getModelJointIdxQ(joint_id), static_cast<int>(i));
      ASSERT_EQ(checker_->getModelJointNq(joint_id), 1);
    }
  }

  std::unique_ptr<diana_selfcollision::SelfCollisionChecker> checker_;
};

TEST_F(SelfCollisionCheckerTest, givenInvalidInputDimensions_thenThrowInvalidArgument) {
  std::vector<double> input_too_small(SelfCollisionCheckerTest::kNumJoints - 1, 0.0);
  std::vector<double> input_too_big(SelfCollisionCheckerTest::kNumJoints + 1, 0.0);
  ASSERT_THROW({ checker_->checkCollision(input_too_small, false); }, std::invalid_argument);
  ASSERT_THROW({ checker_->checkCollision(input_too_big, false); }, std::invalid_argument);
}

TEST_F(SelfCollisionCheckerTest, givenSafeConfiguration_thenReturnFalse) {
  const std::vector<double> home_config(kNumJoints, 0.0);

  // Collision-free configuration sampled within Diana7 joint limits.
  // Joint order: left J1-J7, then right J1-J7. All angles are in radians.
  const std::vector<double> start_config = {
      1.85288321892564,   -0.994518944739519, 1.7475873091573,    1.82297508061058,
      -0.338452028447122, -2.49946819228828,  -0.254624306924255, -1.03903494432313,
      -1.12196699218695,  0.942793237923917,  0.172299355463271,  1.38711020121425,
      2.74019959379484,   -3.11927342173691};

  EXPECT_FALSE(checker_->checkCollision(home_config, true))
      << "Home config should be collision-free";
  EXPECT_FALSE(checker_->checkCollision(start_config, true))
      << "Sampled config should be collision-free";
}

TEST_F(SelfCollisionCheckerTest, givenMountCollision_thenReturnTrue) {
  // Observed collision: diana_duo_mount_mounting_point <-> left_diana7_link7.
  const std::vector<double> mount_collision = {
      -0.595304365992793,  -1.29543625002047, -2.71292916033473, 2.72237654315161,
      -0.226098687537241,  -1.12451945888413, -0.14707652272303, -1.13528667733617,
      -0.0344451424611487, 2.24660858113277,  1.80908158888362,  1.2162510429132,
      -0.845575363412932,  1.49025124002794};

  ASSERT_TRUE(checker_->checkCollision(mount_collision, true))
      << "Left arm should collide with the mount";
}

TEST_F(SelfCollisionCheckerTest, givenDualArmAndMountCollision_thenReturnTrue) {
  // Observed collisions at zero security margin:
  // left_diana7_link0 <-> right_diana7_link6;
  // diana_duo_mount_mounting_point <-> right_diana7_link6/link7.
  // This is a combined collision case, not an isolated arm-arm case.
  const std::vector<double> dual_collision = {
      0.258978497088508, 0.615074831859309, -1.69609514454974, 0.534369408611197, 3.01272219727912,
      0.103945689244254, -1.49440596507566, 3.10073142899829,  1.46215801513171,  0.364233711020272,
      2.69585930840135,  -1.94504473416052, -1.38167342657918, 1.25189155873164};

  ASSERT_TRUE(checker_->checkCollision(dual_collision, true))
      << "Combined arm-arm and arm-mount collision should be detected";
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}