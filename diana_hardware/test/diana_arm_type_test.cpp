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

#include <gmock/gmock.h>

#include <stdexcept>
#include <string>
#include <utility>

#include "diana_hardware/arm_type.hpp"

using ArmTypeParam = std::pair<std::string, franka::ArmType>;

class SupportedRobotTypeTest : public ::testing::TestWithParam<ArmTypeParam> {};

TEST_P(SupportedRobotTypeTest, givenSupportedRobotType_whenToArmTypeCalled_expectMatchingArmType) {
  const auto& [robot_type, expected_arm_type] = GetParam();

  EXPECT_EQ(diana_hardware::toArmType(robot_type), expected_arm_type);
}

INSTANTIATE_TEST_SUITE_P(DianaArmTypes,
                         SupportedRobotTypeTest,
                         ::testing::Values(ArmTypeParam{"diana3", franka::ArmType::kDiana3},
                                           ArmTypeParam{"diana7", franka::ArmType::kDiana7},
                                           ArmTypeParam{"diana7g2", franka::ArmType::kDiana7G2}));

class UnsupportedRobotTypeTest : public ::testing::TestWithParam<std::string> {};

TEST_P(UnsupportedRobotTypeTest,
       givenUnsupportedRobotType_whenToArmTypeCalled_expectInvalidArgumentListingSupportedTypes) {
  const std::string& robot_type = GetParam();

  try {
    diana_hardware::toArmType(robot_type);
    FAIL() << "Expected std::invalid_argument for robot type '" << robot_type << "'";
  } catch (const std::invalid_argument& e) {
    EXPECT_THAT(e.what(), ::testing::HasSubstr("'" + robot_type + "'"));
    EXPECT_THAT(e.what(), ::testing::HasSubstr("diana3, diana7, diana7g2"));
  }
}

// The comparison is exact: no case folding and no trimming.
INSTANTIATE_TEST_SUITE_P(
    InvalidRobotTypes,
    UnsupportedRobotTypeTest,
    ::testing::Values("", "fr3", "diana", "diana7g", "Diana3", "DIANA7G2", " diana3", "diana3 "));
