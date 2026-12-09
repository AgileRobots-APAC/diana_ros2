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

#pragma once

#include <string>

#include <franka/robot_limits.h>

namespace diana_hardware {

/**
 * Converts a robot type string to the libdiana arm type.
 *
 * The comparison is exact: the robot type must be one of "diana3", "diana7" or "diana7g2".
 *
 * @param[in] robot_type the robot type, e.g. "diana7g2".
 * @return the matching arm type.
 * @throw std::invalid_argument if robot_type is not a supported robot type. The message lists the
 *   supported robot types.
 */
franka::ArmType toArmType(const std::string& robot_type);

}  // namespace diana_hardware
