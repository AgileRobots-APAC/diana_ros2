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

#include <diana_example_controllers/diana/gravity_compensation_example_controller.hpp>

#include <exception>
#include <tinyxml2.h>
#include <string>

namespace diana_example_controllers {

controller_interface::InterfaceConfiguration
GravityCompensationExampleController::command_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

  for (int i = 1; i <= num_joints; ++i) {
    config.names.push_back(arm_prefix_ + robot_type_ + "_joint" + std::to_string(i) + "/effort");
  }
  return config;
}

controller_interface::InterfaceConfiguration
GravityCompensationExampleController::state_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  auto ft_interface_names = force_torque_sensor_->get_state_interface_names();
  config.names.insert(config.names.end(), ft_interface_names.begin(), ft_interface_names.end());
  return config;
}

controller_interface::return_type GravityCompensationExampleController::update(
    const rclcpp::Time& /*time*/,
    const rclcpp::Duration& /*period*/) {
  for (auto& command_interface : command_interfaces_) {
    if (!command_interface.set_value(0.)) {
      return controller_interface::return_type::ERROR;
    }
  }

  constexpr size_t kLogEveryN = 1000;
  if (++log_counter_ >= kLogEveryN) {
    log_counter_ = 0;
    geometry_msgs::msg::Wrench wrench;
    force_torque_sensor_->get_values_as_message(wrench);
    RCLCPP_INFO(get_node()->get_logger(),
                "External wrench (stiffness frame): F=[%.2f, %.2f, %.2f] T=[%.2f, %.2f, %.2f]",
                wrench.force.x, wrench.force.y, wrench.force.z, wrench.torque.x, wrench.torque.y,
                wrench.torque.z);
  }

  return controller_interface::return_type::OK;
}

CallbackReturn GravityCompensationExampleController::on_configure(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  // The manager already supplies the expanded URDF when loading the controller.
  // Resolve the single-arm hardware identity from that description, not a
  // hard-coded model or another node's parameter service.
  tinyxml2::XMLDocument doc;
  if (doc.Parse(get_robot_description().c_str()) != tinyxml2::XML_SUCCESS) {
    RCLCPP_ERROR(get_node()->get_logger(), "Cannot parse robot_description");
    return CallbackReturn::FAILURE;
  }
  const auto* robot = doc.FirstChildElement("robot");
  const auto* control = robot ? robot->FirstChildElement("ros2_control") : nullptr;
  if (!control || control->NextSiblingElement("ros2_control")) {
    RCLCPP_ERROR(get_node()->get_logger(), "Expected one single-arm ros2_control component");
    return CallbackReturn::FAILURE;
  }
  const auto* hardware = control->FirstChildElement("hardware");
  std::string description_type;
  std::string description_prefix;
  if (hardware) {
    for (auto* param = hardware->FirstChildElement("param"); param;
         param = param->NextSiblingElement("param")) {
      const char* name = param->Attribute("name");
      const char* value = param->GetText();
      if (name && value) {
        if (std::string(name) == "robot_type") {
          description_type = value;
        } else if (std::string(name) == "prefix") {
          description_prefix = value;
        }
      }
    }
  }
  if (description_type != "diana3" && description_type != "diana7" &&
      description_type != "diana7g2") {
    RCLCPP_ERROR(get_node()->get_logger(), "Unsupported single-arm robot_type: '%s'",
                 description_type.c_str());
    return CallbackReturn::FAILURE;
  }

  const auto configured_type = get_node()->get_parameter("robot_type").as_string();
  const auto configured_prefix = get_node()->get_parameter("arm_prefix").as_string();
  if ((!configured_type.empty() && configured_type != description_type) ||
      (!configured_prefix.empty() && configured_prefix + "_" != description_prefix)) {
    RCLCPP_ERROR(get_node()->get_logger(),
                 "robot_type or arm_prefix does not match robot_description (%s%s)",
                 description_prefix.c_str(), description_type.c_str());
    return CallbackReturn::FAILURE;
  }
  robot_type_ = description_type;
  arm_prefix_ = description_prefix;

  force_torque_sensor_ =
      std::make_unique<semantic_components::ForceTorqueSensor>(arm_prefix_ + robot_type_ + "_tcp");

  return CallbackReturn::SUCCESS;
}

CallbackReturn GravityCompensationExampleController::on_activate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  force_torque_sensor_->assign_loaned_state_interfaces(state_interfaces_);
  return CallbackReturn::SUCCESS;
}

CallbackReturn GravityCompensationExampleController::on_deactivate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  force_torque_sensor_->release_interfaces();
  return CallbackReturn::SUCCESS;
}

CallbackReturn GravityCompensationExampleController::on_init() {
  try {
    auto_declare<std::string>("robot_type", "");
    auto_declare<std::string>("arm_prefix", "");
  } catch (const std::exception& e) {
    fprintf(stderr, "Exception thrown during init stage with message: %s \n", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}
}  // namespace diana_example_controllers
#include "pluginlib/class_list_macros.hpp"
// NOLINTNEXTLINE
PLUGINLIB_EXPORT_CLASS(diana_example_controllers::GravityCompensationExampleController,
                       controller_interface::ControllerInterface)
