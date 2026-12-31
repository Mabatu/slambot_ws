// Copyright 2021 ros2_control Development Team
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

#include "slambot_serial/slambot_system.hpp"

#include <chrono>
#include <cmath>
#include <cstddef>
#include <iomanip>
#include <limits>
#include <memory>
#include <sstream>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"


namespace slambot_serial
{

  hardware_interface::CallbackReturn SlambotSystem::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (
    hardware_interface::SystemInterface::on_init(params) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  // at() throws if a parameter is missing or misspelt in the xacro
  try {
    const auto & p = info_.hardware_parameters;
    cfg_.device = p.at("device");
    cfg_.baud_rate = std::stoi(p.at("baud_rate"));
    cfg_.timeout_ms = std::stoi(p.at("timeout_ms"));
    cfg_.loop_rate = std::stod(p.at("loop_rate"));
    const int cpr = std::stoi(p.at("enc_counts_per_rev"));

    wheels_[0].setup(p.at("front_right_wheel_name"), cpr);
    wheels_[1].setup(p.at("back_right_wheel_name"), cpr);
    wheels_[2].setup(p.at("back_left_wheel_name"), cpr);
    wheels_[3].setup(p.at("front_left_wheel_name"), cpr);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(get_logger(), "Bad or missing hardware parameter: %s", e.what());
    return hardware_interface::CallbackReturn::ERROR;
  }

  for (const hardware_interface::ComponentInfo & joint : info_.joints)
  {
    // DiffBotSystem has exactly two states and one command interface on each joint
    if (joint.command_interfaces.size() != 1)
    {
      RCLCPP_FATAL(
        get_logger(), "Joint '%s' has %zu command interfaces found. 1 expected.",
        joint.name.c_str(), joint.command_interfaces.size());
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (joint.command_interfaces[0].name != hardware_interface::HW_IF_VELOCITY)
    {
      RCLCPP_FATAL(
        get_logger(), "Joint '%s' have %s command interfaces found. '%s' expected.",
        joint.name.c_str(), joint.command_interfaces[0].name.c_str(),
        hardware_interface::HW_IF_VELOCITY);
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (joint.state_interfaces.size() != 2)
    {
      RCLCPP_FATAL(
        get_logger(), "Joint '%s' has %zu state interface. 2 expected.", joint.name.c_str(),
        joint.state_interfaces.size());
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (joint.state_interfaces[0].name != hardware_interface::HW_IF_POSITION)
    {
      RCLCPP_FATAL(
        get_logger(), "Joint '%s' have '%s' as first state interface. '%s' expected.",
        joint.name.c_str(), joint.state_interfaces[0].name.c_str(),
        hardware_interface::HW_IF_POSITION);
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (joint.state_interfaces[1].name != hardware_interface::HW_IF_VELOCITY)
    {
      RCLCPP_FATAL(
        get_logger(), "Joint '%s' have '%s' as second state interface. '%s' expected.",
        joint.name.c_str(), joint.state_interfaces[1].name.c_str(),
        hardware_interface::HW_IF_VELOCITY);
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn SlambotSystem::on_configure(const rclcpp_lifecycle::State &)
{
  try {
    if (comms_.connected()) {
      comms_.disconnect();
    }
    comms_.connect(cfg_.device, cfg_.baud_rate, cfg_.timeout_ms);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(get_logger(), "Cannot open %s: %s", cfg_.device.c_str(), e.what());
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (!comms_.reset_encoders()) {
    RCLCPP_WARN(get_logger(), "No reply from the STM32 to 'r'");
  }
  for (auto & wheel : wheels_) {
    wheel.enc = 0;
    wheel.pos = 0.0;
    set_state(wheel.name + "/" + hardware_interface::HW_IF_POSITION, 0.0);
    set_state(wheel.name + "/" + hardware_interface::HW_IF_VELOCITY, 0.0);
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn SlambotSystem::on_cleanup(const rclcpp_lifecycle::State &)
{
  if (comms_.connected()) {
    comms_.disconnect();
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn SlambotSystem::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (!comms_.connected()) {
    return hardware_interface::CallbackReturn::ERROR;
  }
  for (const auto & wheel : wheels_) {
    set_command(wheel.name + "/" + hardware_interface::HW_IF_VELOCITY, 0.0);
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn SlambotSystem::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (comms_.connected()) {
    comms_.set_motor_values(0, 0, 0, 0);
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type SlambotSystem::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
  if (!comms_.connected()) {
    return hardware_interface::return_type::ERROR;
  }
  std::array<int, 4> counts{};
  if (!comms_.read_encoder_values(counts)) {
    RCLCPP_WARN(get_logger(), "No valid encoder reply from the STM32");
    return hardware_interface::return_type::OK;
  }
  const double dt = period.seconds();
  for (std::size_t i = 0; i < wheels_.size(); ++i) {
    Wheel & wheel = wheels_[i];
    const double previous = wheel.pos;
    wheel.enc = counts[i];
    wheel.pos = wheel.calc_enc_angle();
    const double vel = dt > 0.0 ? (wheel.pos - previous) / dt : 0.0;
    set_state(wheel.name + "/" + hardware_interface::HW_IF_POSITION, wheel.pos);
    set_state(wheel.name + "/" + hardware_interface::HW_IF_VELOCITY, vel);
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type slambot_serial::SlambotSystem::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
if (!comms_.connected()) {
    return hardware_interface::return_type::ERROR;
  }

  std::array<int, 4> target{};
  for (std::size_t i = 0; i < wheels_.size(); ++i) {
    const Wheel & wheel = wheels_[i];
    // rad/s -> encoder counts per control loop
    const double cmd = get_command(wheel.name + "/" + hardware_interface::HW_IF_VELOCITY);
    target[i] = std::isfinite(cmd) ?
      static_cast<int>(std::lround(cmd / wheel.rads_per_count / cfg_.loop_rate)) : 0;
  }
  comms_.set_motor_values(target[0], target[1], target[2], target[3]);
  return hardware_interface::return_type::OK;
}

}  // namespace slambot_serial

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  slambot_serial::SlambotSystem, hardware_interface::SystemInterface)