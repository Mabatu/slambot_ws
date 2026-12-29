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

#include "ros2_control_demo_example_2/diffbot_system.hpp"

#include <chrono>
#include <cmath>
#include <cstddef>
#include <iomanip>
#include <limits>
#include <memory>
#include <sstream>
#include <vector>

#include "hardware_interface/lexical_casts.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"


namespace ros2_control_demo_example_2
{
hardware_interface::CallbackReturn DiffBotSystemHardware::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (
    hardware_interface::SystemInterface::on_init(params) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

cfg_.front_right_wheel_name = info_.hardware_parameters["front_right_wheel_name"];
cfg_.back_right_wheel_name = info_.hardware_parameters["back_right_wheel_name"];
cfg_.back_left_wheel_name = info_.hardware_parameters["back_left_wheel_name"];
cfg_.front_left_wheel_name = info_.hardware_parameters["front_left_wheel_nam"];
cfg_.loop_rate =  hardware_interface::stof(info_.hardware_parameters["loop_rate "]);
cfg_.devices = info_.hardware_parameters["devices"];
cfg_.baud_rate = hardware_interface::stoi(info_.hardware_parameters["baud_rate"]);
cfg_.timeout_ms = hardware_interface::stoi(info_.hardware_parameters["timeout_ms"]);
cfg_.enc_counts_per_rev = hardware_interface::stoi(info_.hardware_parameters["enc_counts_per_rev"]);

wheel_fr_.setup(cfg_.front_right_wheel_name, cfg_.enc_counts_per_rev);
wheel_br_.setup(cfg_.back_right_wheel_name, cfg_.enc_counts_per_rev);
wheel_bl_.setup(cfg_.back_left_wheel_name, cfg_.enc_counts_per_rev);
wheel_fl_.setup(cfg_.front_left_wheel_name cfg_.enc_counts_per_rev);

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

hardware_interface::CallbackReturn DiffBotSystemHardware::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  // BEGIN: This part here is for exemplary purposes - Please do not copy to your production code
  RCLCPP_INFO(get_logger(), "Configuring ...please wait...");

  for (int i = 0; i < hw_start_sec_; i++)
  {
    rclcpp::sleep_for(std::chrono::seconds(1));
    RCLCPP_INFO(get_logger(), "%.1f seconds left...", hw_start_sec_ - i);
  }
  // END: This part here is for exemplary purposes - Please do not copy to your production code

  // reset values always when configuring hardware
  for (const auto & [name, descr] : joint_state_interfaces_)
  {
    set_state(name, 0.0);
  }
  for (const auto & [name, descr] : joint_command_interfaces_)
  {
    set_command(name, 0.0);
  }
  RCLCPP_INFO(get_logger(), "Successfully configured!");

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DiffBotSystemHardware::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(get_logger(), "Activating ...please wait...");
  comms_.connect(cfg_.devices, cfg_.baud_rate, cfg_.timeout_ms);
  RCLCPP_INFO(get_logger(), "Successfully activated!");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DiffBotSystemHardware::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(get_logger(), "Deactivating ...please wait...");
  //comms_.disconnect();
  RCLCPP_INFO(get_logger(), "Successfully deactivated!");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type DiffBotSystemHardware::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
  comms_.read_encoder_values(wheel_fr_.enc, wheel_br_.enc, wheel_bl_.enc, wheel_fl_.enc);

  double delta_seconds = period.seconds();

  double pos_prev = wheel_fr_.pos;
  wheel_fr_.pos = wheel_fr_.calc_enc_angle();
  wheel_fr_.vel = (wheel_fr_.pos - pos_prev) / delta_seconds;

  set_state(wheel_fr_.name + "/" + hardware_interface::HW_IF_POSITION, wheel_fr_.pos);
  set_state(wheel_fr_.name + "/" + hardware_interface::HW_IF_VELOCITY, wheel_fr_.vel);

  pos_prev = wheel_br_.pos;
  wheel_br_.pos = wheel_br_.calc_enc_angle();
  wheel_br_.vel = (wheel_br_.pos - pos_prev) / delta_seconds;

  set_state(wheel_br_.name + "/" + hardware_interface::HW_IF_POSITION, wheel_br_.pos);
  set_state(wheel_br_.name + "/" + hardware_interface::HW_IF_VELOCITY, wheel_br_.vel);

  pos_prev = wheel_bl_.pos;
  wheel_bl_.pos = wheel_bl_.calc_enc_angle();
  wheel_bl_.vel = (wheel_bl_.pos - pos_prev) / delta_seconds;

  set_state(wheel_bl_.name + "/" + hardware_interface::HW_IF_POSITION, wheel_bl_.pos);
  set_state(wheel_bl_.name + "/" + hardware_interface::HW_IF_VELOCITY, wheel_bl_.vel);

  pos_prev = wheel_fl_.pos;
  wheel_fl_.pos = wheel_fl_.calc_enc_angle();
  wheel_fl_.vel = (wheel_fl_.pos - pos_prev) / delta_seconds;

  set_state(wheel_fl_.name + "/" + hardware_interface::HW_IF_POSITION, wheel_fl_.pos);
  set_state(wheel_fl_.name + "/" + hardware_interface::HW_IF_VELOCITY, wheel_fl_.vel);
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type ros2_control_demo_example_2::DiffBotSystemHardware::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  wheel_fr_.cmd = get_command(wheel_fr_.name + "/" + hardware_interface::HW_IF_VELOCITY);
  wheel_br_.cmd = get_command(wheel_br_.name + "/" + hardware_interface::HW_IF_VELOCITY);
  wheel_bl_.cmd = get_command(wheel_bl_.name + "/" + hardware_interface::HW_IF_VELOCITY);
  wheel_fl_.cmd = get_command(wheel_fl_.name + "/" + hardware_interface::HW_IF_VELOCITY);

  int motor_fr_counts_per_loop = wheel_fr_.cmd/ wheel_fr_.radius /cfg_.loop_rate;
  int motor_br_counts_per_loop = wheel_br_.cmd/ wheel_br_.radius /cfg_.loop_rate;
  int motor_bl_counts_per_loop = wheel_bl_.cmd/ wheel_bl_.radius /cfg_.loop_rate;
  int motor_fl_counts_per_loop = wheel_fl_.cmd/ wheel_fl_.radius /cfg_.loop_rate;
  comms_.set_motor_values(motor_fr_counts_per_loop, motor_br_counts_per_loop, motor_bl_counts_per_loop, motor_fl_counts_per_loop);
  return hardware_interface::return_type::OK;
}

}  // namespace ros2_control_demo_example_2

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  ros2_control_demo_example_2::DiffBotSystemHardware, hardware_interface::SystemInterface)