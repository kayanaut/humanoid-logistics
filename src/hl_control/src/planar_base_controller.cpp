// Copyright 2026 The humanoid-logistics authors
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

#include "hl_control/planar_base_controller.hpp"

#include <array>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "hl_control/planar_base_controller_parameters.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace hl_control
{

namespace
{
constexpr char kBodyFrame[] = "base_footprint";

PlanarVector vector_of(const std::vector<double> & values)
{
  return {values[0], values[1], values[2]};
}
}  // namespace

PlanarBaseController::PlanarBaseController() = default;

PlanarBaseController::~PlanarBaseController() = default;

controller_interface::CallbackReturn PlanarBaseController::on_init()
{
  try {
    param_listener_ =
      std::make_shared<hl_planar_base_controller::ParamListener>(get_node());
    params_ =
      std::make_unique<hl_planar_base_controller::Params>(param_listener_->get_params());
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "Parameter setup failed: %s", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn PlanarBaseController::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  *params_ = param_listener_->get_params();
  limits_.velocity = vector_of(params_->max_velocity);
  limits_.acceleration = vector_of(params_->max_acceleration);
  limits_.stop_deceleration = vector_of(params_->stop_deceleration);
  max_lead_ = vector_of(params_->max_lead);

  command_sub_ = get_node()->create_subscription<geometry_msgs::msg::TwistStamped>(
    "/cmd_vel", rclcpp::QoS(1),
    [this](const geometry_msgs::msg::TwistStamped::SharedPtr message) {
      if (!message->header.frame_id.empty() && message->header.frame_id != kBodyFrame) {
        RCLCPP_WARN_THROTTLE(
          get_node()->get_logger(), *get_node()->get_clock(), 1000,
          "Ignoring a command in frame '%s': the base needs '%s'",
          message->header.frame_id.c_str(), kBodyFrame);
        return;
      }
      const auto & twist = message->twist;
      command_.writeFromNonRT(
        Command{{twist.linear.x, twist.linear.y, twist.angular.z}, ++received_});
    });
  estop_sub_ = get_node()->create_subscription<std_msgs::msg::Bool>(
    "/hl/safety/estop", rclcpp::QoS(1).reliable().transient_local(),
    [this](const std_msgs::msg::Bool::SharedPtr message) {estop_.store(message->data);});
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
PlanarBaseController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & joint : params_->joints) {
    config.names.push_back(joint + "/" + hardware_interface::HW_IF_POSITION);
    config.names.push_back(joint + "/" + hardware_interface::HW_IF_VELOCITY);
  }
  return config;
}

controller_interface::InterfaceConfiguration
PlanarBaseController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & joint : params_->joints) {
    config.names.push_back(joint + "/" + hardware_interface::HW_IF_POSITION);
  }
  return config;
}

controller_interface::CallbackReturn PlanarBaseController::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  const auto logger = get_node()->get_logger();
  if (command_interfaces_.size() != 6 || state_interfaces_.size() != 3) {
    RCLCPP_ERROR(logger, "Unexpected number of loaned interfaces");
    return controller_interface::CallbackReturn::ERROR;
  }
  PlanarVector measured;
  if (!read_pose(measured)) {
    RCLCPP_ERROR(logger, "The base joints have no valid positions");
    return controller_interface::CallbackReturn::ERROR;
  }
  motion_.reset(measured);
  // A command that arrived while the controller was inactive must not move the base.
  last_sequence_ = command_.readFromRT()->sequence;
  commanded_ = false;
  if (!write_references()) {
    RCLCPP_ERROR(logger, "Could not write the initial hold command");
    return controller_interface::CallbackReturn::ERROR;
  }
  RCLCPP_INFO(
    logger, "Base holds at x=%.3f m, y=%.3f m, yaw=%.3f rad", measured.x, measured.y,
    measured.yaw);
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn PlanarBaseController::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type PlanarBaseController::update(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  const Command command = *command_.readFromRT();
  if (command.sequence != last_sequence_) {
    last_sequence_ = command.sequence;
    last_command_time_ = time;
    commanded_ = true;
  }
  if (estop_.load() || (commanded_ &&
    (time - last_command_time_).seconds() > params_->command_timeout))
  {
    commanded_ = false;
  }
  PlanarVector measured;
  if (read_pose(measured) && motion_.hold_back(measured, max_lead_)) {
    RCLCPP_WARN_THROTTLE(
      get_node()->get_logger(), *get_node()->get_clock(), 1000,
      "The base does not follow: something blocks it at x=%.3f m, y=%.3f m, yaw=%.3f rad",
      measured.x, measured.y, measured.yaw);
  }
  motion_.step(command.velocity, limits_, !commanded_, period.seconds());
  if (!write_references()) {
    RCLCPP_WARN_THROTTLE(
      get_node()->get_logger(), *get_node()->get_clock(), 1000, "Command write failed");
  }
  return controller_interface::return_type::OK;
}

bool PlanarBaseController::read_pose(PlanarVector & pose) const
{
  std::array<double, 3> values{};
  for (std::size_t i = 0; i < values.size(); ++i) {
    const auto value = state_interfaces_[i].get_optional();
    if (!value.has_value() || !std::isfinite(*value)) {
      return false;
    }
    values[i] = *value;
  }
  pose = {values[0], values[1], values[2]};
  return true;
}

bool PlanarBaseController::write_references()
{
  const PlanarVector & pose = motion_.pose();
  const PlanarVector velocity = motion_.world_velocity();
  const std::array<double, 6> references{
    pose.x, velocity.x, pose.y, velocity.y, pose.yaw, velocity.yaw};
  bool ok = true;
  for (std::size_t i = 0; i < references.size(); ++i) {
    ok &= command_interfaces_[i].set_value(references[i]);
  }
  return ok;
}

}  // namespace hl_control

PLUGINLIB_EXPORT_CLASS(
  hl_control::PlanarBaseController, controller_interface::ControllerInterface)
