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

#include "hl_control/freeze_controller.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "hl_control/freeze_controller_parameters.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace hl_control
{

namespace
{
constexpr char kKp[] = "kp";
constexpr char kKd[] = "kd";
}  // namespace

FreezeController::FreezeController() = default;

FreezeController::~FreezeController() = default;

double FreezeController::ramp(double a)
{
  a = std::clamp(a, 0.0, 1.0);
  return a * a * (3.0 - 2.0 * a);
}

double FreezeController::ramp_rate(double a)
{
  if (a <= 0.0 || a >= 1.0) {
    return 0.0;
  }
  return 6.0 * a * (1.0 - a);
}

controller_interface::CallbackReturn FreezeController::on_init()
{
  try {
    param_listener_ = std::make_shared<hl_freeze_controller::ParamListener>(get_node());
    params_ = std::make_unique<hl_freeze_controller::Params>(param_listener_->get_params());
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "Parameter setup failed: %s", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn FreezeController::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  *params_ = param_listener_->get_params();
  const auto n = params_->joints.size();
  const auto logger = get_node()->get_logger();
  if (params_->kp.size() != params_->kd.size()) {
    RCLCPP_ERROR(logger, "kp and kd must both be empty or both have one value per joint");
    return controller_interface::CallbackReturn::ERROR;
  }
  if (!params_->kp.empty() && params_->kp.size() != n) {
    RCLCPP_ERROR(logger, "kp/kd have %zu values for %zu joints", params_->kp.size(), n);
    return controller_interface::CallbackReturn::ERROR;
  }
  if (!params_->target_positions.empty() && params_->target_positions.size() != n) {
    RCLCPP_ERROR(
      logger, "target_positions has %zu values for %zu joints",
      params_->target_positions.size(), n);
    return controller_interface::CallbackReturn::ERROR;
  }
  claim_gains_ = !params_->kp.empty();
  interfaces_per_joint_ = claim_gains_ ? 4 : 2;
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
FreezeController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & joint : params_->joints) {
    config.names.push_back(joint + "/" + hardware_interface::HW_IF_POSITION);
    config.names.push_back(joint + "/" + hardware_interface::HW_IF_VELOCITY);
    if (claim_gains_) {
      config.names.push_back(joint + "/" + kKp);
      config.names.push_back(joint + "/" + kKd);
    }
  }
  return config;
}

controller_interface::InterfaceConfiguration
FreezeController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & joint : params_->joints) {
    config.names.push_back(joint + "/" + hardware_interface::HW_IF_POSITION);
  }
  return config;
}

controller_interface::CallbackReturn FreezeController::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  const auto logger = get_node()->get_logger();
  const auto expected = command_interface_configuration().names;
  if (command_interfaces_.size() != expected.size() ||
    state_interfaces_.size() != params_->joints.size())
  {
    RCLCPP_ERROR(logger, "Unexpected number of loaned interfaces");
    return controller_interface::CallbackReturn::ERROR;
  }
  for (std::size_t i = 0; i < expected.size(); ++i) {
    if (command_interfaces_[i].get_name() != expected[i]) {
      RCLCPP_ERROR(
        logger, "Command interface %zu is %s, expected %s", i,
        command_interfaces_[i].get_name().c_str(), expected[i].c_str());
      return controller_interface::CallbackReturn::ERROR;
    }
  }

  start_.assign(params_->joints.size(), 0.0);
  std::size_t from_command = 0;
  for (std::size_t j = 0; j < params_->joints.size(); ++j) {
    const auto measured = state_interfaces_[j].get_optional();
    if (!measured.has_value() || !std::isfinite(*measured)) {
      RCLCPP_ERROR(logger, "No valid position for %s", params_->joints[j].c_str());
      return controller_interface::CallbackReturn::ERROR;
    }
    start_[j] = *measured;
    if (params_->bumpless_max_offset > 0.0) {
      const auto command = command_interfaces_[j * interfaces_per_joint_].get_optional();
      if (command.has_value() && std::isfinite(*command) &&
        std::abs(*command - *measured) <= params_->bumpless_max_offset)
      {
        start_[j] = *command;
        ++from_command;
      }
    }
  }
  target_ = params_->target_positions.empty() ? start_ : params_->target_positions;
  elapsed_ = 0.0;

  // Write the hold command right away so the hardware never sees a stale target.
  if (!write_commands(0.0, 0.0)) {
    RCLCPP_ERROR(logger, "Could not write the initial hold command");
    return controller_interface::CallbackReturn::ERROR;
  }
  RCLCPP_INFO(
    logger, "Holding %zu joints (%s; %zu start from the previous command)",
    params_->joints.size(),
    params_->target_positions.empty() ? "activation pose" : "ramp to target posture",
    from_command);
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn FreezeController::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type FreezeController::update(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
  elapsed_ += period.seconds();
  double a = 1.0;
  double rate = 0.0;
  if (params_->ramp_time > 0.0) {
    a = elapsed_ / params_->ramp_time;
    rate = ramp_rate(a) / params_->ramp_time;
  }
  if (!write_commands(ramp(a), rate)) {
    RCLCPP_WARN_THROTTLE(
      get_node()->get_logger(), *get_node()->get_clock(), 1000, "Command write failed");
  }
  return controller_interface::return_type::OK;
}

bool FreezeController::write_commands(double s, double s_rate)
{
  bool ok = true;
  for (std::size_t j = 0; j < params_->joints.size(); ++j) {
    const std::size_t base = j * interfaces_per_joint_;
    const double delta = target_[j] - start_[j];
    ok &= command_interfaces_[base].set_value(start_[j] + s * delta);
    ok &= command_interfaces_[base + 1].set_value(s_rate * delta);
    if (claim_gains_) {
      ok &= command_interfaces_[base + 2].set_value(params_->kp[j]);
      ok &= command_interfaces_[base + 3].set_value(params_->kd[j]);
    }
  }
  return ok;
}

}  // namespace hl_control

PLUGINLIB_EXPORT_CLASS(hl_control::FreezeController, controller_interface::ControllerInterface)
