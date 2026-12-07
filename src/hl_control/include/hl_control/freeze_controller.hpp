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

#ifndef HL_CONTROL__FREEZE_CONTROLLER_HPP_
#define HL_CONTROL__FREEZE_CONTROLLER_HPP_

#include <memory>
#include <string>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace hl_freeze_controller
{
class ParamListener;
struct Params;
}  // namespace hl_freeze_controller

namespace hl_control
{

/**
 * Holds a set of joints still: the owner of every joint that no skill or policy is driving
 * (architecture §6.3, "one owner per joint").
 *
 * On activation it reads the joint positions and holds them (q* = activation pose, dq* = 0), or
 * moves smoothly to target_positions over ramp_time. It claims position and velocity, plus kp and
 * kd when gains are configured; otherwise the motor-level HAL applies its default gains.
 */
class FreezeController : public controller_interface::ControllerInterface
{
public:
  FreezeController();
  ~FreezeController() override;

  controller_interface::CallbackReturn on_init() override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::return_type update(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  /// Smooth 0..1 ramp profile s(a) = 3 a^2 - 2 a^3 and its derivative ds/da.
  static double ramp(double a);
  static double ramp_rate(double a);

private:
  bool write_commands(double s, double s_rate);

  std::shared_ptr<hl_freeze_controller::ParamListener> param_listener_;
  std::unique_ptr<hl_freeze_controller::Params> params_;
  bool claim_gains_ = false;
  std::size_t interfaces_per_joint_ = 2;
  std::vector<double> start_;
  std::vector<double> target_;
  double elapsed_ = 0.0;
};

}  // namespace hl_control

#endif  // HL_CONTROL__FREEZE_CONTROLLER_HPP_
