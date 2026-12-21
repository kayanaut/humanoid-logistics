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

#ifndef HL_CONTROL__PLANAR_BASE_CONTROLLER_HPP_
#define HL_CONTROL__PLANAR_BASE_CONTROLLER_HPP_

#include <atomic>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "hl_control/planar_base_motion.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "std_msgs/msg/bool.hpp"

namespace hl_planar_base_controller
{
class ParamListener;
struct Params;
}  // namespace hl_planar_base_controller

namespace hl_control
{

/**
 * Drives the kinematic base of locomotion mode L1: /cmd_vel moves three virtual joints.
 *
 * It stands in for walking (architecture §5.1), so it limits speed and acceleration to a
 * walking-like envelope. The base stops by itself when commands stop arriving, and while the
 * safety supervisor holds the E-stop. It follows no command that arrived before the reset.
 * An obstacle holds the base back: the reference waits for the base, which bounds the push.
 */
class PlanarBaseController : public controller_interface::ControllerInterface
{
public:
  PlanarBaseController();
  ~PlanarBaseController() override;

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

private:
  struct Command
  {
    PlanarVector velocity;
    std::uint64_t sequence = 0;
  };

  /// Read the virtual joints; returns false when a value is missing or not finite.
  bool read_pose(PlanarVector & pose) const;
  bool write_references();

  std::shared_ptr<hl_planar_base_controller::ParamListener> param_listener_;
  std::unique_ptr<hl_planar_base_controller::Params> params_;
  PlanarLimits limits_;
  PlanarVector max_lead_;
  PlanarBaseMotion motion_;

  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr command_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  realtime_tools::RealtimeBuffer<Command> command_;
  std::atomic<std::uint64_t> received_{0};
  std::atomic<bool> estop_{false};

  // Owned by update().
  std::uint64_t last_sequence_ = 0;
  rclcpp::Time last_command_time_;
  bool commanded_ = false;
};

}  // namespace hl_control

#endif  // HL_CONTROL__PLANAR_BASE_CONTROLLER_HPP_
