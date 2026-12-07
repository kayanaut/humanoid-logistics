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

#ifndef HL_GZ_PLUGINS__LOWCMD_SYSTEM_HPP_
#define HL_GZ_PLUGINS__LOWCMD_SYSTEM_HPP_

#include <map>
#include <memory>
#include <string>
#include <vector>

#include "gz_ros2_control/gz_system_interface.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"

namespace hl_gz_plugins
{

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

/**
 * hl_gz_lowcmd_system: a gz_ros2_control system that emulates the Unitree motor-level command
 * interface (rt/lowcmd) in Gazebo (ADR-4).
 *
 * Per joint it exports the command interfaces position, velocity, effort, kp, kd and the state
 * interfaces position, velocity, effort (the motor torque). write() is called by
 * gz_ros2_control at every physics step; it reads the joint state straight from Gazebo and
 * applies the PD law of compute_torque() as a joint force, so the motor loop runs at the physics
 * rate (1 kHz) regardless of the controller_manager rate. IMU sensors listed in the
 * <ros2_control> tag are exported like the stock GazeboSimSystem does.
 *
 * Statistics (read/write rates in simulated time, real-time factor, saturation) are published
 * on /hl/hal/stats and /diagnostics once per stats_period.
 */
class LowCmdSystem : public gz_ros2_control::GazeboSimSystemInterface
{
public:
  LowCmdSystem();
  ~LowCmdSystem() override;

  bool initSim(
    rclcpp::Node::SharedPtr & model_nh,
    std::map<std::string, gz::sim::Entity> & joints,
    const hardware_interface::HardwareInfo & hardware_info,
    gz::sim::EntityComponentManager & ecm,
    unsigned int update_rate) override;

  // The deprecated interface-export API is the one gz_ros2_control 1.2.x itself uses.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
  CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
#pragma GCC diagnostic pop

  hardware_interface::return_type perform_command_mode_switch(
    const std::vector<std::string> & start_interfaces,
    const std::vector<std::string> & stop_interfaces) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace hl_gz_plugins

#endif  // HL_GZ_PLUGINS__LOWCMD_SYSTEM_HPP_
