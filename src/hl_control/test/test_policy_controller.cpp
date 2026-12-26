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

// Unit test of hl_control/PolicyController against in-memory command and state interfaces.
// It loads the pinned policy bundle that the build downloads.

#include <gtest/gtest.h>

#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "controller_interface/controller_interface_params.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "hl_control/policy_controller.hpp"
#include "rclcpp/rclcpp.hpp"

namespace
{

using controller_interface::CallbackReturn;

hardware_interface::InterfaceDescription description(
  const std::string & full_name, const std::string & initial)
{
  const auto slash = full_name.rfind('/');
  hardware_interface::InterfaceInfo info;
  info.name = full_name.substr(slash + 1);
  info.initial_value = initial;
  return hardware_interface::InterfaceDescription(full_name.substr(0, slash), info);
}

// Activation records the posture the controller holds while it blends in, and on an E-stop.
TEST(PolicyController, HoldsTheMeasuredPositionOfEachControlledJoint)
{
  rclcpp::init(0, nullptr);
  auto controller = std::make_unique<hl_control::PolicyController>();
  controller_interface::ControllerInterfaceParams params;
  params.controller_name = "policy";
  params.update_rate = 500;
  params.controller_manager_update_rate = 500;
  params.node_options = controller->define_custom_node_options();
  params.node_options.parameter_overrides(
    {rclcpp::Parameter("policy_yaml", HL_POLICY_YAML),
      rclcpp::Parameter("fallback_kp", std::vector<double>(14, 1.0)),
      rclcpp::Parameter("fallback_kd", std::vector<double>(14, 1.0))});
  ASSERT_EQ(controller->init(params), controller_interface::return_type::OK);
  ASSERT_EQ(controller->on_configure(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);

  // Every state gets its own value, so a joint that reads the wrong one is found.
  std::map<std::string, double> measured;
  std::vector<hardware_interface::StateInterface::SharedPtr> state_handles;
  std::vector<hardware_interface::LoanedStateInterface> states;
  for (const auto & name : controller->state_interface_configuration().names) {
    measured[name] = 0.01 * static_cast<double>(state_handles.size() + 1);
    state_handles.push_back(std::make_shared<hardware_interface::StateInterface>(
        description(name, std::to_string(measured[name]))));
    states.emplace_back(state_handles.back());
  }
  std::map<std::string, hardware_interface::CommandInterface::SharedPtr> command_handles;
  std::vector<hardware_interface::LoanedCommandInterface> commands;
  for (const auto & name : controller->command_interface_configuration().names) {
    command_handles[name] = std::make_shared<hardware_interface::CommandInterface>(
      description(name, ""));  // no initial value: the command starts as NaN
    commands.emplace_back(command_handles[name], nullptr);
  }
  controller->assign_interfaces(std::move(commands), std::move(states));

  ASSERT_EQ(controller->on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
  int positions = 0;
  for (const auto & [name, handle] : command_handles) {
    const std::string suffix = "/position";
    if (name.size() > suffix.size() &&
      name.compare(name.size() - suffix.size(), suffix.size(), suffix) == 0)
    {
      ++positions;
      EXPECT_NEAR(handle->get_optional<double>().value(), measured.at(name), 1e-5) << name;
    }
  }
  EXPECT_EQ(positions, 14);
  controller.reset();
  rclcpp::shutdown();
}

}  // namespace
