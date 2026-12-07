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

// Unit tests of hl_control/FreezeController against in-memory command and state interfaces.

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "controller_interface/controller_interface_params.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "hl_control/freeze_controller.hpp"
#include "rclcpp/rclcpp.hpp"

namespace
{

using controller_interface::CallbackReturn;
using hl_control::FreezeController;

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kTol = 1e-9;

hardware_interface::InterfaceDescription description(
  const std::string & joint, const std::string & name, double initial)
{
  hardware_interface::InterfaceInfo info;
  info.name = name;
  if (std::isfinite(initial)) {
    info.initial_value = std::to_string(initial);
  }
  return hardware_interface::InterfaceDescription(joint, info);
}

class FreezeControllerTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override {controller_ = std::make_unique<FreezeController>();}

  void TearDown() override {controller_.reset();}

  controller_interface::return_type init(std::vector<rclcpp::Parameter> parameters)
  {
    controller_interface::ControllerInterfaceParams params;
    params.controller_name = "freeze";
    params.update_rate = 500;
    params.controller_manager_update_rate = 500;
    params.node_options = controller_->define_custom_node_options();
    params.node_options.parameter_overrides(parameters);
    return controller_->init(params);
  }

  // Creates the hardware side for joints with the given measured positions and position
  // commands, and loans the interfaces in the order the controller asks for.
  void make_interfaces(
    const std::vector<double> & measured, const std::vector<double> & commanded, bool gains)
  {
    std::vector<hardware_interface::LoanedCommandInterface> commands;
    std::vector<hardware_interface::LoanedStateInterface> states;
    for (std::size_t j = 0; j < joints_.size(); ++j) {
      auto state = std::make_shared<hardware_interface::StateInterface>(
        description(joints_[j], "position", measured[j]));
      state_handles_.push_back(state);
      states.emplace_back(state);
      std::vector<std::pair<std::string, double>> names = {
        {"position", commanded[j]}, {"velocity", kNaN}};
      if (gains) {
        names.push_back({"kp", kNaN});
        names.push_back({"kd", kNaN});
      }
      for (const auto & [name, initial] : names) {
        auto command = std::make_shared<hardware_interface::CommandInterface>(
          description(joints_[j], name, initial));
        command_handles_.push_back(command);
        commands.emplace_back(command, nullptr);
      }
    }
    controller_->assign_interfaces(std::move(commands), std::move(states));
  }

  double command(std::size_t joint, std::size_t interface, std::size_t per_joint = 2) const
  {
    return command_handles_[joint * per_joint + interface]->get_optional<double>().value();
  }

  CallbackReturn configure() {return controller_->on_configure(rclcpp_lifecycle::State());}
  CallbackReturn activate() {return controller_->on_activate(rclcpp_lifecycle::State());}

  void update(double period)
  {
    ASSERT_EQ(
      controller_->update(rclcpp::Time(0), rclcpp::Duration::from_seconds(period)),
      controller_interface::return_type::OK);
  }

  const std::vector<std::string> joints_ = {"joint_a", "joint_b"};
  std::unique_ptr<FreezeController> controller_;
  std::vector<hardware_interface::StateInterface::SharedPtr> state_handles_;
  std::vector<hardware_interface::CommandInterface::SharedPtr> command_handles_;
};

TEST(FreezeRamp, IsSmoothAndMonotonic)
{
  EXPECT_DOUBLE_EQ(FreezeController::ramp(0.0), 0.0);
  EXPECT_DOUBLE_EQ(FreezeController::ramp(0.5), 0.5);
  EXPECT_DOUBLE_EQ(FreezeController::ramp(1.0), 1.0);
  EXPECT_DOUBLE_EQ(FreezeController::ramp(-1.0), 0.0);
  EXPECT_DOUBLE_EQ(FreezeController::ramp(2.0), 1.0);
  EXPECT_DOUBLE_EQ(FreezeController::ramp_rate(0.0), 0.0);
  EXPECT_DOUBLE_EQ(FreezeController::ramp_rate(1.0), 0.0);
  EXPECT_DOUBLE_EQ(FreezeController::ramp_rate(0.5), 1.5);
  // ramp_rate is the derivative of ramp.
  double previous = 0.0;
  for (int i = 1; i <= 100; ++i) {
    const double a = i / 100.0;
    const double h = 1e-6;
    EXPECT_GE(FreezeController::ramp(a), previous);
    previous = FreezeController::ramp(a);
    if (a < 1.0) {
      const double numeric = (FreezeController::ramp(a + h) - FreezeController::ramp(a - h)) /
        (2 * h);
      EXPECT_NEAR(FreezeController::ramp_rate(a), numeric, 1e-6);
    }
  }
}

TEST_F(FreezeControllerTest, InitFailsWithoutJoints)
{
  EXPECT_EQ(init({}), controller_interface::return_type::ERROR);
}

TEST_F(FreezeControllerTest, ConfigureRejectsInconsistentParameters)
{
  ASSERT_EQ(
    init({rclcpp::Parameter("joints", joints_), rclcpp::Parameter("kp", std::vector<double>{1.0})}),
    controller_interface::return_type::OK);
  EXPECT_EQ(configure(), CallbackReturn::ERROR);  // kp without kd

  controller_ = std::make_unique<FreezeController>();
  ASSERT_EQ(
    init({rclcpp::Parameter("joints", joints_),
      rclcpp::Parameter("kp", std::vector<double>{1.0}),
      rclcpp::Parameter("kd", std::vector<double>{1.0})}),
    controller_interface::return_type::OK);
  EXPECT_EQ(configure(), CallbackReturn::ERROR);  // one gain for two joints

  controller_ = std::make_unique<FreezeController>();
  ASSERT_EQ(
    init({rclcpp::Parameter("joints", joints_),
      rclcpp::Parameter("target_positions", std::vector<double>{0.0, 0.0, 0.0})}),
    controller_interface::return_type::OK);
  EXPECT_EQ(configure(), CallbackReturn::ERROR);
}

TEST_F(FreezeControllerTest, ClaimsPositionAndVelocityWithoutGains)
{
  ASSERT_EQ(init({rclcpp::Parameter("joints", joints_)}), controller_interface::return_type::OK);
  ASSERT_EQ(configure(), CallbackReturn::SUCCESS);
  const auto commands = controller_->command_interface_configuration();
  EXPECT_EQ(commands.type, controller_interface::interface_configuration_type::INDIVIDUAL);
  EXPECT_EQ(
    commands.names, (std::vector<std::string>{
      "joint_a/position", "joint_a/velocity", "joint_b/position", "joint_b/velocity"}));
  EXPECT_EQ(
    controller_->state_interface_configuration().names,
    (std::vector<std::string>{"joint_a/position", "joint_b/position"}));
}

TEST_F(FreezeControllerTest, ClaimsGainsWhenGiven)
{
  ASSERT_EQ(
    init({rclcpp::Parameter("joints", joints_),
      rclcpp::Parameter("kp", std::vector<double>{50.0, 60.0}),
      rclcpp::Parameter("kd", std::vector<double>{1.0, 2.0})}),
    controller_interface::return_type::OK);
  ASSERT_EQ(configure(), CallbackReturn::SUCCESS);
  EXPECT_EQ(
    controller_->command_interface_configuration().names, (std::vector<std::string>{
      "joint_a/position", "joint_a/velocity", "joint_a/kp", "joint_a/kd",
      "joint_b/position", "joint_b/velocity", "joint_b/kp", "joint_b/kd"}));

  make_interfaces({0.1, -0.2}, {kNaN, kNaN}, true);
  ASSERT_EQ(activate(), CallbackReturn::SUCCESS);
  update(0.002);
  EXPECT_NEAR(command(0, 2, 4), 50.0, kTol);
  EXPECT_NEAR(command(0, 3, 4), 1.0, kTol);
  EXPECT_NEAR(command(1, 2, 4), 60.0, kTol);
  EXPECT_NEAR(command(1, 3, 4), 2.0, kTol);
  EXPECT_NEAR(command(1, 0, 4), -0.2, kTol);
}

TEST_F(FreezeControllerTest, HoldsMeasuredPoseWithoutPreviousCommand)
{
  ASSERT_EQ(init({rclcpp::Parameter("joints", joints_)}), controller_interface::return_type::OK);
  ASSERT_EQ(configure(), CallbackReturn::SUCCESS);
  make_interfaces({0.1, -0.2}, {kNaN, kNaN}, false);
  ASSERT_EQ(activate(), CallbackReturn::SUCCESS);
  // The hold command is written during activation, before the first update.
  EXPECT_NEAR(command(0, 0), 0.1, kTol);
  EXPECT_NEAR(command(1, 0), -0.2, kTol);
  for (int i = 0; i < 1000; ++i) {
    update(0.002);
  }
  EXPECT_NEAR(command(0, 0), 0.1, kTol);
  EXPECT_NEAR(command(1, 0), -0.2, kTol);
  EXPECT_NEAR(command(0, 1), 0.0, kTol);
  EXPECT_NEAR(command(1, 1), 0.0, kTol);
}

TEST_F(FreezeControllerTest, BumplessTransferKeepsNearbyPreviousCommand)
{
  ASSERT_EQ(init({rclcpp::Parameter("joints", joints_)}), controller_interface::return_type::OK);
  ASSERT_EQ(configure(), CallbackReturn::SUCCESS);
  // joint_a: previous command 0.05 rad from the sagged measurement -> keep the command.
  // joint_b: previous command 0.5 rad away (a diverged owner) -> hold the measured pose.
  make_interfaces({0.1, -0.2}, {0.15, 0.3}, false);
  ASSERT_EQ(activate(), CallbackReturn::SUCCESS);
  update(0.002);
  EXPECT_NEAR(command(0, 0), 0.15, kTol);
  EXPECT_NEAR(command(1, 0), -0.2, kTol);
}

TEST_F(FreezeControllerTest, BumplessTransferCanBeDisabled)
{
  ASSERT_EQ(
    init({rclcpp::Parameter("joints", joints_), rclcpp::Parameter("bumpless_max_offset", 0.0)}),
    controller_interface::return_type::OK);
  ASSERT_EQ(configure(), CallbackReturn::SUCCESS);
  make_interfaces({0.1, -0.2}, {0.15, -0.25}, false);
  ASSERT_EQ(activate(), CallbackReturn::SUCCESS);
  update(0.002);
  EXPECT_NEAR(command(0, 0), 0.1, kTol);
  EXPECT_NEAR(command(1, 0), -0.2, kTol);
}

TEST_F(FreezeControllerTest, RampsToTargetPosture)
{
  ASSERT_EQ(
    init({rclcpp::Parameter("joints", joints_),
      rclcpp::Parameter("target_positions", std::vector<double>{0.5, -0.6}),
      rclcpp::Parameter("ramp_time", 1.0),
      rclcpp::Parameter("bumpless_max_offset", 0.0)}),
    controller_interface::return_type::OK);
  ASSERT_EQ(configure(), CallbackReturn::SUCCESS);
  make_interfaces({0.1, -0.2}, {kNaN, kNaN}, false);
  ASSERT_EQ(activate(), CallbackReturn::SUCCESS);
  EXPECT_NEAR(command(0, 0), 0.1, kTol);
  EXPECT_NEAR(command(0, 1), 0.0, kTol);

  update(0.5);  // half way: the smoothstep is at 0.5 with its peak rate 1.5 / ramp_time
  EXPECT_NEAR(command(0, 0), 0.3, kTol);
  EXPECT_NEAR(command(1, 0), -0.4, kTol);
  EXPECT_NEAR(command(0, 1), 1.5 * 0.4, kTol);
  EXPECT_NEAR(command(1, 1), -1.5 * 0.4, kTol);

  update(0.5);  // done
  EXPECT_NEAR(command(0, 0), 0.5, kTol);
  EXPECT_NEAR(command(1, 0), -0.6, kTol);
  EXPECT_NEAR(command(0, 1), 0.0, kTol);

  update(3.0);  // and holds
  EXPECT_NEAR(command(0, 0), 0.5, kTol);
  EXPECT_NEAR(command(1, 1), 0.0, kTol);
}

TEST_F(FreezeControllerTest, ZeroRampTimeJumpsToTarget)
{
  ASSERT_EQ(
    init({rclcpp::Parameter("joints", joints_),
      rclcpp::Parameter("target_positions", std::vector<double>{0.5, -0.6}),
      rclcpp::Parameter("ramp_time", 0.0)}),
    controller_interface::return_type::OK);
  ASSERT_EQ(configure(), CallbackReturn::SUCCESS);
  make_interfaces({0.1, -0.2}, {kNaN, kNaN}, false);
  ASSERT_EQ(activate(), CallbackReturn::SUCCESS);
  update(0.002);
  EXPECT_NEAR(command(0, 0), 0.5, kTol);
  EXPECT_NEAR(command(1, 0), -0.6, kTol);
  EXPECT_NEAR(command(0, 1), 0.0, kTol);
}

TEST_F(FreezeControllerTest, ActivationFailsWithoutValidPosition)
{
  ASSERT_EQ(init({rclcpp::Parameter("joints", joints_)}), controller_interface::return_type::OK);
  ASSERT_EQ(configure(), CallbackReturn::SUCCESS);
  make_interfaces({0.1, kNaN}, {kNaN, kNaN}, false);
  EXPECT_EQ(activate(), CallbackReturn::ERROR);
}

TEST_F(FreezeControllerTest, ActivationFailsWithMissingInterfaces)
{
  ASSERT_EQ(
    init({rclcpp::Parameter("joints", joints_),
      rclcpp::Parameter("kp", std::vector<double>{50.0, 60.0}),
      rclcpp::Parameter("kd", std::vector<double>{1.0, 2.0})}),
    controller_interface::return_type::OK);
  ASSERT_EQ(configure(), CallbackReturn::SUCCESS);
  make_interfaces({0.1, -0.2}, {kNaN, kNaN}, false);  // no kp/kd interfaces
  EXPECT_EQ(activate(), CallbackReturn::ERROR);
}

}  // namespace
