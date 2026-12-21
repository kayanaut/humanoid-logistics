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

// Unit tests of the kinematic base: its motion core, and hl_control/PlanarBaseController against
// in-memory command and state interfaces.

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "controller_interface/controller_interface_params.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "hl_control/planar_base_controller.hpp"
#include "hl_control/planar_base_motion.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"

namespace
{

using controller_interface::CallbackReturn;
using geometry_msgs::msg::TwistStamped;
using hl_control::PlanarBaseController;
using hl_control::PlanarBaseMotion;
using hl_control::PlanarLimits;
using hl_control::PlanarVector;
using std_msgs::msg::Bool;

constexpr double kDt = 0.002;
constexpr double kTol = 1e-9;

const PlanarLimits kLimits{{0.5, 0.2, 0.6}, {0.5, 0.4, 1.0}, {1.5, 1.0, 3.0}};

TEST(PlanarBaseMotion, NeverExceedsSpeedAndAcceleration)
{
  PlanarBaseMotion motion;
  motion.reset({0.0, 0.0, 0.0});
  PlanarVector before = motion.body_velocity();
  for (int i = 0; i < 2000; ++i) {
    const double sign = i % 700 < 350 ? 1.0 : -1.0;
    motion.step({sign * 9.0, -sign * 9.0, sign * 9.0}, kLimits, false, kDt);
    const PlanarVector & now = motion.body_velocity();
    EXPECT_LE(std::abs(now.x), 0.5 + kTol);
    EXPECT_LE(std::abs(now.y), 0.2 + kTol);
    EXPECT_LE(std::abs(now.yaw), 0.6 + kTol);
    EXPECT_LE(std::abs(now.x - before.x), 0.5 * kDt + kTol);
    EXPECT_LE(std::abs(now.y - before.y), 0.4 * kDt + kTol);
    EXPECT_LE(std::abs(now.yaw - before.yaw), 1.0 * kDt + kTol);
    before = now;
  }
}

TEST(PlanarBaseMotion, StopsWithinTheStopDeceleration)
{
  PlanarBaseMotion motion;
  motion.reset({0.0, 0.0, 0.0});
  while (motion.body_velocity().x < 0.5) {
    motion.step({0.5, 0.0, 0.0}, kLimits, false, kDt);
  }
  const double start = motion.pose().x;
  for (int i = 0; i < 200; ++i) {  // 0.4 s; 0.5 m/s at 1.5 m/s^2 needs 0.33 s
    motion.step({0.5, 0.0, 0.0}, kLimits, true, kDt);
  }
  EXPECT_NEAR(motion.body_velocity().x, 0.0, kTol);
  EXPECT_NEAR(motion.pose().x - start, 0.5 * 0.5 / (2.0 * 1.5), 1e-3);  // v^2 / 2a = 83 mm
}

TEST(PlanarBaseMotion, DrivesAlongTheHeading)
{
  PlanarBaseMotion motion;
  motion.reset({1.0, 2.0, M_PI / 2.0});
  for (int i = 0; i < 1000; ++i) {
    motion.step({0.5, 0.0, 0.0}, kLimits, false, kDt);
  }
  EXPECT_NEAR(motion.pose().x, 1.0, 1e-9);
  EXPECT_GT(motion.pose().y, 2.5);
  EXPECT_NEAR(motion.world_velocity().x, 0.0, 1e-9);
  EXPECT_NEAR(motion.world_velocity().y, 0.5, 1e-9);
}

TEST(PlanarBaseMotion, IgnoresInvalidTargetsAndTimeSteps)
{
  PlanarBaseMotion motion;
  motion.reset({0.0, 0.0, 0.0});
  const double nan = std::numeric_limits<double>::quiet_NaN();
  motion.step({nan, nan, nan}, kLimits, false, kDt);
  EXPECT_EQ(motion.pose().x, 0.0);
  motion.step({0.5, 0.0, 0.0}, kLimits, false, 0.0);
  motion.step({0.5, 0.0, 0.0}, kLimits, false, -1.0);
  EXPECT_EQ(motion.body_velocity().x, 0.0);
}

TEST(PlanarBaseMotion, WaitsForABlockedBase)
{
  PlanarBaseMotion motion;
  const PlanarVector wall{0.2, 0.0, 0.0}, lead{0.02, 0.02, 0.04};
  motion.reset({0.0, 0.0, 0.0});
  for (int i = 0; i < 1000; ++i) {
    const PlanarVector measured{std::min(motion.pose().x, wall.x), motion.pose().y, 0.0};
    motion.hold_back(measured, lead);
    motion.step({0.5, 0.0, 0.0}, kLimits, false, kDt);
  }
  EXPECT_LT(motion.pose().x, wall.x + 0.0201);
  EXPECT_LT(motion.body_velocity().x, 0.06);  // no speed builds up against the obstacle
  for (int i = 0; i < 200; ++i) {
    motion.step({-0.5, 0.0, 0.0}, kLimits, false, kDt);
  }
  EXPECT_LT(motion.pose().x, wall.x);  // and the base drives away within 0.4 s
}

TEST(PlanarBaseMotion, NormalTrackingIsNotHeldBack)
{
  PlanarBaseMotion motion;
  motion.reset({0.0, 0.0, 0.0});
  PlanarVector late;
  for (int i = 0; i < 1000; ++i) {
    EXPECT_FALSE(motion.hold_back(late, {0.02, 0.02, 0.04}));
    late = motion.pose();  // one control period behind
    motion.step({0.5, 0.2, 0.6}, kLimits, false, kDt);
  }
}

class PlanarBaseControllerTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    controller_ = std::make_unique<PlanarBaseController>();
    controller_interface::ControllerInterfaceParams params;
    params.controller_name = "planar_base";
    params.update_rate = 500;
    params.controller_manager_update_rate = 500;
    params.node_options = controller_->define_custom_node_options();
    params.node_options.parameter_overrides(
      {{"joints", std::vector<std::string>{"base_x_joint", "base_y_joint", "base_yaw_joint"}}});
    ASSERT_EQ(controller_->init(params), controller_interface::return_type::OK);
    ASSERT_EQ(controller_->on_configure(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
    loan_interfaces({1.0, 2.0, 0.0});
    peer_ = std::make_shared<rclcpp::Node>("planar_base_peer");
    command_pub_ = peer_->create_publisher<TwistStamped>("/cmd_vel", rclcpp::QoS(1));
    estop_pub_ = peer_->create_publisher<Bool>(
      "/hl/safety/estop", rclcpp::QoS(1).reliable().transient_local());
    executor_.add_node(controller_->get_node()->get_node_base_interface());
    executor_.add_node(peer_);
    ASSERT_TRUE(
      wait([this] {
        return command_pub_->get_subscription_count() == 1 &&
               estop_pub_->get_subscription_count() == 1;
      }));
  }

  void TearDown() override
  {
    executor_.remove_node(peer_);
    executor_.remove_node(controller_->get_node()->get_node_base_interface());
    controller_.reset();
  }

  void loan_interfaces(const std::vector<double> & measured)
  {
    std::vector<hardware_interface::LoanedCommandInterface> commands;
    std::vector<hardware_interface::LoanedStateInterface> states;
    const auto names = controller_->state_interface_configuration().names;
    ASSERT_EQ(names.size(), measured.size());
    for (std::size_t i = 0; i < names.size(); ++i) {
      const std::string joint = names[i].substr(0, names[i].find('/'));
      hardware_interface::InterfaceInfo info;
      info.name = "position";
      info.initial_value = std::to_string(measured[i]);
      auto state = std::make_shared<hardware_interface::StateInterface>(
        hardware_interface::InterfaceDescription(joint, info));
      state_handles_.push_back(state);
      states.emplace_back(state);
      for (const char * interface : {"position", "velocity"}) {
        info.name = interface;
        info.initial_value = "0.0";
        auto command = std::make_shared<hardware_interface::CommandInterface>(
          hardware_interface::InterfaceDescription(joint, info));
        command_handles_.push_back(command);
        commands.emplace_back(command, nullptr);
      }
    }
    controller_->assign_interfaces(std::move(commands), std::move(states));
  }

  template<typename Condition>
  bool wait(Condition condition)
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (std::chrono::steady_clock::now() < deadline) {
      executor_.spin_some();
      if (condition()) {return true;}
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return false;
  }

  void drive(double x, const std::string & frame = "base_footprint")
  {
    TwistStamped command;
    command.header.frame_id = frame;
    command.twist.linear.x = x;
    command_pub_->publish(command);
    settle();
  }

  void set_estop(bool active)
  {
    Bool message;
    message.data = active;
    estop_pub_->publish(message);
    settle();
  }

  // Let the subscriptions of the controller receive what was published.
  void settle()
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(50);
    wait([end] {return std::chrono::steady_clock::now() > end;});
  }

  void update(double seconds)
  {
    for (double t = 0.0; t < seconds; t += kDt) {
      now_ += kDt;
      for (std::size_t i = 0; i < state_handles_.size(); ++i) {  // a base that tracks perfectly
        ASSERT_TRUE(state_handles_[i]->set_value(position(i)));
      }
      ASSERT_EQ(
        controller_->update(
          rclcpp::Time(static_cast<int64_t>(now_ * 1e9), RCL_ROS_TIME),
          rclcpp::Duration::from_seconds(kDt)),
        controller_interface::return_type::OK);
    }
  }

  double position(std::size_t joint) const {return value(2 * joint);}
  double velocity(std::size_t joint) const {return value(2 * joint + 1);}
  double value(std::size_t i) const
  {
    return command_handles_[i]->get_optional<double>().value();
  }
  CallbackReturn activate() {return controller_->on_activate(rclcpp_lifecycle::State());}

  double now_ = 1.0;
  std::unique_ptr<PlanarBaseController> controller_;
  std::vector<hardware_interface::StateInterface::SharedPtr> state_handles_;
  std::vector<hardware_interface::CommandInterface::SharedPtr> command_handles_;
  rclcpp::Node::SharedPtr peer_;
  rclcpp::Publisher<TwistStamped>::SharedPtr command_pub_;
  rclcpp::Publisher<Bool>::SharedPtr estop_pub_;
  rclcpp::executors::SingleThreadedExecutor executor_;
};

TEST_F(PlanarBaseControllerTest, HoldsTheMeasuredPoseAfterActivation)
{
  ASSERT_EQ(activate(), CallbackReturn::SUCCESS);
  update(0.1);
  EXPECT_DOUBLE_EQ(position(0), 1.0);
  EXPECT_DOUBLE_EQ(position(1), 2.0);
  EXPECT_DOUBLE_EQ(velocity(0), 0.0);
}

TEST_F(PlanarBaseControllerTest, RefusesAnInvalidMeasurement)
{
  ASSERT_TRUE(state_handles_[1]->set_value(std::numeric_limits<double>::quiet_NaN()));
  EXPECT_EQ(activate(), CallbackReturn::ERROR);
}

TEST_F(PlanarBaseControllerTest, FollowsACommandAndStopsWhenCommandsCease)
{
  ASSERT_EQ(activate(), CallbackReturn::SUCCESS);
  drive(0.2);
  update(0.45);
  EXPECT_NEAR(velocity(0), 0.2, 1e-9);
  EXPECT_GT(position(0), 1.0);
  update(0.3);  // 0.75 s after the command: past the 0.5 s timeout and the 0.13 s stop
  EXPECT_NEAR(velocity(0), 0.0, kTol);
  const double stopped = position(0);
  update(0.5);
  EXPECT_DOUBLE_EQ(position(0), stopped);
}

TEST_F(PlanarBaseControllerTest, EstopStopsTheBaseAndNeedsANewCommandAfterTheReset)
{
  ASSERT_EQ(activate(), CallbackReturn::SUCCESS);
  drive(0.2);
  update(0.45);
  set_estop(true);
  update(0.2);
  EXPECT_NEAR(velocity(0), 0.0, kTol);
  const double stopped = position(0);

  drive(0.2);  // a command under the E-stop has no effect, now or after the reset
  update(0.1);
  set_estop(false);
  update(0.3);
  EXPECT_DOUBLE_EQ(position(0), stopped);

  drive(0.2);
  update(0.3);
  EXPECT_GT(position(0), stopped);
}

TEST_F(PlanarBaseControllerTest, IgnoresCommandsInAnotherFrame)
{
  ASSERT_EQ(activate(), CallbackReturn::SUCCESS);
  drive(0.2, "map");
  update(0.3);
  EXPECT_DOUBLE_EQ(position(0), 1.0);
}

TEST_F(PlanarBaseControllerTest, IgnoresACommandFromBeforeActivation)
{
  drive(0.2);
  ASSERT_EQ(activate(), CallbackReturn::SUCCESS);
  update(0.3);
  EXPECT_DOUBLE_EQ(position(0), 1.0);
}

}  // namespace
