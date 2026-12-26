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

/**
 * The only way to move the base: passes one velocity source on to /cmd_vel (architecture §8).
 *
 *   /cmd_vel_teleop    the operator, always first
 *   /hl/cmd_vel_skill  ApproachObject and Retreat, close to the furniture
 *   /cmd_vel_nav       Nav2, after its collision monitor
 *
 * An E-stop closes the gate. While the robot holds a box, the gate lowers the speed limits and
 * tells Nav2, so that its plans stay within them. The gate also brakes a walking robot that walks on
 * after its command went to zero (stop_brake.hpp); `brake_speed` 0 switches this off.
 */

#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav2_msgs/msg/speed_limit.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>

#include "hl_navigation/stop_brake.hpp"
#include "hl_navigation/velocity_gate.hpp"

using geometry_msgs::msg::TwistStamped;

namespace hl_navigation
{

class CmdVelGate : public rclcpp::Node
{
public:
  CmdVelGate()
  : Node("hl_cmd_vel_gate"),
    gate_(SOURCES.size(), declare_parameter("timeout", 0.3)),
    free_(limits("max_velocity", {0.5, 0.2, 0.6})),
    holding_(limits("max_velocity_holding", {0.3, 0.1, 0.4})),
    brake_(declare_parameter("brake_speed", 0.0), declare_parameter("brake_delay", 1.0))
  {
    gate_.limit(free_);
    const auto latched = rclcpp::QoS(1).transient_local().reliable();
    command_pub_ = create_publisher<TwistStamped>("/cmd_vel", 1);
    source_pub_ = create_publisher<std_msgs::msg::String>("/hl/cmd_vel_source", latched);
    speed_limit_pub_ = create_publisher<nav2_msgs::msg::SpeedLimit>("/speed_limit", 1);
    for (std::size_t source = 0; source < SOURCES.size(); ++source) {
      command_subs_.push_back(
        create_subscription<TwistStamped>(
          SOURCES[source].topic, 1,
          [this, source](const TwistStamped & command) {on_command(source, command);}));
    }
    estop_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/hl/safety/estop", latched,
      [this](const std_msgs::msg::Bool & message) {
        gate_.lock(message.data);
        if (message.data) {
          stop();
          brake_.release();
        }
      });
    if (get_parameter("brake_speed").as_double() > 0.0) {
      odometry_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/odom", 10, [this](const nav_msgs::msg::Odometry & odometry) {on_odometry(odometry);});
    }
    arms_sub_ = create_subscription<std_msgs::msg::String>(
      "/hl/manipulation/arms", latched,
      [this](const std_msgs::msg::String & message) {
        const bool holding = message.data == "holding";
        gate_.limit(holding ? holding_ : free_);
        // Nav2 reads 0 as "no limit".
        speed_limit_.speed_limit = holding ? holding_.x : 0.0;
        publish_speed_limit();
      });
    watch_ = rclcpp::create_timer(
      this, get_clock(), std::chrono::milliseconds(50), [this] {
        if (gate_.fell_silent(now().seconds())) {
          stop();
        }
      });
    // Nav2 may start after the robot has picked a box.
    repeat_ = create_wall_timer(std::chrono::seconds(1), [this] {publish_speed_limit();});
    publish_source("none");
  }

private:
  struct Source
  {
    const char * name;
    const char * topic;
  };
  static constexpr std::array<Source, 3> SOURCES{{
    {"teleop", "/cmd_vel_teleop"},
    {"skill", "/hl/cmd_vel_skill"},
    {"nav", "/cmd_vel_nav"}}};

  Velocity limits(const std::string & name, const std::vector<double> & defaults)
  {
    const auto values = declare_parameter(name, defaults);
    if (values.size() != 3) {
      throw std::invalid_argument(name + " needs three values: x, y and yaw");
    }
    return {values[0], values[1], values[2]};
  }

  void on_command(const std::size_t source, const TwistStamped & command)
  {
    const auto & twist = command.twist;
    const auto velocity = gate_.pass(
      source, {twist.linear.x, twist.linear.y, twist.angular.z}, now().seconds());
    if (!velocity) {
      return;
    }
    brake_.commanded(*velocity, now().seconds());
    if (brake_.pushing()) {
      return;       // the source asks the robot to stand, and the brake sees to it
    }
    publish_source(SOURCES[source].name);
    auto output = command;
    output.twist.linear.x = velocity->x;
    output.twist.linear.y = velocity->y;
    output.twist.angular.z = velocity->yaw;
    command_pub_->publish(output);
  }

  void on_odometry(const nav_msgs::msg::Odometry & odometry)
  {
    const auto & point = odometry.pose.pose.position;
    const auto & q = odometry.pose.pose.orientation;
    const double yaw = std::atan2(
      2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    const bool pushed = brake_.pushing();
    const auto velocity = brake_.update({point.x, point.y, yaw}, now().seconds());
    if (!velocity) {
      return;
    }
    if (brake_.pushing() && !pushed) {
      RCLCPP_WARN(
        get_logger(), "HL_STOP_BRAKE the robot walks on: push x=%.2f y=%.2f m/s",
        velocity->x, velocity->y);
    }
    publish(*velocity);
    publish_source(brake_.pushing() ? "brake" : "none");
  }

  void stop()
  {
    brake_.commanded({}, now().seconds());
    if (!brake_.pushing()) {
      publish({});
      publish_source("none");
    }
  }

  void publish(const Velocity & velocity)
  {
    TwistStamped command;
    command.header.stamp = now();
    command.header.frame_id = "base_footprint";
    command.twist.linear.x = velocity.x;
    command.twist.linear.y = velocity.y;
    command.twist.angular.z = velocity.yaw;
    command_pub_->publish(command);
  }

  void publish_source(const std::string & name)
  {
    if (name != source_.data) {
      source_.data = name;
      source_pub_->publish(source_);
    }
  }

  void publish_speed_limit()
  {
    speed_limit_.header.stamp = now();
    speed_limit_pub_->publish(speed_limit_);
  }

  VelocityGate gate_;
  Velocity free_;
  Velocity holding_;
  StopBrake brake_;
  std_msgs::msg::String source_;
  nav2_msgs::msg::SpeedLimit speed_limit_;
  rclcpp::Publisher<TwistStamped>::SharedPtr command_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr source_pub_;
  rclcpp::Publisher<nav2_msgs::msg::SpeedLimit>::SharedPtr speed_limit_pub_;
  std::vector<rclcpp::Subscription<TwistStamped>::SharedPtr> command_subs_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr arms_sub_;
  rclcpp::TimerBase::SharedPtr watch_;
  rclcpp::TimerBase::SharedPtr repeat_;
};

}  // namespace hl_navigation

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<hl_navigation::CmdVelGate>());
  rclcpp::shutdown();
  return 0;
}
