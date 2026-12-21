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

// What the nodes of the mission tree share: time limits, the last detection, the state of the
// hands, the current step and the reason of a failure.

#ifndef MISSION_CONTEXT_HPP_
#define MISSION_CONTEXT_HPP_

#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <utility>

#include <rclcpp/rclcpp.hpp>
#include <vision_msgs/msg/detection3_d_array.hpp>

namespace hl_orchestration
{

using std::chrono_literals::operator""s;
using std::chrono_literals::operator""ms;

// Expires after `limit` of simulation time, or after ten times as long in real time if the
// simulation stalls. Host load therefore cannot change the outcome of a wait.
class SimDeadline
{
public:
  SimDeadline(rclcpp::Clock::SharedPtr clock, const std::chrono::seconds limit)
  : clock_(std::move(clock)), limit_(limit), start_(clock_->now()),
    wall_start_(std::chrono::steady_clock::now()) {}

  bool expired()
  {
    // The ROS clock reads zero until the first /clock message: start counting there.
    if (start_.nanoseconds() == 0) {
      start_ = clock_->now();
    }
    return clock_->now() - start_ > rclcpp::Duration(limit_) ||
           std::chrono::steady_clock::now() - wall_start_ > 10 * limit_;
  }

private:
  rclcpp::Clock::SharedPtr clock_;
  std::chrono::seconds limit_;
  rclcpp::Time start_;
  std::chrono::steady_clock::time_point wall_start_;
};

struct DetectionCache
{
  explicit DetectionCache(rclcpp::Clock::SharedPtr node_clock)
  : clock(std::move(node_clock)), received(clock->now()) {}

  rclcpp::Clock::SharedPtr clock;
  mutable std::mutex mutex;
  vision_msgs::msg::Detection3DArray latest;
  rclcpp::Time received;
  bool available{false};

  void update(const vision_msgs::msg::Detection3DArray::SharedPtr message)
  {
    std::lock_guard<std::mutex> guard(mutex);
    latest = *message;
    received = clock->now();
    available = !latest.detections.empty();
  }

  bool get(vision_msgs::msg::Detection3DArray & output) const
  {
    std::lock_guard<std::mutex> guard(mutex);
    if (!available || clock->now() - received > rclcpp::Duration(1s)) {
      return false;
    }
    output = latest;
    return true;
  }

  // Return a detection whose image is newer than `since`.
  bool get_after(const rclcpp::Time & since, vision_msgs::msg::Detection3DArray & output) const
  {
    std::lock_guard<std::mutex> guard(mutex);
    if (!available || rclcpp::Time(latest.header.stamp, since.get_clock_type()) <= since) {
      return false;
    }
    output = latest;
    return true;
  }
};

// A step that an operator can interrupt. The next tick after a pause starts its work again.
class Suspendable
{
public:
  virtual ~Suspendable() = default;
  virtual void suspend() = 0;
};

// Why a step failed. The codes are listed in hl_msgs/action/ExecuteMission.action.
struct Failure
{
  std::string code;
  std::string reason;
};

class MissionContext
{
public:
  // Called with "<step>: <reason>; retry 1 of 2" whenever a recovery starts.
  std::function<void(const std::string &)> on_recovery = [](const std::string &) {};
  std::function<bool()> holding = []() {return false;};     // a box is in the robot's hands
  std::atomic_int recoveries{0};     // that run now; they can be nested

  void set_step(const std::string & value)
  {
    std::lock_guard<std::mutex> guard(mutex_);
    step_ = value;
  }

  void set_failure(const std::string & code, const std::string & reason)
  {
    set_failure(Failure{code, reason});
  }

  void set_failure(const Failure & value)
  {
    std::lock_guard<std::mutex> guard(mutex_);
    failure_ = value;
  }

  std::string step() const
  {
    std::lock_guard<std::mutex> guard(mutex_);
    return step_;
  }

  Failure failure() const
  {
    std::lock_guard<std::mutex> guard(mutex_);
    return failure_;
  }

private:
  mutable std::mutex mutex_;
  std::string step_{"accepted"};
  Failure failure_;
};

}  // namespace hl_orchestration

#endif  // MISSION_CONTEXT_HPP_
