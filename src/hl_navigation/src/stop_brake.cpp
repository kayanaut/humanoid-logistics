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

#include "hl_navigation/stop_brake.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace hl_navigation
{

StopBrake::StopBrake(const double speed, const double delay)
: speed_(speed), delay_(delay)
{
  // The window must hold only poses of a robot that was told to stand.
  if (speed > 0.0 && delay < WINDOW) {
    throw std::invalid_argument("the brake delay must be at least the measuring window");
  }
}

void StopBrake::commanded(const Velocity & command, const double now)
{
  if (command.x != 0.0 || command.y != 0.0 || command.yaw != 0.0) {
    resting_since_.reset();
    push_.reset();
  } else if (!resting_since_) {
    resting_since_ = now;
  }
}

void StopBrake::release()
{
  resting_since_.reset();
  push_.reset();
}

std::optional<Velocity> StopBrake::mean_velocity() const
{
  if (samples_.empty()) {
    return std::nullopt;
  }
  const Sample & first = samples_.front();
  const Sample & last = samples_.back();
  const double seconds = last.time - first.time;
  if (seconds < 0.9 * WINDOW) {
    return std::nullopt;
  }
  const double x = (last.pose.x - first.pose.x) / seconds;
  const double y = (last.pose.y - first.pose.y) / seconds;
  const double cos = std::cos(last.pose.yaw);
  const double sin = std::sin(last.pose.yaw);
  return Velocity{cos * x + sin * y, -sin * x + cos * y, 0.0};
}

std::optional<Velocity> StopBrake::update(const FloorPose & pose, const double now)
{
  if (speed_ <= 0.0) {
    return std::nullopt;
  }
  if (!samples_.empty() && now < samples_.back().time) {
    // Time that runs backwards means a new simulation: its past does not count.
    samples_.clear();
    release();
  }
  samples_.push_back({now, pose});
  while (now - samples_.front().time > WINDOW) {
    samples_.pop_front();
  }
  if (!resting_since_) {
    return std::nullopt;
  }
  const auto velocity = mean_velocity();
  if (!velocity) {
    return std::nullopt;
  }
  if (push_) {
    // The part of the motion that the push works against.
    const double left = -(velocity->x * push_->x + velocity->y * push_->y) / PUSH;
    if (left > SLOW && now - push_started_ < LONGEST) {
      return push_;
    }
    push_.reset();
    resting_since_ = now;
    return Velocity{};
  }
  const double speed = std::hypot(velocity->x, velocity->y);
  if (now - *resting_since_ < delay_ || speed <= speed_) {
    return std::nullopt;
  }
  push_ = Velocity{-PUSH * velocity->x / speed, -PUSH * velocity->y / speed, 0.0};
  push_started_ = now;
  return push_;
}

}  // namespace hl_navigation
