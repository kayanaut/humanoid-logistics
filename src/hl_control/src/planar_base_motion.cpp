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

#include "hl_control/planar_base_motion.hpp"

#include <algorithm>
#include <cmath>

namespace hl_control
{

namespace
{

double approach(double current, double target, double limit, double rate, double dt)
{
  const double goal = std::isfinite(target) ? std::clamp(target, -limit, limit) : 0.0;
  const double change = rate * dt;
  return current + std::clamp(goal - current, -change, change);
}

PlanarVector rotate(const PlanarVector & v, double yaw)
{
  return {v.x * std::cos(yaw) - v.y * std::sin(yaw), v.x * std::sin(yaw) + v.y * std::cos(yaw),
    v.yaw};
}

}  // namespace

void PlanarBaseMotion::reset(const PlanarVector & pose)
{
  pose_ = pose;
  velocity_ = PlanarVector{};
}

bool PlanarBaseMotion::hold_back(const PlanarVector & measured, const PlanarVector & lead)
{
  const PlanarVector wanted = pose_;
  pose_.x = std::clamp(pose_.x, measured.x - lead.x, measured.x + lead.x);
  pose_.y = std::clamp(pose_.y, measured.y - lead.y, measured.y + lead.y);
  pose_.yaw = std::clamp(pose_.yaw, measured.yaw - lead.yaw, measured.yaw + lead.yaw);
  const bool blocked = pose_.x != wanted.x || pose_.y != wanted.y;
  const bool twisted = pose_.yaw != wanted.yaw;
  if (blocked) {
    velocity_.x = velocity_.y = 0.0;
  }
  if (twisted) {
    velocity_.yaw = 0.0;
  }
  return blocked || twisted;
}

void PlanarBaseMotion::step(
  const PlanarVector & target, const PlanarLimits & limits, bool stopping, double dt)
{
  if (!(dt > 0.0)) {
    return;
  }
  const PlanarVector goal = stopping ? PlanarVector{} : target;
  const PlanarVector & rate = stopping ? limits.stop_deceleration : limits.acceleration;
  velocity_.x = approach(velocity_.x, goal.x, limits.velocity.x, rate.x, dt);
  velocity_.y = approach(velocity_.y, goal.y, limits.velocity.y, rate.y, dt);
  velocity_.yaw = approach(velocity_.yaw, goal.yaw, limits.velocity.yaw, rate.yaw, dt);
  // The heading halfway through the step keeps a turn on its arc.
  const PlanarVector world = rotate(velocity_, pose_.yaw + 0.5 * velocity_.yaw * dt);
  pose_.x += world.x * dt;
  pose_.y += world.y * dt;
  pose_.yaw += world.yaw * dt;
}

PlanarVector PlanarBaseMotion::world_velocity() const
{
  return rotate(velocity_, pose_.yaw);
}

}  // namespace hl_control
