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

#include "hl_navigation/velocity_gate.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace hl_navigation
{

VelocityGate::VelocityGate(const std::size_t sources, const double timeout)
: sources_(sources), timeout_(timeout) {}

void VelocityGate::limit(const Velocity & largest)
{
  limit_ = largest;
}

void VelocityGate::lock(const bool locked)
{
  locked_ = locked;
  if (locked) {
    active_.reset();
    for (auto & source : sources_) {
      source.must_pause = true;
    }
  }
}

bool VelocityGate::silent(const Source & source, const double now) const
{
  // Time that runs backwards means a new simulation: its past does not count.
  return !source.last || now - *source.last > timeout_ || now < *source.last;
}

std::optional<Velocity> VelocityGate::pass(
  const std::size_t source, const Velocity & command, const double now)
{
  Source & sender = sources_.at(source);
  if (!std::isfinite(command.x) || !std::isfinite(command.y) || !std::isfinite(command.yaw)) {
    return std::nullopt;
  }
  if (silent(sender, now)) {
    sender.must_pause = locked_;
  }
  sender.last = now;
  if (locked_ || sender.must_pause) {
    return std::nullopt;
  }
  for (std::size_t other = 0; other < source; ++other) {
    if (!silent(sources_[other], now)) {
      return std::nullopt;
    }
  }
  active_ = source;
  if (!limit_) {
    return command;
  }
  double factor = 1.0;
  for (const auto & [value, largest] : {
      std::pair{command.x, limit_->x}, {command.y, limit_->y}, {command.yaw, limit_->yaw}})
  {
    if (std::abs(value) > largest) {
      factor = std::min(factor, largest / std::abs(value));
    }
  }
  return Velocity{factor * command.x, factor * command.y, factor * command.yaw};
}

bool VelocityGate::fell_silent(const double now)
{
  if (!active_ || !silent(sources_[*active_], now)) {
    return false;
  }
  active_.reset();
  return true;
}

}  // namespace hl_navigation
