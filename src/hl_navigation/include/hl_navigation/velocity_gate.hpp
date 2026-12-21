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

#ifndef HL_NAVIGATION__VELOCITY_GATE_HPP_
#define HL_NAVIGATION__VELOCITY_GATE_HPP_

#include <cstddef>
#include <optional>
#include <vector>

namespace hl_navigation
{

/// Body velocity: x and y in m/s, yaw in rad/s.
struct Velocity
{
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
};

/**
 * Decides which velocity command reaches the base, free of ROS (architecture §8).
 *
 * Sources are numbered by priority, 0 first. A command passes only while every source before it
 * has been silent for `timeout` seconds, and it leaves the gate within the speed limits.
 *
 * During a stop lock nothing passes. After the lock, a source that kept sending must fall silent
 * before it may move the robot again, so a reset never restarts an old motion.
 */
class VelocityGate
{
public:
  VelocityGate(std::size_t sources, double timeout);

  /// Largest speed per axis. A faster command is scaled as a whole and keeps its direction.
  void limit(const Velocity & largest);

  void lock(bool locked);

  /// Return the command for the base, or nothing if the gate holds it back. `now` in seconds.
  std::optional<Velocity> pass(std::size_t source, const Velocity & command, double now);

  /// Return true once when the source that moves the robot has been silent for the timeout.
  bool fell_silent(double now);

  /// The source whose command passed last and that has not fallen silent since.
  std::optional<std::size_t> active() const {return active_;}

private:
  struct Source
  {
    std::optional<double> last;  // time of the last command, passed or not
    bool must_pause = false;
  };

  bool silent(const Source & source, double now) const;

  std::vector<Source> sources_;
  double timeout_;
  std::optional<Velocity> limit_;
  bool locked_ = false;
  std::optional<std::size_t> active_;
};

}  // namespace hl_navigation

#endif  // HL_NAVIGATION__VELOCITY_GATE_HPP_
