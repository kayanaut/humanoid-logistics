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

#ifndef HL_NAVIGATION__STOP_BRAKE_HPP_
#define HL_NAVIGATION__STOP_BRAKE_HPP_

#include <deque>
#include <optional>

#include "hl_navigation/velocity_gate.hpp"

namespace hl_navigation
{

/// Pose of the robot on the floor: x and y in m, yaw in rad.
struct FloorPose
{
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
};

/**
 * Stops a walking robot that walks on after it was told to stand (hazard H24), free of ROS.
 *
 * The walking policy sometimes keeps its gait under a zero command. The brake compares the pose with
 * the one `WINDOW` seconds earlier. If the robot still moves faster than `speed` once the command
 * has been zero for `delay` seconds, the brake commands `PUSH` against the motion until it ends. A
 * push lasts `LONGEST` seconds at most. The robot then gets a zero command, and the watch starts
 * again.
 */
class StopBrake
{
public:
  static constexpr double WINDOW = 0.5;    // s, about one step cycle, which averages the sway
  static constexpr double PUSH = 0.2;      // m/s
  static constexpr double SLOW = 0.03;     // m/s, ends a push
  static constexpr double LONGEST = 1.5;   // s

  /// `speed` in m/s; 0 switches the brake off. `delay` in s.
  StopBrake(double speed, double delay);

  /// Tell the brake what the gate sent to the base. A command to move ends a push at once.
  void commanded(const Velocity & command, double now);

  /// Forget the last command, as an E-stop needs it: no push until the robot moved on command.
  void release();

  /// Take the next pose. Return the command that the base needs now, if the brake has one.
  std::optional<Velocity> update(const FloorPose & pose, double now);

  bool pushing() const {return push_.has_value();}

private:
  struct Sample
  {
    double time;
    FloorPose pose;
  };

  /// Mean velocity over the window in the frame of the robot, or nothing before it is full.
  std::optional<Velocity> mean_velocity() const;

  double speed_;
  double delay_;
  std::deque<Sample> samples_;
  std::optional<double> resting_since_;
  std::optional<Velocity> push_;
  double push_started_ = 0.0;
};

}  // namespace hl_navigation

#endif  // HL_NAVIGATION__STOP_BRAKE_HPP_
