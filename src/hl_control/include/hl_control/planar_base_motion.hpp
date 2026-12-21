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

#ifndef HL_CONTROL__PLANAR_BASE_MOTION_HPP_
#define HL_CONTROL__PLANAR_BASE_MOTION_HPP_

namespace hl_control
{

/// Values along x [m], y [m] and yaw [rad], or their first or second derivative.
struct PlanarVector
{
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
};

struct PlanarLimits
{
  PlanarVector velocity;           ///< largest speed per axis, in the body frame
  PlanarVector acceleration;       ///< largest change of speed per second while driving
  PlanarVector stop_deceleration;  ///< the same for a commanded stop, a timeout and an E-stop
};

/**
 * Velocity-limited motion of the kinematic base, free of ROS (architecture §5.1, mode L1).
 *
 * Each step brings the body velocity closer to the target within the limits and integrates it
 * into a pose. The pose is the position reference of the three virtual joints, so the base
 * never jumps: whatever arrives on /cmd_vel, speed and acceleration stay within the limits.
 */
class PlanarBaseMotion
{
public:
  /// Start at rest at a pose.
  void reset(const PlanarVector & pose);

  /**
   * Keep the reference within `lead` of the measured pose, per axis of the world frame.
   *
   * A base that tracks its reference never gets that far behind. A base that pushes against an
   * obstacle does: its reference then waits, so the push stays bounded and ends with the command.
   * Returns true in that case.
   */
  bool hold_back(const PlanarVector & measured, const PlanarVector & lead);

  /// Advance by dt seconds towards a body velocity; `stopping` ignores the target.
  void step(
    const PlanarVector & target, const PlanarLimits & limits, bool stopping, double dt);

  const PlanarVector & pose() const {return pose_;}
  const PlanarVector & body_velocity() const {return velocity_;}

  /// Velocity of the virtual joints: the body velocity turned into the world frame.
  PlanarVector world_velocity() const;

private:
  PlanarVector pose_;
  PlanarVector velocity_;
};

}  // namespace hl_control

#endif  // HL_CONTROL__PLANAR_BASE_MOTION_HPP_
