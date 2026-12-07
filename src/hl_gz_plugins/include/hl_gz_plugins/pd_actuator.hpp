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

#ifndef HL_GZ_PLUGINS__PD_ACTUATOR_HPP_
#define HL_GZ_PLUGINS__PD_ACTUATOR_HPP_

#include <cstddef>
#include <cstdint>
#include <vector>

namespace hl_gz_plugins
{

/// Command interfaces of one joint that a controller can claim (bit mask).
enum ClaimBit : std::uint8_t
{
  kClaimNone = 0,
  kClaimPosition = 1U << 0U,
  kClaimVelocity = 1U << 1U,
  kClaimEffort = 1U << 2U,
  kClaimKp = 1U << 3U,
  kClaimKd = 1U << 4U,
};

/// One joint's motor command in Unitree rt/lowcmd form: q, dq, tau, kp, kd.
/// A value that was never written is NaN.
struct MotorCommand
{
  double position;
  double velocity;
  double effort;
  double kp;
  double kd;
};

/// Measured joint state.
struct MotorState
{
  double position;
  double velocity;
};

/// Actuator limits and the optional actuator model (0 disables a term).
struct ActuatorModel
{
  double effort_limit = 0.0;       ///< |tau| <= effort_limit [N m]; from the URDF <limit>
  double velocity_limit = 0.0;     ///< no-load speed of the torque-speed line [rad/s]
  double saturation_effort = 0.0;  ///< stall torque of the DC-motor model [N m]; 0 = off
  double viscous_friction = 0.0;   ///< gearbox viscous friction [N m s/rad]
  double coulomb_friction = 0.0;   ///< gearbox Coulomb friction [N m]
};

/// Result of one evaluation of the motor law.
struct TorqueResult
{
  double motor_torque = 0.0;  ///< torque the motor produces after clamping (reported as effort)
  double joint_torque = 0.0;  ///< torque applied to the joint: motor torque minus friction
  bool powered = false;       ///< at least one command interface is claimed
  bool saturated = false;     ///< the motor torque was clamped
};

/// Smoothing velocity of the Coulomb friction sign [rad/s].
constexpr double kCoulombVelocityScale = 0.01;

/**
 * The motor law of hl_gz_lowcmd_system:
 *
 *   tau = tau_ff + kp (q* - q) + kd (dq* - dq), clamped to the actuator limits,
 *
 * evaluated only with the terms whose command interfaces are claimed:
 * - nothing claimed: the motor is unpowered (tau = 0); this is the safe default for a joint
 *   that no controller owns (architecture §3, principle 2);
 * - position claimed: kp (q* - q); a NaN position holds hold_position;
 * - position or velocity claimed: kd (dq* - dq) with dq* = 0 unless velocity is claimed;
 * - effort claimed: tau_ff;
 * - kp / kd come from the command when claimed and finite, otherwise from the defaults.
 * Friction acts whether or not the motor is powered.
 */
TorqueResult compute_torque(
  const MotorCommand & command, std::uint8_t claimed, double default_kp, double default_kd,
  double hold_position, const MotorState & state, const ActuatorModel & model);

/// Delays motor commands by a whole number of physics steps (transport latency).
class CommandDelay
{
public:
  explicit CommandDelay(std::size_t steps = 0);

  /// Store the newest command and return the one from steps() calls ago. Until the buffer is
  /// full the oldest stored command is returned.
  MotorCommand push(const MotorCommand & command);

  void reset();

  std::size_t steps() const {return steps_;}

private:
  std::size_t steps_;
  std::vector<MotorCommand> buffer_;
  std::size_t next_ = 0;
  std::size_t count_ = 0;
};

}  // namespace hl_gz_plugins

#endif  // HL_GZ_PLUGINS__PD_ACTUATOR_HPP_
