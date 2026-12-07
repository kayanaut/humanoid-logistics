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

#include "hl_gz_plugins/pd_actuator.hpp"

#include <algorithm>
#include <cmath>

namespace hl_gz_plugins
{

TorqueResult compute_torque(
  const MotorCommand & command, std::uint8_t claimed, double default_kp, double default_kd,
  double hold_position, const MotorState & state, const ActuatorModel & model)
{
  TorqueResult result;
  result.powered = claimed != kClaimNone;

  double tau = 0.0;
  if (result.powered) {
    const double kp = ((claimed & kClaimKp) != 0U && std::isfinite(command.kp)) ?
      std::max(0.0, command.kp) : default_kp;
    const double kd = ((claimed & kClaimKd) != 0U && std::isfinite(command.kd)) ?
      std::max(0.0, command.kd) : default_kd;

    if ((claimed & kClaimPosition) != 0U) {
      const double target = std::isfinite(command.position) ? command.position : hold_position;
      tau += kp * (target - state.position);
    }
    if ((claimed & (kClaimPosition | kClaimVelocity)) != 0U) {
      const double target_velocity =
        ((claimed & kClaimVelocity) != 0U && std::isfinite(command.velocity)) ?
        command.velocity : 0.0;
      tau += kd * (target_velocity - state.velocity);
    }
    if ((claimed & kClaimEffort) != 0U && std::isfinite(command.effort)) {
      tau += command.effort;
    }

    double upper = model.effort_limit;
    double lower = -model.effort_limit;
    if (model.saturation_effort > 0.0 && model.velocity_limit > 0.0) {
      // DC motor: the available torque falls linearly with speed (Isaac Lab DCMotor model).
      const double speed_ratio = state.velocity / model.velocity_limit;
      upper = std::clamp(model.saturation_effort * (1.0 - speed_ratio), 0.0, model.effort_limit);
      lower = std::clamp(model.saturation_effort * (-1.0 - speed_ratio), -model.effort_limit, 0.0);
    }
    if (tau > upper) {
      tau = upper;
      result.saturated = true;
    } else if (tau < lower) {
      tau = lower;
      result.saturated = true;
    }
  }
  result.motor_torque = tau;

  double friction = 0.0;
  if (model.viscous_friction > 0.0) {
    friction += model.viscous_friction * state.velocity;
  }
  if (model.coulomb_friction > 0.0) {
    friction += model.coulomb_friction * std::tanh(state.velocity / kCoulombVelocityScale);
  }
  result.joint_torque = tau - friction;
  return result;
}

CommandDelay::CommandDelay(std::size_t steps)
: steps_(steps), buffer_(steps + 1)
{
}

MotorCommand CommandDelay::push(const MotorCommand & command)
{
  if (steps_ == 0) {
    return command;
  }
  buffer_[next_] = command;
  next_ = (next_ + 1) % buffer_.size();
  count_ = std::min(count_ + 1, buffer_.size());
  // The oldest stored command sits at next_ once the buffer is full, else at index 0.
  return count_ == buffer_.size() ? buffer_[next_] : buffer_[0];
}

void CommandDelay::reset()
{
  next_ = 0;
  count_ = 0;
}

}  // namespace hl_gz_plugins
