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

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>

#include "hl_gz_plugins/pd_actuator.hpp"

namespace
{

using hl_gz_plugins::ActuatorModel;
using hl_gz_plugins::CommandDelay;
using hl_gz_plugins::compute_torque;
using hl_gz_plugins::MotorCommand;
using hl_gz_plugins::MotorState;

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kDefaultKp = 100.0;
constexpr double kDefaultKd = 2.5;
constexpr std::uint8_t kPos = hl_gz_plugins::kClaimPosition;
constexpr std::uint8_t kVel = hl_gz_plugins::kClaimVelocity;
constexpr std::uint8_t kEff = hl_gz_plugins::kClaimEffort;
constexpr std::uint8_t kKp = hl_gz_plugins::kClaimKp;
constexpr std::uint8_t kKd = hl_gz_plugins::kClaimKd;
constexpr std::uint8_t kAll = kPos | kVel | kEff | kKp | kKd;

ActuatorModel limits(double effort_limit = 88.0)
{
  ActuatorModel model;
  model.effort_limit = effort_limit;
  model.velocity_limit = 32.0;
  return model;
}

MotorCommand command(double q, double dq, double tau, double kp, double kd)
{
  return MotorCommand{q, dq, tau, kp, kd};
}

TEST(PdActuator, UnclaimedJointIsUnpowered)
{
  const auto r = compute_torque(
    command(1.0, 1.0, 5.0, 50.0, 1.0), hl_gz_plugins::kClaimNone, kDefaultKp, kDefaultKd, 0.0,
    MotorState{0.0, 0.3}, limits());
  EXPECT_FALSE(r.powered);
  EXPECT_DOUBLE_EQ(r.motor_torque, 0.0);
  EXPECT_DOUBLE_EQ(r.joint_torque, 0.0);
}

TEST(PdActuator, FullLowCmdLaw)
{
  // tau = tau_ff + kp (q* - q) + kd (dq* - dq)
  const auto r = compute_torque(
    command(0.5, 0.2, 1.5, 40.0, 2.0), kAll, kDefaultKp, kDefaultKd, 0.0,
    MotorState{0.4, -0.1}, limits());
  EXPECT_TRUE(r.powered);
  EXPECT_FALSE(r.saturated);
  EXPECT_NEAR(r.motor_torque, 1.5 + 40.0 * 0.1 + 2.0 * 0.3, 1e-12);
  EXPECT_DOUBLE_EQ(r.joint_torque, r.motor_torque);
}

TEST(PdActuator, PositionOnlyUsesDefaultGainsAndDampsToZeroVelocity)
{
  const auto r = compute_torque(
    command(0.2, 9.0, 9.0, 1.0, 1.0), kPos, kDefaultKp, kDefaultKd, 0.0,
    MotorState{0.1, 0.4}, limits());
  EXPECT_NEAR(r.motor_torque, kDefaultKp * 0.1 - kDefaultKd * 0.4, 1e-12);
}

TEST(PdActuator, NanPositionHoldsTheCapturedPosition)
{
  const auto r = compute_torque(
    command(kNaN, kNaN, kNaN, kNaN, kNaN), kPos | kVel | kKp | kKd, kDefaultKp, kDefaultKd,
    0.3, MotorState{0.25, 0.0}, limits());
  EXPECT_NEAR(r.motor_torque, kDefaultKp * 0.05, 1e-12);
}

TEST(PdActuator, ClaimedButNanGainsFallBackToDefaults)
{
  const auto with_nan = compute_torque(
    command(1.0, 0.0, 0.0, kNaN, kNaN), kAll, kDefaultKp, kDefaultKd, 0.0,
    MotorState{0.9, 0.1}, limits());
  const auto with_defaults = compute_torque(
    command(1.0, 0.0, 0.0, 0.0, 0.0), kPos | kVel | kEff, kDefaultKp, kDefaultKd, 0.0,
    MotorState{0.9, 0.1}, limits());
  EXPECT_DOUBLE_EQ(with_nan.motor_torque, with_defaults.motor_torque);
}

TEST(PdActuator, NegativeGainsAreClampedToZero)
{
  const auto r = compute_torque(
    command(1.0, 0.0, 0.0, -10.0, -1.0), kAll, kDefaultKp, kDefaultKd, 0.0,
    MotorState{0.0, 1.0}, limits());
  EXPECT_DOUBLE_EQ(r.motor_torque, 0.0);
}

TEST(PdActuator, EffortOnlyIsPureFeedForward)
{
  const auto r = compute_torque(
    command(5.0, 5.0, 3.25, 50.0, 5.0), kEff, kDefaultKp, kDefaultKd, 0.0,
    MotorState{0.0, 2.0}, limits());
  EXPECT_DOUBLE_EQ(r.motor_torque, 3.25);
}

TEST(PdActuator, VelocityOnlyIsDamping)
{
  const auto r = compute_torque(
    command(5.0, 1.0, kNaN, kNaN, kNaN), kVel, kDefaultKp, kDefaultKd, 0.0,
    MotorState{0.0, 0.2}, limits());
  EXPECT_NEAR(r.motor_torque, kDefaultKd * 0.8, 1e-12);
}

TEST(PdActuator, TorqueIsClampedToTheEffortLimitInBothDirections)
{
  const auto up = compute_torque(
    command(10.0, 0.0, 0.0, 100.0, 0.0), kAll, kDefaultKp, kDefaultKd, 0.0,
    MotorState{0.0, 0.0}, limits(25.0));
  EXPECT_TRUE(up.saturated);
  EXPECT_DOUBLE_EQ(up.motor_torque, 25.0);
  const auto down = compute_torque(
    command(-10.0, 0.0, 0.0, 100.0, 0.0), kAll, kDefaultKp, kDefaultKd, 0.0,
    MotorState{0.0, 0.0}, limits(25.0));
  EXPECT_TRUE(down.saturated);
  EXPECT_DOUBLE_EQ(down.motor_torque, -25.0);
}

TEST(PdActuator, DcMotorTorqueSpeedLimit)
{
  ActuatorModel model = limits(88.0);
  model.velocity_limit = 10.0;
  model.saturation_effort = 180.0;
  // At standstill the clamp is the effort limit (stall torque is larger).
  auto r = compute_torque(
    command(10.0, 0.0, 0.0, 100.0, 0.0), kAll, kDefaultKp, kDefaultKd, 0.0,
    MotorState{0.0, 0.0}, model);
  EXPECT_DOUBLE_EQ(r.motor_torque, 88.0);
  // At 60 % of the no-load speed only 180 * 0.4 = 72 N m remain in the direction of motion.
  r = compute_torque(
    command(10.0, 0.0, 0.0, 100.0, 0.0), kPos | kKp | kKd, kDefaultKp, kDefaultKd, 0.0,
    MotorState{0.0, 6.0}, model);
  EXPECT_NEAR(r.motor_torque, 72.0, 1e-9);
  // At the no-load speed no torque is available in the direction of motion.
  r = compute_torque(
    command(10.0, 0.0, 0.0, 100.0, 0.0), kPos | kKp | kKd, kDefaultKp, kDefaultKd, 0.0,
    MotorState{0.0, 10.0}, model);
  EXPECT_NEAR(r.motor_torque, 0.0, 1e-9);
}

TEST(PdActuator, FrictionActsEvenWhenUnpowered)
{
  ActuatorModel model = limits();
  model.viscous_friction = 0.5;
  model.coulomb_friction = 0.2;
  const auto r = compute_torque(
    command(0.0, 0.0, 0.0, 0.0, 0.0), hl_gz_plugins::kClaimNone, kDefaultKp, kDefaultKd, 0.0,
    MotorState{0.0, 1.0}, model);
  EXPECT_DOUBLE_EQ(r.motor_torque, 0.0);
  EXPECT_NEAR(r.joint_torque, -0.5 - 0.2 * std::tanh(1.0 / hl_gz_plugins::kCoulombVelocityScale),
    1e-12);
}

TEST(CommandDelay, ZeroStepsPassesThrough)
{
  CommandDelay delay(0);
  EXPECT_DOUBLE_EQ(delay.push(command(1.0, 0, 0, 0, 0)).position, 1.0);
  EXPECT_DOUBLE_EQ(delay.push(command(2.0, 0, 0, 0, 0)).position, 2.0);
}

TEST(CommandDelay, DelaysByTheConfiguredNumberOfSteps)
{
  CommandDelay delay(2);
  EXPECT_DOUBLE_EQ(delay.push(command(0.0, 0, 0, 0, 0)).position, 0.0);
  EXPECT_DOUBLE_EQ(delay.push(command(1.0, 0, 0, 0, 0)).position, 0.0);
  EXPECT_DOUBLE_EQ(delay.push(command(2.0, 0, 0, 0, 0)).position, 0.0);
  EXPECT_DOUBLE_EQ(delay.push(command(3.0, 0, 0, 0, 0)).position, 1.0);
  EXPECT_DOUBLE_EQ(delay.push(command(4.0, 0, 0, 0, 0)).position, 2.0);
  delay.reset();
  EXPECT_DOUBLE_EQ(delay.push(command(9.0, 0, 0, 0, 0)).position, 9.0);
}

}  // namespace
