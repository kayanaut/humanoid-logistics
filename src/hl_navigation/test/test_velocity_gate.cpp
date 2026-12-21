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

// Priorities, speed limits and the stop lock of the velocity gate.

#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>

#include "hl_navigation/velocity_gate.hpp"

using hl_navigation::Velocity;
using hl_navigation::VelocityGate;

namespace
{
constexpr std::size_t TELEOP = 0, SKILL = 1, NAV = 2;
constexpr double TIMEOUT = 0.3;
const Velocity FORWARD{0.2, 0.0, 0.0};
}  // namespace

TEST(VelocityGate, AHigherSourceTakesOverAtOnceAndGivesWayAfterItsTimeout)
{
  VelocityGate gate(3, TIMEOUT);
  EXPECT_TRUE(gate.pass(NAV, FORWARD, 1.00));
  EXPECT_TRUE(gate.pass(SKILL, FORWARD, 1.05));
  EXPECT_FALSE(gate.pass(NAV, FORWARD, 1.10));
  EXPECT_TRUE(gate.pass(TELEOP, FORWARD, 1.15));
  EXPECT_FALSE(gate.pass(SKILL, FORWARD, 1.20));
  EXPECT_EQ(gate.active(), TELEOP);
  EXPECT_FALSE(gate.pass(NAV, FORWARD, 1.48));   // the skill spoke 0.28 s ago
  EXPECT_TRUE(gate.pass(NAV, FORWARD, 1.53));
  EXPECT_EQ(gate.active(), NAV);
}

TEST(VelocityGate, ReportsOnceThatTheMovingSourceFellSilent)
{
  VelocityGate gate(3, TIMEOUT);
  EXPECT_FALSE(gate.fell_silent(1.0));
  gate.pass(NAV, FORWARD, 1.0);
  EXPECT_FALSE(gate.fell_silent(1.25));
  EXPECT_TRUE(gate.fell_silent(1.35));
  EXPECT_FALSE(gate.fell_silent(1.40));
}

TEST(VelocityGate, ScalesTheWholeCommandSoThatTheRobotKeepsItsPath)
{
  VelocityGate gate(3, TIMEOUT);
  gate.limit({0.3, 0.1, 0.4});
  const auto slow = gate.pass(NAV, {0.2, 0.05, -0.4}, 1.0);
  ASSERT_TRUE(slow);
  EXPECT_DOUBLE_EQ(slow->x, 0.2);
  EXPECT_DOUBLE_EQ(slow->yaw, -0.4);
  const auto fast = gate.pass(NAV, {-0.6, 0.1, 0.2}, 1.1);
  ASSERT_TRUE(fast);
  EXPECT_DOUBLE_EQ(fast->x, -0.3);
  EXPECT_DOUBLE_EQ(fast->y, 0.05);
  EXPECT_DOUBLE_EQ(fast->yaw, 0.1);
}

TEST(VelocityGate, AStopLockHoldsEverythingBack)
{
  VelocityGate gate(3, TIMEOUT);
  gate.pass(NAV, FORWARD, 1.0);
  gate.lock(true);
  EXPECT_FALSE(gate.active());
  EXPECT_FALSE(gate.pass(NAV, FORWARD, 1.1));
  EXPECT_FALSE(gate.pass(TELEOP, FORWARD, 9.0));
}

TEST(VelocityGate, AResetDoesNotRestartAMotionThatNeverStopped)
{
  VelocityGate gate(3, TIMEOUT);
  double now = 1.0;
  gate.pass(NAV, FORWARD, now);
  gate.lock(true);
  for (int i = 0; i < 20; ++i) {
    gate.pass(NAV, FORWARD, now += 0.05);
  }
  gate.lock(false);
  for (int i = 0; i < 20; ++i) {
    EXPECT_FALSE(gate.pass(NAV, FORWARD, now += 0.05));
  }
  EXPECT_TRUE(gate.pass(SKILL, FORWARD, now));        // a new motion may start
  EXPECT_TRUE(gate.pass(NAV, FORWARD, now += 0.35));  // so may this one, after a pause
}

TEST(VelocityGate, DropsBrokenCommandsAndSurvivesANewSimulation)
{
  VelocityGate gate(3, TIMEOUT);
  EXPECT_FALSE(gate.pass(NAV, {std::nan(""), 0.0, 0.0}, 1.0));
  EXPECT_TRUE(gate.pass(SKILL, FORWARD, 100.0));
  EXPECT_TRUE(gate.pass(NAV, FORWARD, 2.0));          // the clock started again
}
