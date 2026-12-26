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

// The brake for a walking robot that walks on after its command went to zero.

#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>

#include "hl_navigation/stop_brake.hpp"

using hl_navigation::FloorPose;
using hl_navigation::StopBrake;
using hl_navigation::Velocity;

namespace
{
constexpr double SPEED = 0.10, DELAY = 1.0, STEP = 0.02;
const Velocity FORWARD{0.2, 0.0, 0.0};
const Velocity STAND{};

/// A robot that moves over the floor at a constant velocity, seen by the brake.
struct Robot
{
  StopBrake brake{SPEED, DELAY};
  double now = 10.0;
  FloorPose pose;
  Velocity world;       // m/s
  Velocity last;        // the last command of the brake
  int commands = 0;

  void run(const double seconds)
  {
    for (int i = 0; i < std::lround(seconds / STEP); ++i) {
      now += STEP;
      pose.x += STEP * world.x;
      pose.y += STEP * world.y;
      if (const auto command = brake.update(pose, now)) {
        last = *command;
        ++commands;
      }
    }
  }

  /// Walk forward along the heading, then get the command to stand.
  void walk_and_stop()
  {
    world = {0.2 * std::cos(pose.yaw), 0.2 * std::sin(pose.yaw), 0.0};
    brake.commanded(FORWARD, now);
    run(2.0);
    brake.commanded(STAND, now);
  }
};
}  // namespace

TEST(StopBrake, LeavesANormalStopAlone)
{
  Robot robot;
  robot.walk_and_stop();
  robot.run(0.4);                 // the robot coasts for 8 cm
  robot.world = {};
  robot.run(5.0);
  EXPECT_EQ(robot.commands, 0);
}

TEST(StopBrake, PushesAgainstARobotThatWalksOnUntilItStands)
{
  Robot robot;
  robot.pose.yaw = 2.0;           // the push is in the frame of the robot
  robot.walk_and_stop();
  robot.run(0.9);
  EXPECT_EQ(robot.commands, 0);
  robot.run(0.2);
  EXPECT_TRUE(robot.brake.pushing());
  EXPECT_NEAR(robot.last.x, -StopBrake::PUSH, 1e-6);
  EXPECT_NEAR(robot.last.y, 0.0, 1e-6);
  EXPECT_EQ(robot.last.yaw, 0.0);
  robot.world = {};
  robot.run(0.6);                 // the window forgets the motion
  EXPECT_FALSE(robot.brake.pushing());
  EXPECT_EQ(robot.last.x, 0.0);   // the last word is a zero command
  const int commands = robot.commands;
  robot.run(5.0);
  EXPECT_EQ(robot.commands, commands);
}

TEST(StopBrake, LimitsAPushInTimeAndTriesAgain)
{
  Robot robot;
  robot.walk_and_stop();
  robot.run(DELAY + 0.1);
  EXPECT_TRUE(robot.brake.pushing());
  robot.run(StopBrake::LONGEST);
  EXPECT_FALSE(robot.brake.pushing());
  EXPECT_EQ(robot.last.x, 0.0);
  robot.run(DELAY);
  EXPECT_TRUE(robot.brake.pushing());
}

TEST(StopBrake, YieldsToACommandToMove)
{
  Robot robot;
  robot.walk_and_stop();
  robot.run(DELAY + 0.1);
  ASSERT_TRUE(robot.brake.pushing());
  robot.brake.commanded(STAND, robot.now);       // a source that repeats its stop
  EXPECT_TRUE(robot.brake.pushing());
  robot.brake.commanded(FORWARD, robot.now);
  EXPECT_FALSE(robot.brake.pushing());
  const int commands = robot.commands;
  robot.run(3.0);
  EXPECT_EQ(robot.commands, commands);
}

TEST(StopBrake, DoesNothingAfterAnEstop)
{
  Robot robot;
  robot.walk_and_stop();
  robot.run(DELAY + 0.1);
  robot.brake.release();
  const int commands = robot.commands;
  robot.run(5.0);
  EXPECT_EQ(robot.commands, commands);
}

TEST(StopBrake, StaysOffWithoutASpeed)
{
  Robot robot;
  robot.brake = StopBrake(0.0, 0.0);
  robot.walk_and_stop();
  robot.run(5.0);
  EXPECT_EQ(robot.commands, 0);
  EXPECT_THROW(StopBrake(0.1, 0.2), std::invalid_argument);
}

TEST(StopBrake, SurvivesANewSimulation)
{
  Robot robot;
  robot.walk_and_stop();
  robot.run(DELAY + 0.1);
  robot.now = 1.0;                // the clock started again
  robot.run(3.0);
  EXPECT_FALSE(robot.brake.pushing());
}
