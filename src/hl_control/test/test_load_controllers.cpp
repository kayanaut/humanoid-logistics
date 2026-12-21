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

// The controllers are exported under the type names used in config/controllers_*.yaml.

#include <gtest/gtest.h>

#include <memory>
#include <string>

#include "controller_interface/controller_interface.hpp"
#include "pluginlib/class_loader.hpp"

class LoadControllers : public ::testing::TestWithParam<std::string> {};

TEST_P(LoadControllers, PluginIsAvailableToControllerManager)
{
  pluginlib::ClassLoader<controller_interface::ControllerInterface> loader(
    "controller_interface", "controller_interface::ControllerInterface");
  ASSERT_TRUE(loader.isClassAvailable(GetParam()));
  auto controller = loader.createSharedInstance(GetParam());
  EXPECT_NE(controller, nullptr);
}

INSTANTIATE_TEST_SUITE_P(
  HlControl, LoadControllers,
  ::testing::Values("hl_control/FreezeController", "hl_control/PlanarBaseController",
    "hl_control/PolicyController"));
