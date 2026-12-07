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

// The controller is exported under the type name used in config/controllers_*.yaml.

#include <gtest/gtest.h>

#include <memory>

#include "controller_interface/controller_interface.hpp"
#include "pluginlib/class_loader.hpp"

TEST(LoadFreezeController, PluginIsAvailableToControllerManager)
{
  pluginlib::ClassLoader<controller_interface::ControllerInterface> loader(
    "controller_interface", "controller_interface::ControllerInterface");
  ASSERT_TRUE(loader.isClassAvailable("hl_control/FreezeController"));
  auto controller = loader.createSharedInstance("hl_control/FreezeController");
  EXPECT_NE(controller, nullptr);
}
