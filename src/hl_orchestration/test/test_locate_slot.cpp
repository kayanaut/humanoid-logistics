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

// The LocateSlot leaf: the slot of the scenario, or a fresh measurement of the truck.

#include <gtest/gtest.h>

#include <behaviortree_cpp/bt_factory.h>

#include <memory>
#include <string>

#include "skill_nodes.hpp"

using hl_orchestration::DetectionCache;
using hl_orchestration::LocateSlot;
using hl_orchestration::MissionContext;

class LocateSlotTest : public ::testing::Test
{
protected:
  LocateSlotTest()
  {
    expected.header.frame_id = "map";
    expected.pose.position.x = 0.4;
    expected.pose.position.y = 2.73;
    expected.pose.orientation.w = 1.0;
  }

  // Tick <LocateSlot/> until it ends; `measured` publishes a slot at this distance from the map.
  BT::NodeStatus run(const std::string & object_id, const double * measured = nullptr)
  {
    BT::BehaviorTreeFactory factory;
    factory.registerNodeType<LocateSlot>("LocateSlot");
    auto blackboard = BT::Blackboard::create();
    blackboard->set("mission_context", context);
    blackboard->set("station_cache", stations);
    blackboard->set("expected", expected);
    blackboard->set("object_id", object_id);
    auto tree = factory.createTreeFromText(
      R"(<root BTCPP_format="4"><BehaviorTree ID="T">
           <LocateSlot name="locate" object_id="{object_id}" expected="{expected}" pose="{pose}"/>
         </BehaviorTree></root>)",
      blackboard);
    auto status = tree.tickOnce();
    if (measured && status == BT::NodeStatus::RUNNING) {
      publish(*measured);
    }
    while (status == BT::NodeStatus::RUNNING) {
      rclcpp::sleep_for(std::chrono::milliseconds(50));
      status = tree.tickOnce();
    }
    if (status == BT::NodeStatus::SUCCESS) {
      pose = blackboard->get<geometry_msgs::msg::PoseStamped>("pose");
    }
    return status;
  }

  void publish(const double distance)
  {
    auto array = std::make_shared<vision_msgs::msg::Detection3DArray>();
    rclcpp::sleep_for(std::chrono::milliseconds(2));
    array->header.stamp = clock->now();
    array->header.frame_id = "map";
    vision_msgs::msg::Detection3D detection;
    detection.id = "truck_slot";
    detection.bbox.center = expected.pose;
    detection.bbox.center.position.x += distance;
    array->detections.push_back(detection);
    stations->update(array);
  }

  rclcpp::Clock::SharedPtr clock{std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME)};
  std::shared_ptr<DetectionCache> stations{std::make_shared<DetectionCache>(clock)};
  std::shared_ptr<MissionContext> context{std::make_shared<MissionContext>()};
  geometry_msgs::msg::PoseStamped expected, pose;
};

TEST_F(LocateSlotTest, WithoutAMeasurementTheScenarioIsTrusted)
{
  EXPECT_EQ(run(""), BT::NodeStatus::SUCCESS);
  EXPECT_DOUBLE_EQ(pose.pose.position.x, 0.4);
}

TEST_F(LocateSlotTest, TheMeasuredSlotIsUsed)
{
  const double shift = 0.12;
  EXPECT_EQ(run("truck_slot", &shift), BT::NodeStatus::SUCCESS);
  EXPECT_DOUBLE_EQ(pose.pose.position.x, 0.4 + shift);
}

TEST_F(LocateSlotTest, AMeasurementFarFromTheMapIsRefused)
{
  const double shift = 0.8;
  EXPECT_EQ(run("truck_slot", &shift), BT::NodeStatus::FAILURE);
  EXPECT_EQ(context->failure().code, "PLACE");
}

TEST_F(LocateSlotTest, AnOldMeasurementDoesNotCount)
{
  publish(0.1);
  EXPECT_EQ(run("truck_slot"), BT::NodeStatus::FAILURE);
  EXPECT_EQ(context->failure().reason, "the truck was not located on the LiDAR");
}
