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

// The Recover node: how often it tries, what prepares a retry, and which reason it reports.

#include <gtest/gtest.h>

#include <behaviortree_cpp/bt_factory.h>

#include <memory>
#include <string>
#include <vector>

#include "recover.hpp"

using hl_orchestration::Failure;
using hl_orchestration::MissionContext;
using hl_orchestration::Recover;

class RecoverTest : public ::testing::Test
{
protected:
  // Runs <Recover><Work/><Prepare/></Recover>; a plan lists the result of each call.
  BT::NodeStatus run(const std::vector<bool> & work, const std::vector<bool> & prepare)
  {
    BT::BehaviorTreeFactory factory;
    factory.registerNodeType<Recover>("Recover");
    const auto step = [this](const std::string & name, const std::vector<bool> & plan,
      int & calls) {
        return [this, name, plan, &calls](BT::TreeNode &) {
                 const bool ok = plan.at(calls++);
                 if (!ok) {
                   context->set_failure(name, name + " " + std::to_string(calls));
                 }
                 return ok ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
               };
      };
    factory.registerSimpleAction("Work", step("WORK", work, works));
    factory.registerSimpleAction("Prepare", step("PREPARE", prepare, preparations));
    context->on_recovery = [this](const std::string & detail) {
        details.push_back(detail);
        EXPECT_EQ(context->recoveries, 0);
      };
    auto blackboard = BT::Blackboard::create();
    blackboard->set("mission_context", context);
    auto tree = factory.createTreeFromText(
      R"(<root BTCPP_format="4"><BehaviorTree ID="T">
           <Recover name="job" retries="2" attempt="{attempt}"><Work/><Prepare/></Recover>
         </BehaviorTree></root>)",
      blackboard);
    auto status = BT::NodeStatus::RUNNING;
    while (status == BT::NodeStatus::RUNNING) {
      status = tree.tickOnce();
    }
    attempt = blackboard->get<int>("attempt");
    EXPECT_EQ(context->recoveries, 0);
    return status;
  }

  std::shared_ptr<MissionContext> context{std::make_shared<MissionContext>()};
  std::vector<std::string> details;
  int works{0}, preparations{0}, attempt{-1};
};

TEST_F(RecoverTest, SuccessNeedsNoRecovery)
{
  EXPECT_EQ(run({true}, {}), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(attempt, 0);
  EXPECT_TRUE(details.empty());
}

TEST_F(RecoverTest, EachRetryIsPreparedAndReported)
{
  EXPECT_EQ(run({false, false, true}, {true, true}), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(attempt, 2);
  EXPECT_EQ(details, (std::vector<std::string>{
    "job: WORK 1; retry 1 of 2", "job: WORK 2; retry 2 of 2"}));
}

TEST_F(RecoverTest, GivesUpWithoutAnotherPreparation)
{
  EXPECT_EQ(run({false, false, false}, {true, true}), BT::NodeStatus::FAILURE);
  EXPECT_EQ(preparations, 2);
  EXPECT_EQ(context->failure().reason, "WORK 3");
}

TEST_F(RecoverTest, FailedPreparationKeepsTheFirstReason)
{
  EXPECT_EQ(run({false}, {false}), BT::NodeStatus::FAILURE);
  EXPECT_EQ(context->failure().code, "WORK");
}
