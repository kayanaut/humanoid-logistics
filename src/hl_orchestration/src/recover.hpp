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

#ifndef RECOVER_HPP_
#define RECOVER_HPP_

#include <behaviortree_cpp/control_node.h>

#include <memory>
#include <string>

#include "mission_context.hpp"

namespace hl_orchestration
{

// Runs its first child until it succeeds, at most `retries` times more. The optional second child
// prepares each new attempt. When it fails, or no attempt is left, the node fails with the reason
// of its first child.
class Recover final : public BT::ControlNode
{
public:
  Recover(const std::string & name, const BT::NodeConfig & config)
  : BT::ControlNode(name, config),
    context_(config.blackboard->get<std::shared_ptr<MissionContext>>("mission_context")) {}

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<int>("retries", 1, "attempts after the first one"),
      BT::OutputPort<int>("attempt", "0 for the first attempt")};
  }

  void halt() override
  {
    leave_recovery();
    BT::ControlNode::halt();
  }

private:
  BT::NodeStatus tick() override
  {
    if (childrenCount() < 1 || childrenCount() > 2) {
      throw BT::LogicError(name() + " needs one or two children");
    }
    if (status() == BT::NodeStatus::IDLE) {
      attempt_ = 0;
      preparing_ = false;
      setOutput("attempt", attempt_);
    }
    setStatus(BT::NodeStatus::RUNNING);
    return preparing_ ? prepare() : attempt();
  }

  BT::NodeStatus attempt()
  {
    const auto result = children()[0]->executeTick();
    if (result == BT::NodeStatus::RUNNING) {
      return result;
    }
    haltChildren();
    leave_recovery();
    if (result == BT::NodeStatus::SUCCESS) {
      return result;
    }
    const int retries = getInput<int>("retries").value();
    if (attempt_ >= retries) {
      return BT::NodeStatus::FAILURE;
    }
    failure_ = context_->failure();
    setOutput("attempt", ++attempt_);
    context_->on_recovery(name() + ": " + failure_.reason + "; retry " +
      std::to_string(attempt_) + " of " + std::to_string(retries));
    recovering_ = true;
    ++context_->recoveries;
    preparing_ = childrenCount() == 2;
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus prepare()
  {
    const auto result = children()[1]->executeTick();
    if (result == BT::NodeStatus::RUNNING) {
      return result;
    }
    haltChildren();
    preparing_ = false;
    if (result == BT::NodeStatus::SUCCESS) {
      return BT::NodeStatus::RUNNING;
    }
    leave_recovery();
    context_->set_failure(failure_);
    return BT::NodeStatus::FAILURE;
  }

  void leave_recovery()
  {
    if (recovering_) {
      recovering_ = false;
      --context_->recoveries;
    }
  }

  std::shared_ptr<MissionContext> context_;
  Failure failure_;
  int attempt_{0};
  bool preparing_{false};
  bool recovering_{false};
};

}  // namespace hl_orchestration

#endif  // RECOVER_HPP_
