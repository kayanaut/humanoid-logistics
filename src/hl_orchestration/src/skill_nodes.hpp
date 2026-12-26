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

// The leaves of the mission trees: each calls one skill of the robot or checks one measurement.

#ifndef SKILL_NODES_HPP_
#define SKILL_NODES_HPP_

#include <behaviortree_cpp/behavior_tree.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <hl_msgs/action/approach_object.hpp>
#include <hl_msgs/action/pick.hpp>
#include <hl_msgs/action/place.hpp>
#include <hl_msgs/action/retreat.hpp>
#include <hl_msgs/action/set_posture.hpp>
#include <nav2_msgs/action/compute_path_to_pose.hpp>
#include <nav2_msgs/action/follow_path.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <vision_msgs/msg/detection3_d_array.hpp>

#include "mission_context.hpp"

namespace hl_orchestration
{

class DetectObject final : public BT::StatefulActionNode, public Suspendable
{
public:
  DetectObject(const std::string & name, const BT::NodeConfig & config)
  : BT::StatefulActionNode(name, config),
    cache_(config.blackboard->get<std::shared_ptr<DetectionCache>>("detection_cache")),
    context_(config.blackboard->get<std::shared_ptr<MissionContext>>("mission_context")) {}

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("source"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("pose"),
      BT::OutputPort<geometry_msgs::msg::Vector3>("size"),
      BT::InputPort<double>("min_height", 0.0, "m, of a box that the arms can reach")};
  }

  BT::NodeStatus onStart() override
  {
    deadline_.reset();
    return check_detection();
  }

  BT::NodeStatus onRunning() override {return check_detection();}
  void onHalted() override {}
  void suspend() override {deadline_.reset();}

private:
  BT::NodeStatus check_detection()
  {
    context_->set_step(name());
    if (!deadline_) {
      deadline_.emplace(cache_->clock, 15s);
    }
    vision_msgs::msg::Detection3DArray array;
    if (!cache_->get(array) || array.detections.empty()) {
      if (!deadline_->expired()) {
        return BT::NodeStatus::RUNNING;
      }
      context_->set_failure("NO_OBJECT", "no fresh object detection on /hl/objects");
      return BT::NodeStatus::FAILURE;
    }
    const auto & detection = array.detections.front();
    const double height = detection.bbox.center.position.z;
    if (height < getInput<double>("min_height").value()) {
      context_->set_failure(
        "DROP", "the box lies out of reach, " + std::to_string(height) + " m above the floor");
      return BT::NodeStatus::FAILURE;
    }
    geometry_msgs::msg::PoseStamped pose;
    pose.header = array.header;
    pose.pose = detection.bbox.center;
    geometry_msgs::msg::Vector3 size = detection.bbox.size;
    if (!setOutput("pose", pose) || !setOutput("size", size)) {
      context_->set_failure("INTERNAL", "could not write detected object to mission blackboard");
      return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::SUCCESS;
  }

  std::shared_ptr<DetectionCache> cache_;
  std::shared_ptr<MissionContext> context_;
  std::optional<SimDeadline> deadline_;
};

// Where the truck slot is now. With an empty object_id it is where the scenario says; otherwise
// hl_navigation measures it on the truck walls, and only a fresh measurement counts.
class LocateSlot final : public BT::StatefulActionNode, public Suspendable
{
public:
  LocateSlot(const std::string & name, const BT::NodeConfig & config)
  : BT::StatefulActionNode(name, config),
    cache_(config.blackboard->get<std::shared_ptr<DetectionCache>>("station_cache")),
    context_(config.blackboard->get<std::shared_ptr<MissionContext>>("mission_context")) {}

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("object_id", "", "empty: the slot of the scenario"),
      BT::InputPort<geometry_msgs::msg::PoseStamped>("expected"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("pose")};
  }

  BT::NodeStatus onStart() override
  {
    context_->set_step(name());
    suspend();
    return check();
  }

  BT::NodeStatus onRunning() override {return check();}
  void onHalted() override {}
  void suspend() override
  {
    started_ = cache_->clock->now();
    deadline_.reset();
  }

private:
  static constexpr double LARGEST_SHIFT = 0.5;   // m, a measurement farther from the map is wrong

  BT::NodeStatus check()
  {
    const auto expected = getInput<geometry_msgs::msg::PoseStamped>("expected");
    if (!expected) {
      context_->set_failure("INTERNAL", "LocateSlot node is missing its expected pose");
      return BT::NodeStatus::FAILURE;
    }
    const auto object_id = getInput<std::string>("object_id").value_or("");
    if (object_id.empty()) {
      setOutput("pose", expected.value());
      return BT::NodeStatus::SUCCESS;
    }
    if (!deadline_) {
      deadline_.emplace(cache_->clock, 5s);
    }
    vision_msgs::msg::Detection3DArray array;
    if (cache_->get_after(started_, array) && array.detections.front().id == object_id) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header = array.header;
      pose.pose = array.detections.front().bbox.center;
      const auto & at = pose.pose.position;
      const auto & map = expected->pose.position;
      const double shift = std::hypot(at.x - map.x, at.y - map.y);
      if (shift > LARGEST_SHIFT) {
        context_->set_failure(
          "PLACE", "the measured slot lies " + std::to_string(shift) + " m from the map");
        return BT::NodeStatus::FAILURE;
      }
      setOutput("pose", pose);
      return BT::NodeStatus::SUCCESS;
    }
    if (!deadline_->expired()) {
      return BT::NodeStatus::RUNNING;
    }
    context_->set_failure("PLACE", "the truck was not located on the LiDAR");
    return BT::NodeStatus::FAILURE;
  }

  std::shared_ptr<DetectionCache> cache_;
  std::shared_ptr<MissionContext> context_;
  std::optional<SimDeadline> deadline_;
  rclcpp::Time started_;
};

template<typename ActionT>
class RosActionNode : public BT::StatefulActionNode, public Suspendable
{
public:
  using Client = rclcpp_action::Client<ActionT>;
  using GoalHandle = rclcpp_action::ClientGoalHandle<ActionT>;
  using GoalHandlePtr = typename GoalHandle::SharedPtr;

  RosActionNode(
    const std::string & name, const BT::NodeConfig & config,
    const std::string & action_name, const std::string & failure_code)
  : BT::StatefulActionNode(name, config),
    node_(config.blackboard->get<rclcpp::Node::SharedPtr>("node")),
    context_(config.blackboard->get<std::shared_ptr<MissionContext>>("mission_context")),
    client_(rclcpp_action::create_client<ActionT>(node_, action_name)),
    action_name_(action_name), failure_code_(failure_code) {}

  BT::NodeStatus onStart() override
  {
    {
      std::lock_guard<std::mutex> guard(mutex_);
      state_ = State::WAITING;
      server_deadline_.reset();
    }
    next_try_ = std::chrono::steady_clock::now();
    return send_when_ready();
  }

  // Cancel the goal; the next tick sends it again. A goal that has just succeeded keeps its
  // result. One that has just failed runs again, because an E-stop makes the skills fail.
  void suspend() override
  {
    std::lock_guard<std::mutex> guard(mutex_);
    if (state_ != State::SUCCEEDED) {
      cancel();
      state_ = State::WAITING;
    }
    server_deadline_.reset();
  }

  BT::NodeStatus onRunning() override
  {
    std::unique_lock<std::mutex> guard(mutex_);
    switch (state_) {
      case State::WAITING:
        guard.unlock();
        return send_when_ready();
      case State::SENT:
        if (!goal_handle_ && std::chrono::steady_clock::now() > answer_by_) {
          // The request or its answer got lost: send the goal again.
          cancel();
          if (server_deadline_->expired()) {
            context_->set_failure(
              "UNAVAILABLE", "action server " + action_name_ + " does not answer");
            return BT::NodeStatus::FAILURE;
          }
          state_ = State::WAITING;
          return BT::NodeStatus::RUNNING;
        }
        if (time_limit() && goal_deadline_->expired()) {
          cancel();
          context_->set_failure(
            failure_code_, name() + " failed: not done within " +
            std::to_string(time_limit()->count()) + " s");
          return BT::NodeStatus::FAILURE;
        }
        return BT::NodeStatus::RUNNING;
      case State::SUCCEEDED:
        return BT::NodeStatus::SUCCESS;
      default:
        if (std::chrono::steady_clock::now() < failed_at_ + ESTOP_LATENCY) {
          return BT::NodeStatus::RUNNING;
        }
        context_->set_failure(
          error_.code.empty() ? failure_code_ : error_.code,
          error_.reason.empty() ? name() + " failed" : error_.reason);
        return BT::NodeStatus::FAILURE;
    }
  }

  void onHalted() override
  {
    std::lock_guard<std::mutex> guard(mutex_);
    cancel();
  }

protected:
  virtual std::optional<typename ActionT::Goal> make_goal() = 0;
  virtual bool result_success(const typename ActionT::Result & result) const = 0;
  virtual std::string result_error(const typename ActionT::Result & result) const = 0;

  /// A code that is more precise than the one of the node, or nothing.
  virtual std::string result_code(const typename ActionT::Result &) const {return "";}

  /// Progress of the running goal; called while the node's mutex is held.
  virtual void on_feedback(const typename ActionT::Feedback &) {}

  std::shared_ptr<rclcpp::Node> node_;
  std::shared_ptr<MissionContext> context_;

  /// Longest simulation time of one goal, or nothing if its server limits itself.
  virtual std::optional<std::chrono::seconds> time_limit() const {return std::nullopt;}

private:
  enum class State {WAITING, SENT, SUCCEEDED, FAILED};
  static constexpr auto SERVER_WAIT = 30s;
  static constexpr auto ANSWER_WAIT = 5s;     // of real time: servers answer without simulating
  // A skill can fail on an E-stop before the mission hears of it. So a failure counts only when no
  // E-stop follows within this real time.
  static constexpr auto ESTOP_LATENCY = 300ms;

  // A server may still be starting. Until it is up it is absent, or it rejects every goal, as
  // Nav2 does. Waiting in ticks keeps the E-stop and a cancel responsive.
  BT::NodeStatus send_when_ready()
  {
    const auto wall_now = std::chrono::steady_clock::now();
    if (wall_now < next_try_) {
      return BT::NodeStatus::RUNNING;
    }
    {
      std::lock_guard<std::mutex> guard(mutex_);
      if (!server_deadline_) {
        server_deadline_.emplace(node_->get_clock(), SERVER_WAIT);
      }
    }
    if (!client_->action_server_is_ready()) {
      if (!server_deadline_->expired()) {
        return BT::NodeStatus::RUNNING;
      }
      context_->set_failure(
        "UNAVAILABLE", "action server " + action_name_ + " is unavailable");
      return BT::NodeStatus::FAILURE;
    }
    const auto goal = make_goal();
    if (!goal) {
      return BT::NodeStatus::FAILURE;
    }
    std::size_t attempt;
    {
      std::lock_guard<std::mutex> guard(mutex_);
      attempt = ++attempt_;
      state_ = State::SENT;
      error_ = {};
      goal_handle_.reset();
    }
    next_try_ = wall_now + 500ms;
    answer_by_ = wall_now + ANSWER_WAIT;
    goal_deadline_.emplace(node_->get_clock(), time_limit().value_or(0s));
    // Answers to an earlier attempt must not end this one, so each answer names its attempt.
    typename Client::SendGoalOptions options;
    options.goal_response_callback = [this, attempt](GoalHandlePtr handle) {
        std::lock_guard<std::mutex> guard(mutex_);
        if (attempt != attempt_) {
          cancel(handle);     // halted before the server answered
        } else if (handle) {
          goal_handle_ = handle;
        } else if (server_deadline_ && server_deadline_->expired()) {
          state_ = State::FAILED;
          error_ = {"UNAVAILABLE", "action server " + action_name_ + " rejected the goal"};
        } else {
          state_ = State::WAITING;
        }
      };
    options.feedback_callback = [this, attempt](
      GoalHandlePtr, const std::shared_ptr<const typename ActionT::Feedback> feedback) {
        std::lock_guard<std::mutex> guard(mutex_);
        if (attempt == attempt_) {
          on_feedback(*feedback);
        }
      };
    options.result_callback = [this, attempt](const typename GoalHandle::WrappedResult & wrapped) {
        std::lock_guard<std::mutex> guard(mutex_);
        if (attempt != attempt_) {
          return;
        }
        const bool ok = wrapped.result && wrapped.code == rclcpp_action::ResultCode::SUCCEEDED &&
          result_success(*wrapped.result);
        state_ = ok ? State::SUCCEEDED : State::FAILED;
        failed_at_ = std::chrono::steady_clock::now();
        if (!ok) {
          error_ = wrapped.result ?
            Failure{result_code(*wrapped.result), result_error(*wrapped.result)} :
          Failure{"", name() + " ended without a result"};
        }
      };
    client_->async_send_goal(*goal, options);
    return BT::NodeStatus::RUNNING;
  }

  // End the current attempt. The caller holds the mutex.
  void cancel()
  {
    ++attempt_;
    if (state_ == State::SENT) {
      cancel(goal_handle_);
    }
    state_ = State::FAILED;
  }

  void cancel(const GoalHandlePtr & handle)
  {
    if (!handle) {
      return;
    }
    try {
      client_->async_cancel_goal(handle);
    } catch (const rclcpp_action::exceptions::UnknownGoalHandleError &) {
      // The server ended the goal in this moment, for example on the same E-stop.
      RCLCPP_DEBUG(node_->get_logger(), "%s ended before its cancel", action_name_.c_str());
    }
  }

  typename Client::SharedPtr client_;
  std::string action_name_;
  std::string failure_code_;
  std::optional<SimDeadline> server_deadline_;
  std::optional<SimDeadline> goal_deadline_;
  std::chrono::steady_clock::time_point next_try_;
  std::chrono::steady_clock::time_point answer_by_;
  std::mutex mutex_;  // guards the members below
  State state_{State::WAITING};
  std::size_t attempt_{0};
  GoalHandlePtr goal_handle_;
  Failure error_;
  std::chrono::steady_clock::time_point failed_at_;
};

class PickObject final : public RosActionNode<hl_msgs::action::Pick>
{
public:
  using Base = RosActionNode<hl_msgs::action::Pick>;
  PickObject(const std::string & name, const BT::NodeConfig & config)
  : Base(name, config, "/hl/manipulation/pick", "GRASP") {}

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<geometry_msgs::msg::PoseStamped>("pose"),
      BT::InputPort<geometry_msgs::msg::Vector3>("size"), BT::InputPort<std::string>("mode")};
  }

protected:
  std::optional<hl_msgs::action::Pick::Goal> make_goal() override
  {
    auto pose = getInput<geometry_msgs::msg::PoseStamped>("pose");
    auto size = getInput<geometry_msgs::msg::Vector3>("size");
    auto mode = getInput<std::string>("mode");
    if (!pose || !size || !mode) {
      context_->set_failure("INTERNAL", "Pick node is missing pose, size or grasp mode");
      return std::nullopt;
    }
    context_->set_step(name());
    hl_msgs::action::Pick::Goal goal;
    goal.object_pose = pose.value();
    goal.object_size = size.value();
    goal.grasp_mode = mode.value();
    return goal;
  }

  bool result_success(const hl_msgs::action::Pick::Result & result) const override
  {
    return result.success && result.is_holding;
  }

  std::string result_code(const hl_msgs::action::Pick::Result & result) const override
  {
    return result.failure_code;
  }

  std::string result_error(const hl_msgs::action::Pick::Result & result) const override
  {
    return result.failure_reason.empty() ?
           "Pick did not verify is_holding" : result.failure_reason;
  }
};

class PlaceObject final : public RosActionNode<hl_msgs::action::Place>
{
public:
  using Base = RosActionNode<hl_msgs::action::Place>;
  PlaceObject(const std::string & name, const BT::NodeConfig & config)
  : Base(name, config, "/hl/manipulation/place", "PLACE") {}

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<geometry_msgs::msg::PoseStamped>("pose"),
      BT::InputPort<geometry_msgs::msg::Vector3>("size"), BT::InputPort<std::string>("mode")};
  }

protected:
  std::optional<hl_msgs::action::Place::Goal> make_goal() override
  {
    auto pose = getInput<geometry_msgs::msg::PoseStamped>("pose");
    auto size = getInput<geometry_msgs::msg::Vector3>("size");
    auto mode = getInput<std::string>("mode");
    if (!pose || !size || !mode) {
      context_->set_failure("INTERNAL", "Place node is missing pose, size or grasp mode");
      return std::nullopt;
    }
    context_->set_step(name());
    hl_msgs::action::Place::Goal goal;
    goal.target_pose = pose.value();
    goal.object_size = size.value();
    goal.grasp_mode = mode.value();
    return goal;
  }

  bool result_success(const hl_msgs::action::Place::Result & result) const override
  {
    return result.success && result.is_placed;
  }

  std::string result_code(const hl_msgs::action::Place::Result & result) const override
  {
    return result.failure_code;
  }

  std::string result_error(const hl_msgs::action::Place::Result & result) const override
  {
    return result.failure_reason.empty() ?
           "Place did not verify is_placed" : result.failure_reason;
  }
};

class NavigateToPose final : public RosActionNode<nav2_msgs::action::NavigateToPose>
{
public:
  using Action = nav2_msgs::action::NavigateToPose;
  NavigateToPose(const std::string & name, const BT::NodeConfig & config)
  : RosActionNode<Action>(name, config, "/navigate_to_pose", "NAV") {}

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<geometry_msgs::msg::PoseStamped>("goal")};
  }

protected:
  std::optional<Action::Goal> make_goal() override
  {
    const auto pose = getInput<geometry_msgs::msg::PoseStamped>("goal");
    if (!pose) {
      context_->set_failure("INTERNAL", "NavigateToPose node is missing its goal");
      return std::nullopt;
    }
    context_->set_step(name());
    Action::Goal goal;
    goal.pose = pose.value();
    return goal;
  }

  // An aborted or canceled goal never gets here, so the error code alone decides.
  bool result_success(const Action::Result & result) const override
  {
    return result.error_code == Action::Result::NONE;
  }

  std::string result_error(const Action::Result & result) const override
  {
    if (!result.error_msg.empty()) {
      return name() + " failed: " + result.error_msg;
    }
    const std::string reason =
      result.error_code == nav2_msgs::action::ComputePathToPose::Result::NO_VALID_PATH ?
      "no free path" :
      (result.error_code == nav2_msgs::action::FollowPath::Result::FAILED_TO_MAKE_PROGRESS ?
      "no progress" : "Nav2 error");
    return name() + " failed: " + reason + " (" + std::to_string(result.error_code) + ")";
  }

  std::optional<std::chrono::seconds> time_limit() const override {return 120s;}
};

class ApproachObject final : public RosActionNode<hl_msgs::action::ApproachObject>
{
public:
  using Action = hl_msgs::action::ApproachObject;
  ApproachObject(const std::string & name, const BT::NodeConfig & config)
  : RosActionNode<Action>(name, config, "/hl/approach_object", "APPROACH") {}

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("object_id", "", "box to follow; empty: the pose only"),
      BT::InputPort<geometry_msgs::msg::PoseStamped>("pose"),
      BT::InputPort<double>("heading", "rad in the map frame, towards the furniture"),
      BT::InputPort<double>("standoff", "m from the pelvis to the target"),
      BT::InputPort<std::vector<double>>("offsets", "m, added to the standoff of each attempt"),
      BT::InputPort<int>("attempt", 0, "index of the offset")};
  }

protected:
  std::optional<Action::Goal> make_goal() override
  {
    const auto pose = getInput<geometry_msgs::msg::PoseStamped>("pose");
    const auto heading = getInput<double>("heading");
    const auto standoff = getInput<double>("standoff");
    if (!pose || !heading || !standoff) {
      context_->set_failure(
        "INTERNAL", "ApproachObject node is missing pose, heading or standoff");
      return std::nullopt;
    }
    context_->set_step(name());
    Action::Goal goal;
    goal.object_id = getInput<std::string>("object_id").value_or("");
    goal.target_pose = pose.value();
    goal.heading = static_cast<float>(heading.value());
    goal.standoff = static_cast<float>(standoff.value() + offset());
    return goal;
  }

  bool result_success(const Action::Result & result) const override {return result.success;}

  std::string result_error(const Action::Result & result) const override
  {
    return name() + " failed: " + result.failure_reason;
  }

private:
  // A plan that fails at one parking position usually fails there again, so each attempt parks
  // somewhat differently.
  double offset() const
  {
    const auto offsets = getInput<std::vector<double>>("offsets");
    const auto attempt = getInput<int>("attempt");
    if (!offsets || offsets->empty() || !attempt) {
      return 0.0;
    }
    return offsets->at(std::min<std::size_t>(attempt.value(), offsets->size() - 1));
  }
};

class Retreat final : public RosActionNode<hl_msgs::action::Retreat>
{
public:
  using Action = hl_msgs::action::Retreat;
  Retreat(const std::string & name, const BT::NodeConfig & config)
  : RosActionNode<Action>(name, config, "/hl/retreat", "APPROACH") {}

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<double>("distance", "m; with 0 the robot stays where it is")};
  }

  BT::NodeStatus onStart() override
  {
    const auto distance = getInput<double>("distance");
    if (distance && distance.value() == 0.0) {
      return BT::NodeStatus::SUCCESS;
    }
    left_ = -1.0f;
    return RosActionNode<Action>::onStart();
  }

protected:
  std::optional<Action::Goal> make_goal() override
  {
    const auto distance = getInput<double>("distance");
    if (!distance) {
      context_->set_failure("INTERNAL", "Retreat node is missing its distance");
      return std::nullopt;
    }
    context_->set_step(name());
    Action::Goal goal;
    // After a pause the robot walks only the rest: from farther away it no longer sees the box.
    const float left = left_;
    goal.distance = left < 0.0f ? static_cast<float>(distance.value()) : left;
    return goal;
  }

  bool result_success(const Action::Result & result) const override {return result.success;}

  std::string result_error(const Action::Result & result) const override
  {
    return name() + " failed: " + result.failure_reason;
  }

  void on_feedback(const Action::Feedback & feedback) override
  {
    left_ = std::max(feedback.distance, SHORTEST);
  }

private:
  static constexpr float SHORTEST = 0.01f;  // m, the server refuses zero
  std::atomic<float> left_{-1.0f};          // m, of a retreat that has started; else negative
};

class SetPosture final : public RosActionNode<hl_msgs::action::SetPosture>
{
public:
  using Action = hl_msgs::action::SetPosture;
  SetPosture(const std::string & name, const BT::NodeConfig & config)
  : RosActionNode<Action>(name, config, "/hl/manipulation/set_posture", "PLAN") {}

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("posture", "name in hl_description config/postures.yaml")};
  }

protected:
  std::optional<Action::Goal> make_goal() override
  {
    const auto posture = getInput<std::string>("posture");
    if (!posture) {
      context_->set_failure("INTERNAL", "SetPosture node is missing its posture");
      return std::nullopt;
    }
    context_->set_step(name());
    Action::Goal goal;
    goal.posture = posture.value();
    return goal;
  }

  bool result_success(const Action::Result & result) const override {return result.success;}

  std::string result_error(const Action::Result & result) const override
  {
    return name() + " failed: " + result.failure_reason;
  }
};

// Stands still for some seconds of simulation time, for example until a path is free again.
class Wait final : public BT::StatefulActionNode
{
public:
  Wait(const std::string & name, const BT::NodeConfig & config)
  : BT::StatefulActionNode(name, config),
    node_(config.blackboard->get<rclcpp::Node::SharedPtr>("node")),
    context_(config.blackboard->get<std::shared_ptr<MissionContext>>("mission_context")) {}

  static BT::PortsList providedPorts() {return {BT::InputPort<int>("seconds", 10, "s")};}

  BT::NodeStatus onStart() override
  {
    context_->set_step(name());
    deadline_.emplace(
      node_->get_clock(), std::chrono::seconds(getInput<int>("seconds").value()));
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    return deadline_->expired() ? BT::NodeStatus::SUCCESS : BT::NodeStatus::RUNNING;
  }

  void onHalted() override {}

private:
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<MissionContext> context_;
  std::optional<SimDeadline> deadline_;
};

// Checks whether the robot still has the box in its hands.
class IsHolding final : public BT::ConditionNode
{
public:
  IsHolding(const std::string & name, const BT::NodeConfig & config)
  : BT::ConditionNode(name, config),
    context_(config.blackboard->get<std::shared_ptr<MissionContext>>("mission_context")) {}

  static BT::PortsList providedPorts() {return {};}

  BT::NodeStatus tick() override
  {
    if (context_->holding()) {
      return BT::NodeStatus::SUCCESS;
    }
    context_->set_failure("DROP", context_->step() + " failed: the robot lost the box");
    return BT::NodeStatus::FAILURE;
  }

private:
  std::shared_ptr<MissionContext> context_;
};

// Is the box already in the hands? Unlike IsHolding, "no" is an answer here and not a failure.
class HasBox final : public BT::ConditionNode
{
public:
  HasBox(const std::string & name, const BT::NodeConfig & config)
  : BT::ConditionNode(name, config),
    context_(config.blackboard->get<std::shared_ptr<MissionContext>>("mission_context")) {}

  static BT::PortsList providedPorts() {return {};}

  BT::NodeStatus tick() override
  {
    return context_->holding() ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

private:
  std::shared_ptr<MissionContext> context_;
};

// Looks at the box again after the robot has stepped back: did it stay where it was placed?
class IsPlaced final : public BT::StatefulActionNode, public Suspendable
{
public:
  IsPlaced(const std::string & name, const BT::NodeConfig & config)
  : BT::StatefulActionNode(name, config),
    cache_(config.blackboard->get<std::shared_ptr<DetectionCache>>("detection_cache")),
    context_(config.blackboard->get<std::shared_ptr<MissionContext>>("mission_context")) {}

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<geometry_msgs::msg::PoseStamped>("pose"),
      BT::InputPort<double>("tolerance", 0.05, "m")};
  }

  BT::NodeStatus onStart() override
  {
    context_->set_step(name());
    suspend();
    return check();
  }

  BT::NodeStatus onRunning() override {return check();}
  void onHalted() override {}
  void suspend() override
  {
    started_ = cache_->clock->now();
    deadline_.reset();
  }

private:
  BT::NodeStatus check()
  {
    const auto target = getInput<geometry_msgs::msg::PoseStamped>("pose");
    const auto tolerance = getInput<double>("tolerance");
    if (!target || !tolerance) {
      context_->set_failure("INTERNAL", "IsPlaced node is missing its pose or tolerance");
      return BT::NodeStatus::FAILURE;
    }
    if (!deadline_) {
      deadline_.emplace(cache_->clock, 5s);
    }
    vision_msgs::msg::Detection3DArray array;
    if (!cache_->get_after(started_, array)) {
      if (!deadline_->expired()) {
        return BT::NodeStatus::RUNNING;
      }
      context_->set_failure(
        "MISPLACED", "is_placed failed: the box is out of sight after the retreat");
      return BT::NodeStatus::FAILURE;
    }
    const auto & actual = array.detections.front().bbox.center.position;
    const auto & expected = target->pose.position;
    const double error = std::hypot(
      actual.x - expected.x, actual.y - expected.y, actual.z - expected.z);
    if (error <= tolerance.value()) {
      return BT::NodeStatus::SUCCESS;
    }
    // One poor image must not fail a delivery: look again until the deadline.
    if (!deadline_->expired()) {
      return BT::NodeStatus::RUNNING;
    }
    context_->set_failure(
      "MISPLACED",
      "is_placed failed: the box stands " + std::to_string(error) + " m beside its slot");
    return BT::NodeStatus::FAILURE;
  }

  std::shared_ptr<DetectionCache> cache_;
  std::shared_ptr<MissionContext> context_;
  std::optional<SimDeadline> deadline_;
  rclcpp::Time started_;
};

}  // namespace hl_orchestration

#endif  // SKILL_NODES_HPP_
