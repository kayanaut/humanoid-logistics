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

#include <behaviortree_cpp/bt_factory.h>
#include <behaviortree_cpp/loggers/groot2_publisher.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <hl_msgs/action/execute_mission.hpp>
#include <hl_msgs/action/pick.hpp>
#include <hl_msgs/action/place.hpp>
#include <hl_msgs/msg/mission_event.hpp>
#include <hl_msgs/msg/mission_status.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <vision_msgs/msg/detection3_d_array.hpp>
using namespace std::chrono_literals;

namespace hl_orchestration
{

struct DetectionCache
{
  mutable std::mutex mutex;
  vision_msgs::msg::Detection3DArray latest;
  std::chrono::steady_clock::time_point received{};
  bool available{false};

  void update(const vision_msgs::msg::Detection3DArray::SharedPtr message)
  {
    std::lock_guard<std::mutex> guard(mutex);
    latest = *message;
    received = std::chrono::steady_clock::now();
    available = !latest.detections.empty();
  }

  bool get(vision_msgs::msg::Detection3DArray & output) const
  {
    std::lock_guard<std::mutex> guard(mutex);
    if (!available || std::chrono::steady_clock::now() - received > 1s) {
      return false;
    }
    output = latest;
    return true;
  }
};

struct MissionContext
{
  mutable std::mutex mutex;
  std::string step{"accepted"};
  std::string failure;

  void set_step(const std::string & value)
  {
    std::lock_guard<std::mutex> guard(mutex);
    step = value;
  }

  void set_failure(const std::string & value)
  {
    std::lock_guard<std::mutex> guard(mutex);
    failure = value;
  }

  std::string current_step() const
  {
    std::lock_guard<std::mutex> guard(mutex);
    return step;
  }

  std::string failure_reason() const
  {
    std::lock_guard<std::mutex> guard(mutex);
    return failure;
  }
};

class DetectObject final : public BT::StatefulActionNode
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
      BT::OutputPort<geometry_msgs::msg::Vector3>("size")};
  }

  BT::NodeStatus onStart() override
  {
    started_ = std::chrono::steady_clock::now();
    return check_detection();
  }

  BT::NodeStatus onRunning() override
  {
    return check_detection();
  }

  void onHalted() override {}

private:
  BT::NodeStatus check_detection()
  {
    context_->set_step("detect_object");
    vision_msgs::msg::Detection3DArray array;
    if (!cache_->get(array) || array.detections.empty()) {
      if (std::chrono::steady_clock::now() - started_ < 15s) {
        return BT::NodeStatus::RUNNING;
      }
      context_->set_failure("no fresh object detection on /hl/objects");
      return BT::NodeStatus::FAILURE;
    }
    const auto & detection = array.detections.front();
    geometry_msgs::msg::PoseStamped pose;
    pose.header = array.header;
    pose.pose = detection.bbox.center;
    geometry_msgs::msg::Vector3 size = detection.bbox.size;
    if (!setOutput("pose", pose) || !setOutput("size", size)) {
      context_->set_failure("could not write detected object to mission blackboard");
      return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::SUCCESS;
  }

  std::shared_ptr<DetectionCache> cache_;
  std::shared_ptr<MissionContext> context_;
  std::chrono::steady_clock::time_point started_{};
};

template<typename ActionT>
class RosActionNode : public BT::StatefulActionNode
{
public:
  using Client = rclcpp_action::Client<ActionT>;
  using GoalHandle = rclcpp_action::ClientGoalHandle<ActionT>;
  using GoalHandlePtr = typename GoalHandle::SharedPtr;

  RosActionNode(
    const std::string & name, const BT::NodeConfig & config,
    const std::string & action_name)
  : BT::StatefulActionNode(name, config),
    node_(config.blackboard->get<rclcpp::Node::SharedPtr>("node")),
    context_(config.blackboard->get<std::shared_ptr<MissionContext>>("mission_context")),
    client_(rclcpp_action::create_client<ActionT>(node_, action_name)) {}

  BT::NodeStatus onStart() override
  {
    if (!client_->wait_for_action_server(2s)) {
      context_->set_failure("Pick or Place action server unavailable");
      return BT::NodeStatus::FAILURE;
    }
    auto goal = make_goal();
    if (!goal) {
      return BT::NodeStatus::FAILURE;
    }
    {
      std::lock_guard<std::mutex> guard(mutex_);
      done_ = false;
      success_ = false;
      error_.clear();
      goal_handle_.reset();
    }
    typename Client::SendGoalOptions options;
    options.goal_response_callback = [this](GoalHandlePtr handle) {
        std::lock_guard<std::mutex> guard(mutex_);
        goal_handle_ = handle;
        if (!handle) {
          done_ = true;
          error_ = "action goal rejected";
        }
      };
    options.result_callback = [this](const typename GoalHandle::WrappedResult & wrapped) {
        std::lock_guard<std::mutex> guard(mutex_);
        done_ = true;
        if (wrapped.code == rclcpp_action::ResultCode::SUCCEEDED && wrapped.result &&
          result_success(*wrapped.result))
        {
          success_ = true;
        } else if (wrapped.result) {
          error_ = result_error(*wrapped.result);
        } else {
          error_ = "action ended without a result";
        }
      };
    client_->async_send_goal(*goal, options);
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    std::lock_guard<std::mutex> guard(mutex_);
    if (!done_) {
      return BT::NodeStatus::RUNNING;
    }
    if (success_) {
      return BT::NodeStatus::SUCCESS;
    }
    context_->set_failure(error_.empty() ? "action failed" : error_);
    return BT::NodeStatus::FAILURE;
  }

  void onHalted() override
  {
    std::lock_guard<std::mutex> guard(mutex_);
    if (goal_handle_) {
      client_->async_cancel_goal(goal_handle_);
    }
  }

protected:
  virtual std::optional<typename ActionT::Goal> make_goal() = 0;
  virtual bool result_success(const typename ActionT::Result & result) const = 0;
  virtual std::string result_error(const typename ActionT::Result & result) const = 0;
  std::shared_ptr<rclcpp::Node> node_;
  std::shared_ptr<MissionContext> context_;

private:
  typename Client::SharedPtr client_;
  std::mutex mutex_;
  GoalHandlePtr goal_handle_;
  bool done_{false};
  bool success_{false};
  std::string error_;
};

class PickObject final : public RosActionNode<hl_msgs::action::Pick>
{
public:
  using Base = RosActionNode<hl_msgs::action::Pick>;
  PickObject(const std::string & name, const BT::NodeConfig & config)
  : Base(name, config, "/hl/manipulation/pick") {}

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
      context_->set_failure("Pick node is missing pose, size or grasp mode");
      return std::nullopt;
    }
    context_->set_step("pick");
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

  std::string result_error(const hl_msgs::action::Pick::Result & result) const override
  {
    return result.failure_reason.empty() ? "Pick did not verify is_holding" : result.failure_reason;
  }
};

class PlaceObject final : public RosActionNode<hl_msgs::action::Place>
{
public:
  using Base = RosActionNode<hl_msgs::action::Place>;
  PlaceObject(const std::string & name, const BT::NodeConfig & config)
  : Base(name, config, "/hl/manipulation/place") {}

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
      context_->set_failure("Place node is missing pose, size or grasp mode");
      return std::nullopt;
    }
    context_->set_step("place");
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

  std::string result_error(const hl_msgs::action::Place::Result & result) const override
  {
    return result.failure_reason.empty() ? "Place did not verify is_placed" : result.failure_reason;
  }
};

class MissionManager : public rclcpp::Node
{
public:
  using Mission = hl_msgs::action::ExecuteMission;
  using GoalHandle = rclcpp_action::ServerGoalHandle<Mission>;

  MissionManager()
  : Node("hl_mission_manager"), detections_(std::make_shared<DetectionCache>())
  {
    declare_parameter("bt_xml", "");
    declare_parameter("default_grasp_mode", "assisted");
    declare_parameter("groot_port", 1667);
    declare_parameter("groot_enabled", true);
    auto xml = get_parameter("bt_xml").as_string();
    if (xml.empty()) {
      xml = std::string(ament_index_cpp::get_package_share_directory("hl_orchestration")) +
        "/trees/stationary_mission.xml";
    }
    tree_file_ = xml;
    default_mode_ = get_parameter("default_grasp_mode").as_string();
    groot_port_ = static_cast<unsigned>(get_parameter("groot_port").as_int());
    groot_enabled_ = get_parameter("groot_enabled").as_bool();

    status_pub_ = create_publisher<hl_msgs::msg::MissionStatus>("/hl/mission/status", 10);
    event_pub_ = create_publisher<hl_msgs::msg::MissionEvent>("/hl/events", 20);
    detection_sub_ = create_subscription<vision_msgs::msg::Detection3DArray>(
      "/hl/objects", 10,
      [cache = detections_](const vision_msgs::msg::Detection3DArray::SharedPtr message) {
        cache->update(message);
      });
    scenario_sub_ = create_subscription<std_msgs::msg::String>(
      "/hl/sim/scenario", rclcpp::QoS(1).transient_local().reliable(),
      [this](const std_msgs::msg::String::SharedPtr message) {
        try {
          auto parsed = YAML::Load(message->data);
          const auto slot_pose = parsed["slot_pose"];
          RCLCPP_INFO(
            get_logger(),
            "received scenario record (%zu bytes): root_map=%s "
            "slot_pose_sequence=%s slot_pose_size=%zu",
            message->data.size(), parsed.IsMap() ? "true" : "false",
            slot_pose.IsSequence() ? "true" : "false", slot_pose.size());
          std::lock_guard<std::mutex> guard(scenario_mutex_);
          scenario_ = std::move(parsed);
        } catch (const std::exception & error) {
          RCLCPP_ERROR(get_logger(), "failed to parse scenario record: %s", error.what());
        }
      });
    estop_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/hl/safety/estop", rclcpp::QoS(1).transient_local().reliable(),
      [this](const std_msgs::msg::Bool::SharedPtr message) {estop_.store(message->data);});

    action_server_ = rclcpp_action::create_server<Mission>(
      this, "/hl/mission/execute",
      std::bind(&MissionManager::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&MissionManager::handle_cancel, this, std::placeholders::_1),
      std::bind(&MissionManager::handle_accepted, this, std::placeholders::_1));
    publish_idle();
  }

  ~MissionManager() override
  {
    std::lock_guard<std::mutex> guard(thread_mutex_);
    for (auto & thread : workers_) {
      if (thread.joinable()) {thread.join();}
    }
  }

private:
  rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID &, std::shared_ptr<const Mission::Goal> goal)
  {
    std::lock_guard<std::mutex> guard(mission_mutex_);
    if (mission_active_ || estop_.load()) {
      RCLCPP_WARN(get_logger(), "mission goal rejected (mission_active=%d, estop=%d)",
        mission_active_, estop_.load());
      return rclcpp_action::GoalResponse::REJECT;
    }
    if (!goal->grasp_mode.empty() && goal->grasp_mode != "assisted" &&
      goal->grasp_mode != "physics")
    {
      return rclcpp_action::GoalResponse::REJECT;
    }
    if (!goal->object_source.empty() && goal->object_source != "sim_ground_truth" &&
      goal->object_source != "fiducial")
    {
      return rclcpp_action::GoalResponse::REJECT;
    }
    mission_active_ = true;
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<GoalHandle>)
  {
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handle_accepted(const std::shared_ptr<GoalHandle> goal)
  {
    std::lock_guard<std::mutex> guard(thread_mutex_);
    workers_.emplace_back([this, goal]() {run_mission(goal);});
  }

  void publish_idle()
  {
    hl_msgs::msg::MissionStatus status;
    status.header.stamp = now();
    status.state = hl_msgs::msg::MissionStatus::IDLE;
    status.current_step = "idle";
    status.message = "ready";
    status_pub_->publish(status);
  }

  void publish_event(
    const std::string & mission_id, uint8_t severity,
    const std::string & name, const std::string & detail)
  {
    hl_msgs::msg::MissionEvent event;
    event.header.stamp = now();
    event.mission_id = mission_id;
    event.name = name;
    event.severity = severity;
    event.detail = detail;
    event_pub_->publish(event);
  }

  geometry_msgs::msg::PoseStamped scenario_target() const
  {
    std::lock_guard<std::mutex> guard(scenario_mutex_);
    const auto values = scenario_["slot_pose"];
    if (!scenario_.IsMap() || !values.IsSequence() || values.size() != 4) {
      throw std::runtime_error(
              "scenario slot pose is invalid (root_map=" +
              std::string(scenario_.IsMap() ? "true" : "false") + ", slot_pose_sequence=" +
              (values.IsSequence() ? "true" : "false") + ", slot_pose_size=" +
              std::to_string(values.size()) + ")");
    }
    geometry_msgs::msg::PoseStamped target;
    target.header.frame_id = "map";
    target.pose.position.x = values[0].as<double>();
    target.pose.position.y = values[1].as<double>();
    target.pose.position.z = values[2].as<double>();
    const double yaw = values[3].as<double>();
    target.pose.orientation.z = std::sin(yaw / 2.0);
    target.pose.orientation.w = std::cos(yaw / 2.0);
    return target;
  }

  geometry_msgs::msg::Vector3 scenario_size() const
  {
    std::lock_guard<std::mutex> guard(scenario_mutex_);
    if (!scenario_ || !scenario_["box"]["size"] || scenario_["box"]["size"].size() != 3) {
      throw std::runtime_error("scenario box size is unavailable");
    }
    geometry_msgs::msg::Vector3 size;
    size.x = scenario_["box"]["size"][0].as<double>();
    size.y = scenario_["box"]["size"][1].as<double>();
    size.z = scenario_["box"]["size"][2].as<double>();
    return size;
  }

  void publish_running(
    const std::shared_ptr<GoalHandle> & goal,
    const std::shared_ptr<MissionContext> & context,
    const std::string & mission_id, float progress)
  {
    const std::string step = context->current_step();
    hl_msgs::msg::MissionStatus status;
    status.header.stamp = now();
    status.mission_id = mission_id;
    status.state = hl_msgs::msg::MissionStatus::RUNNING;
    status.current_step = step;
    status.progress = progress;
    status.message = step;
    status_pub_->publish(status);
    auto feedback = std::make_shared<Mission::Feedback>();
    feedback->current_step = step;
    feedback->progress = progress;
    feedback->message = step;
    goal->publish_feedback(feedback);
  }

  void run_mission(const std::shared_ptr<GoalHandle> & goal)
  {
    const auto started = std::chrono::steady_clock::now();
    const auto request = goal->get_goal();
    const std::string mission_id = request->mission_id.empty() ? "p1_mission" : request->mission_id;
    const std::string mode = request->grasp_mode.empty() ? default_mode_ : request->grasp_mode;
    const std::string source = request->object_source.empty() ? "sim_ground_truth" :
      request->object_source;
    auto result = std::make_shared<Mission::Result>();
    result->grasp_mode = mode;
    result->object_source = source;
    auto context = std::make_shared<MissionContext>();
    try {
      const auto scenario_deadline = std::chrono::steady_clock::now() + 15s;
      bool scenario_ready = false;
      while (rclcpp::ok() && std::chrono::steady_clock::now() < scenario_deadline) {
        {
          std::lock_guard<std::mutex> guard(scenario_mutex_);
          const auto slot_pose = scenario_["slot_pose"];
          scenario_ready = scenario_.IsMap() && slot_pose.IsSequence() && slot_pose.size() == 4;
        }
        if (scenario_ready) {
          break;
        }
        std::this_thread::sleep_for(50ms);
      }
      if (!scenario_ready) {
        throw std::runtime_error("/hl/sim/scenario did not arrive within 15 seconds");
      }
      {
        std::lock_guard<std::mutex> guard(scenario_mutex_);
        scenario_ready = static_cast<bool>(scenario_);
      }
      if (!scenario_ready) {
        throw std::runtime_error("/hl/sim/scenario was lost before the mission started");
      }
      BT::BehaviorTreeFactory factory;
      factory.registerNodeType<DetectObject>("DetectObject");
      factory.registerNodeType<PickObject>("Pick");
      factory.registerNodeType<PlaceObject>("Place");
      auto blackboard = BT::Blackboard::create();
      blackboard->set("node", std::static_pointer_cast<rclcpp::Node>(shared_from_this()));
      blackboard->set("detection_cache", detections_);
      blackboard->set("mission_context", context);
      blackboard->set("grasp_mode", mode);
      blackboard->set("object_source", source);
      blackboard->set("target_pose", scenario_target());
      auto size = request->object_size;
      if (size.x <= 0.0 || size.y <= 0.0 || size.z <= 0.0) {
        size = scenario_size();
      }
      blackboard->set("object_size", size);

      if (!request->target_pose.header.frame_id.empty()) {
        blackboard->set("target_pose", request->target_pose);
      }
      publish_event(mission_id, hl_msgs::msg::MissionEvent::INFO, "MISSION_STARTED",
                    "grasp_mode=" + mode + "; object_source=" + source);
      auto tree = factory.createTreeFromFile(tree_file_, blackboard);
      std::unique_ptr<BT::Groot2Publisher> groot;
      if (groot_enabled_) {
        groot = std::make_unique<BT::Groot2Publisher>(tree, groot_port_, "127.0.0.1");
      }
      BT::NodeStatus tree_status = BT::NodeStatus::RUNNING;
      while (rclcpp::ok() && tree_status == BT::NodeStatus::RUNNING) {
        if (goal->is_canceling() || estop_.load()) {
          context->set_failure(goal->is_canceling() ? "mission canceled" : "E-stop engaged");
          tree.haltTree();
          break;
        }
        tree_status = tree.tickOnce();
        const auto step = context->current_step();
        const float progress = step == "detect_object" ? 0.10F :
          (step == "pick" ? 0.38F : (step == "place" ? 0.72F : 0.02F));
        publish_running(goal, context, mission_id, progress);
        std::this_thread::sleep_for(50ms);
      }
      result->success = tree_status == BT::NodeStatus::SUCCESS;
      result->state = result->success ? hl_msgs::msg::MissionStatus::SUCCEEDED :
        (goal->is_canceling() ? hl_msgs::msg::MissionStatus::CANCELED :
        hl_msgs::msg::MissionStatus::FAILED);
      if (!result->success) {
        result->failure_reason = context->failure_reason();
        if (result->failure_reason.empty()) {
          result->failure_reason = goal->is_canceling() ? "mission canceled" :
            "behaviour tree returned failure";
        }
      }
    } catch (const std::exception & error) {
      result->success = false;
      result->state = hl_msgs::msg::MissionStatus::FAILED;
      result->failure_reason = error.what();
      RCLCPP_ERROR(get_logger(), "mission %s failed: %s", mission_id.c_str(), error.what());
    } catch (...) {
      result->success = false;
      result->state = hl_msgs::msg::MissionStatus::FAILED;
      result->failure_reason = "unknown unhandled exception";
      RCLCPP_ERROR(get_logger(), "mission %s failed with unknown exception", mission_id.c_str());
    }
    result->duration_s = std::chrono::duration<float>(
      std::chrono::steady_clock::now() - started).count();
    hl_msgs::msg::MissionStatus final_status;
    final_status.header.stamp = now();
    final_status.mission_id = mission_id;
    final_status.state = result->state;
    final_status.current_step = result->success ? "complete" : "failed";
    final_status.progress = result->success ? 1.0F : 0.0F;
    final_status.message = result->success ? "mission succeeded" : result->failure_reason;
    status_pub_->publish(final_status);
    const auto severity = result->success ? hl_msgs::msg::MissionEvent::INFO :
      hl_msgs::msg::MissionEvent::ERROR;
    publish_event(mission_id, severity, result->success ? "MISSION_SUCCEEDED" : "MISSION_FAILED",
                  result->success ? "" : result->failure_reason);
    if (goal->is_canceling()) {
      goal->canceled(result);
    } else if (result->success) {
      goal->succeed(result);
    } else {
      goal->abort(result);
    }
    {
      std::lock_guard<std::mutex> guard(mission_mutex_);
      mission_active_ = false;
    }
  }

  std::string tree_file_;
  std::string default_mode_;
  unsigned groot_port_{1667};
  bool groot_enabled_{true};
  std::atomic_bool estop_{false};
  mutable std::mutex scenario_mutex_;
  YAML::Node scenario_;
  std::shared_ptr<DetectionCache> detections_;
  std::mutex mission_mutex_;
  bool mission_active_{false};
  std::mutex thread_mutex_;
  std::vector<std::thread> workers_;
  rclcpp::Publisher<hl_msgs::msg::MissionStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<hl_msgs::msg::MissionEvent>::SharedPtr event_pub_;
  rclcpp::Subscription<vision_msgs::msg::Detection3DArray>::SharedPtr detection_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr scenario_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp_action::Server<Mission>::SharedPtr action_server_;
};

}  // namespace hl_orchestration

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<hl_orchestration::MissionManager>();
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
  executor.add_node(node);
  executor.spin();
  executor.remove_node(node);
  rclcpp::shutdown();
  return 0;
}
