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
#include <cstddef>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <hl_msgs/action/execute_mission.hpp>
#include <hl_msgs/msg/mission_event.hpp>
#include <hl_msgs/msg/mission_status.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <vision_msgs/msg/detection3_d_array.hpp>

#include "mission_context.hpp"
#include "recover.hpp"
#include "skill_nodes.hpp"

namespace hl_orchestration
{

class MissionManager : public rclcpp::Node
{
public:
  using Mission = hl_msgs::action::ExecuteMission;
  using GoalHandle = rclcpp_action::ServerGoalHandle<Mission>;

  MissionManager()
  : Node("hl_mission_manager"), detections_(std::make_shared<DetectionCache>(get_clock())),
    stations_(std::make_shared<DetectionCache>(get_clock()))
  {
    declare_parameter("bt_xml", "stationary_mission");
    // The camera sees the box on the table from viewing_distance, and in the truck from
    // checking_distance; station_distance leaves room to turn with the box. The walking robot needs
    // to stand closer to see, and farther away to turn (hl_gazebo config/p4_warehouse.yaml).
    declare_parameter("viewing_distance", 0.5);
    declare_parameter("checking_distance", 0.5);
    declare_parameter("station_distance", 0.5);
    // "map": the slot stands where the scenario says. "lidar": hl_navigation measures it on the
    // truck walls, because a localization error would otherwise move it.
    declare_parameter("slot_source", "map");
    declare_parameter("default_grasp_mode", "assisted");
    declare_parameter("groot_port", 1667);
    declare_parameter("groot_enabled", true);
    // The name of a tree in this package, or the path of a file.
    tree_file_ = get_parameter("bt_xml").as_string();
    if (tree_file_.find('/') == std::string::npos) {
      tree_file_ = ament_index_cpp::get_package_share_directory("hl_orchestration") + "/trees/" +
        tree_file_ + ".xml";
    }
    viewing_distance_ = get_parameter("viewing_distance").as_double();
    checking_distance_ = get_parameter("checking_distance").as_double();
    station_distance_ = get_parameter("station_distance").as_double();
    if (checking_distance_ > station_distance_) {
      throw std::invalid_argument("checking_distance must not exceed station_distance");
    }
    slot_source_ = get_parameter("slot_source").as_string();
    if (slot_source_ != "map" && slot_source_ != "lidar") {
      throw std::invalid_argument("slot_source must be map or lidar, not " + slot_source_);
    }
    default_mode_ = get_parameter("default_grasp_mode").as_string();
    groot_port_ = static_cast<unsigned>(get_parameter("groot_port").as_int());
    groot_enabled_ = get_parameter("groot_enabled").as_bool();

    status_pub_ = create_publisher<hl_msgs::msg::MissionStatus>("/hl/mission/status", 10);
    // Transient local: the recorder may connect after the mission has started.
    event_pub_ = create_publisher<hl_msgs::msg::MissionEvent>(
      "/hl/events", rclcpp::QoS(50).reliable().transient_local());
    detection_sub_ = create_subscription<vision_msgs::msg::Detection3DArray>(
      "/hl/objects", 10,
      [cache = detections_](const vision_msgs::msg::Detection3DArray::SharedPtr message) {
        cache->update(message);
      });
    station_sub_ = create_subscription<vision_msgs::msg::Detection3DArray>(
      "/hl/stations", 10,
      [cache = stations_](const vision_msgs::msg::Detection3DArray::SharedPtr message) {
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
      [this](const std_msgs::msg::Bool::SharedPtr message) {
        std::lock_guard<std::mutex> guard(mission_mutex_);
        estop_ = message->data;
        if (estop_) {
          paused_ = true;     // until the operator has reset the E-stop and resumes the mission
        }
      });
    arms_sub_ = create_subscription<std_msgs::msg::String>(
      "/hl/manipulation/arms", rclcpp::QoS(1).transient_local().reliable(),
      [this](const std_msgs::msg::String::SharedPtr message) {
        holding_.store(message->data == "holding");
      });
    pause_server_ = create_pause_service("/hl/mission/pause", true);
    resume_server_ = create_pause_service("/hl/mission/resume", false);

    action_server_ = rclcpp_action::create_server<Mission>(
      this, "/hl/mission/execute",
      std::bind(&MissionManager::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&MissionManager::handle_cancel, this, std::placeholders::_1),
      std::bind(&MissionManager::handle_accepted, this, std::placeholders::_1));
    publish_idle();
  }

  ~MissionManager() override {stop();}

  /// End a running mission: cancel its skills and send its result. Needs a valid ROS context.
  void stop()
  {
    stopping_ = true;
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
    if (mission_active_ || estop_ || stopping_) {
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
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr create_pause_service(
    const std::string & name, const bool pause)
  {
    return create_service<std_srvs::srv::Trigger>(
      name, [this, pause](const std_srvs::srv::Trigger::Request::SharedPtr,
      std_srvs::srv::Trigger::Response::SharedPtr response) {
        std::lock_guard<std::mutex> guard(mission_mutex_);
        response->success = false;
        if (!mission_active_) {
          response->message = "no mission is running";
        } else if (paused_ == pause) {
          response->message = pause ? "already paused" : "not paused";
        } else if (estop_) {
          response->message = "the E-stop is engaged: reset it first";
        } else {
          paused_ = pause;
          response->success = true;
          response->message = pause ? "pausing" : "resuming";
        }
      });
  }

  rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<GoalHandle>)
  {
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handle_accepted(const std::shared_ptr<GoalHandle> goal)
  {
    {
      // Not in handle_goal: rclcpp drops the goal when its answer cannot reach the client, and a
      // mission that never starts would block all later ones.
      std::lock_guard<std::mutex> guard(mission_mutex_);
      mission_active_ = true;
      paused_ = estop_.load();     // it may have engaged since handle_goal
    }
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

  // [x, y, yaw] where the robot stands at a station; the origin when the scene has no stations.
  std::vector<double> scenario_station(const std::string & name) const
  {
    std::lock_guard<std::mutex> guard(scenario_mutex_);
    if (!scenario_[name] || scenario_[name].size() != 3) {
      return {0.0, 0.0, 0.0};
    }
    return scenario_[name].as<std::vector<double>>();
  }

  // The waypoint `distance` in front of a station and `aside` to the robot's left: the robot needs
  // room to turn at the furniture.
  static geometry_msgs::msg::PoseStamped waypoint(
    const std::vector<double> & station, const double distance, const double aside = 0.0)
  {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "map";
    pose.pose.position.x = station[0] - distance * std::cos(station[2]) -
      aside * std::sin(station[2]);
    pose.pose.position.y = station[1] - distance * std::sin(station[2]) +
      aside * std::cos(station[2]);
    pose.pose.orientation.z = std::sin(station[2] / 2.0);
    pose.pose.orientation.w = std::cos(station[2] / 2.0);
    return pose;
  }

  std::string scenario_box_name() const
  {
    std::lock_guard<std::mutex> guard(scenario_mutex_);
    // A station record without a box (the P3 world) keeps the default name.
    // yaml-cpp throws on indexing a missing node, so test each level first.
    const auto box = scenario_ ? scenario_["box"] : YAML::Node();
    if (!box || !box.IsMap() || !box["name"]) {
      return "box";
    }
    return box["name"].as<std::string>();
  }

  geometry_msgs::msg::Vector3 scenario_size() const
  {
    std::lock_guard<std::mutex> guard(scenario_mutex_);
    const auto box = scenario_ ? scenario_["box"] : YAML::Node();
    if (!box || !box.IsMap() || !box["size"] || box["size"].size() != 3) {
      throw std::runtime_error("scenario box size is unavailable");
    }
    geometry_msgs::msg::Vector3 size;
    size.x = box["size"][0].as<double>();
    size.y = box["size"][1].as<double>();
    size.z = box["size"][2].as<double>();
    return size;
  }

  void publish_running(
    const std::shared_ptr<GoalHandle> & goal,
    const std::shared_ptr<MissionContext> & context,
    const std::string & mission_id, float progress)
  {
    const std::string step = context->step();
    const bool paused = paused_;
    const std::string message = !paused ? step :
      (estop_ ? "E-stop engaged: reset it, then resume" : "paused: resume to continue");
    hl_msgs::msg::MissionStatus status;
    status.header.stamp = now();
    status.mission_id = mission_id;
    status.state = paused ? hl_msgs::msg::MissionStatus::PAUSED :
      (context->recoveries > 0 ? hl_msgs::msg::MissionStatus::RECOVERING :
      hl_msgs::msg::MissionStatus::RUNNING);
    status.current_step = step;
    status.progress = progress;
    status.message = message;
    status_pub_->publish(status);
    auto feedback = std::make_shared<Mission::Feedback>();
    feedback->current_step = step;
    feedback->progress = progress;
    feedback->message = message;
    goal->publish_feedback(feedback);
  }

  // What the trees read: the stations and the box of the scene, and the wishes of the goal.
  BT::Blackboard::Ptr fill_blackboard(
    const Mission::Goal & request, const std::shared_ptr<MissionContext> & context,
    const std::string & mode, const std::string & source)
  {
    auto blackboard = BT::Blackboard::create();
    blackboard->set("node", std::static_pointer_cast<rclcpp::Node>(shared_from_this()));
    blackboard->set("detection_cache", detections_);
    blackboard->set("mission_context", context);
    blackboard->set("grasp_mode", mode);
    blackboard->set("object_source", source);
    blackboard->set("object_id", scenario_box_name());
    for (const std::string station : {"pick_station", "place_station"}) {
      const auto pose = scenario_station(station);
      blackboard->set(station + "_front", waypoint(pose, station_distance_));
      blackboard->set(station + "_view", waypoint(pose, viewing_distance_));
      blackboard->set(station + "_heading", pose[2]);
    }
    blackboard->set(
      "second_viewpoint",
      waypoint(scenario_station("pick_station"), viewing_distance_, VIEWPOINT_ASIDE));
    blackboard->set("checking_distance", checking_distance_);
    blackboard->set("station_distance", station_distance_);
    blackboard->set("remaining_distance", station_distance_ - checking_distance_);
    blackboard->set("start", waypoint(scenario_station("start_pose"), 0.0));
    auto look_aside = waypoint({0.0, 0.0, LOOK_ASIDE}, 0.0);
    look_aside.header.frame_id = "base_footprint";     // from wherever the robot stands then
    blackboard->set("look_aside", look_aside);
    auto size = request.object_size;
    if (size.x <= 0.0 || size.y <= 0.0 || size.z <= 0.0) {
      size = scenario_size();
    }
    blackboard->set("object_size", size);
    const auto target =
      request.target_pose.header.frame_id.empty() ? scenario_target() : request.target_pose;
    blackboard->set("target_pose", target);
    blackboard->set("station_cache", stations_);
    blackboard->set("slot_object_id", std::string(slot_source_ == "lidar" ? "truck_slot" : ""));
    blackboard->set("slot_pose", target);    // LocateSlot replaces it with the measured one
    return blackboard;
  }

  // Run a tree until it ends or the operator cancels. A pause or an E-stop cancels the running
  // skills, and the resume starts them again. Returns whether the tree succeeded.
  bool run_tree(
    BT::Tree & tree, const std::shared_ptr<GoalHandle> & goal,
    const std::shared_ptr<MissionContext> & context, const std::string & mission_id)
  {
    // Progress counts the steps of the tree: its action nodes, in the order of the file.
    std::vector<std::string> steps;
    tree.applyVisitor([&steps](const BT::TreeNode * tree_node) {
        if (dynamic_cast<const BT::StatefulActionNode *>(tree_node)) {
          steps.push_back(tree_node->name());
        }
      });
    bool was_paused = false;
    while (rclcpp::ok()) {
      if (goal->is_canceling() || stopping_) {
        tree.haltTree();
        context->set_failure(
          "CANCELED", stopping_ ? "the mission manager was stopped" : "mission canceled");
        return false;
      }
      const bool paused = paused_;
      if (paused != was_paused) {
        publish_event(mission_id, hl_msgs::msg::MissionEvent::INFO,
                      paused ? "MISSION_PAUSED" : "MISSION_RESUMED", context->step());
        if (paused) {
          tree.applyVisitor([](BT::TreeNode * tree_node) {
              auto * const step = dynamic_cast<Suspendable *>(tree_node);
              if (step && tree_node->status() == BT::NodeStatus::RUNNING) {
                step->suspend();
              }
            });
        }
        was_paused = paused;
      }
      if (!paused) {
        const auto status = tree.tickOnce();
        if (status != BT::NodeStatus::RUNNING) {
          return status == BT::NodeStatus::SUCCESS;
        }
      }
      const auto index = std::find(steps.begin(), steps.end(), context->step()) - steps.begin();
      const float progress = index == static_cast<std::ptrdiff_t>(steps.size()) ? 0.0F :
        static_cast<float>(index) / static_cast<float>(steps.size());
      publish_running(goal, context, mission_id, progress);
      std::this_thread::sleep_for(50ms);
    }
    return false;
  }

  void run_mission(const std::shared_ptr<GoalHandle> & goal)
  {
    // Without a /clock message the ROS clock reads zero, and every stamp and duration is wrong.
    const bool clock_ready = get_clock()->wait_until_started(rclcpp::Duration(15s));
    const auto started = now();
    const auto request = goal->get_goal();
    const std::string mission_id = request->mission_id.empty() ? "mission" : request->mission_id;
    const std::string mode = request->grasp_mode.empty() ? default_mode_ : request->grasp_mode;
    const std::string source = request->object_source.empty() ? "sim_ground_truth" :
      request->object_source;
    auto result = std::make_shared<Mission::Result>();
    result->grasp_mode = mode;
    result->object_source = source;
    auto context = std::make_shared<MissionContext>();
    Failure failure;
    try {
      if (!clock_ready) {
        throw std::runtime_error("/clock did not arrive within 15 seconds");
      }
      const auto scenario_deadline = std::chrono::steady_clock::now() + 15s;
      bool scenario_ready = false;
      while (!stopping_ && std::chrono::steady_clock::now() < scenario_deadline) {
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
      factory.registerNodeType<NavigateToPose>("NavigateToPose");
      factory.registerNodeType<ApproachObject>("ApproachObject");
      factory.registerNodeType<Retreat>("Retreat");
      factory.registerNodeType<SetPosture>("SetPosture");
      factory.registerNodeType<Wait>("Wait");
      factory.registerNodeType<IsHolding>("IsHolding");
      factory.registerNodeType<HasBox>("HasBox");
      factory.registerNodeType<IsPlaced>("IsPlaced");
      factory.registerNodeType<LocateSlot>("LocateSlot");
      factory.registerNodeType<Recover>("Recover");
      context->holding = [this]() {return holding_.load();};
      context->on_recovery = [this, &mission_id](const std::string & detail) {
          publish_event(mission_id, hl_msgs::msg::MissionEvent::WARNING, "RECOVERY", detail);
        };
      const auto blackboard = fill_blackboard(*request, context, mode, source);
      publish_event(mission_id, hl_msgs::msg::MissionEvent::INFO, "MISSION_STARTED",
                    "grasp_mode=" + mode + "; object_source=" + source);
      auto tree = factory.createTreeFromFile(tree_file_, blackboard);
      std::unique_ptr<BT::Groot2Publisher> groot;
      if (groot_enabled_) {
        groot = std::make_unique<BT::Groot2Publisher>(tree, groot_port_, "127.0.0.1");
      }
      result->success = run_tree(tree, goal, context, mission_id);
      failure = context->failure();
      // A step failed: leave it and the box in a safe state. The result
      // keeps the reason of the failure, not of the abort.
      const auto trees = factory.registeredBehaviorTrees();
      if (!result->success && !goal->is_canceling() && !stopping_ &&
        std::find(trees.begin(), trees.end(), "SafeAbort") != trees.end())
      {
        publish_event(mission_id, hl_msgs::msg::MissionEvent::WARNING, "SAFE_ABORT",
                      failure.code + ": " + failure.reason);
        auto abort = factory.createTree("SafeAbort", blackboard);
        ++context->recoveries;
        if (!run_tree(abort, goal, context, mission_id)) {
          failure.reason += "; safe abort: " + context->failure().reason;
        }
      }
      if (!result->success && holding_) {
        failure.reason += "; the robot still holds the box";
      }
    } catch (const std::exception & error) {
      result->success = false;
      failure = {"INTERNAL", error.what()};
      RCLCPP_ERROR(get_logger(), "mission %s failed: %s", mission_id.c_str(), error.what());
    } catch (...) {
      result->success = false;
      failure = {"INTERNAL", "unknown unhandled exception"};
      RCLCPP_ERROR(get_logger(), "mission %s failed with unknown exception", mission_id.c_str());
    }
    result->state = result->success ? hl_msgs::msg::MissionStatus::SUCCEEDED :
      (goal->is_canceling() ? hl_msgs::msg::MissionStatus::CANCELED :
      hl_msgs::msg::MissionStatus::FAILED);
    if (!result->success) {
      result->failure_code = failure.code;
      result->failure_reason = failure.reason.empty() ? "behaviour tree returned failure" :
        failure.reason;
    }
    result->duration_s = static_cast<float>((now() - started).seconds());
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
                  result->success ? "" : result->failure_code + ": " + result->failure_reason);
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

  static constexpr double VIEWPOINT_ASIDE = 0.25;     // m, inside the range of the approach
  static constexpr double LOOK_ASIDE = 1.75;         // rad, more than the box hides on each side

  std::string tree_file_;
  double viewing_distance_{0.5};
  double checking_distance_{0.5};
  double station_distance_{0.5};
  std::string slot_source_{"map"};
  std::string default_mode_;
  unsigned groot_port_{1667};
  bool groot_enabled_{true};
  std::atomic_bool estop_{false};
  std::atomic_bool holding_{false};
  std::atomic_bool paused_{false};
  std::atomic_bool stopping_{false};
  mutable std::mutex scenario_mutex_;
  YAML::Node scenario_;
  std::shared_ptr<DetectionCache> detections_;
  std::shared_ptr<DetectionCache> stations_;
  std::mutex mission_mutex_;
  bool mission_active_{false};
  std::mutex thread_mutex_;
  std::vector<std::thread> workers_;
  rclcpp::Publisher<hl_msgs::msg::MissionStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<hl_msgs::msg::MissionEvent>::SharedPtr event_pub_;
  rclcpp::Subscription<vision_msgs::msg::Detection3DArray>::SharedPtr detection_sub_;
  rclcpp::Subscription<vision_msgs::msg::Detection3DArray>::SharedPtr station_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr scenario_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr arms_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr pause_server_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr resume_server_;
  rclcpp_action::Server<Mission>::SharedPtr action_server_;
};

}  // namespace hl_orchestration

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<hl_orchestration::MissionManager>();
  // Ctrl-C closes the ROS context, and a mission that still runs would then use dead clients.
  rclcpp::contexts::get_global_default_context()->add_pre_shutdown_callback(
    [&node]() {node->stop();});
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
  executor.add_node(node);
  executor.spin();
  executor.remove_node(node);
  rclcpp::shutdown();
  return 0;
}
