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

/**
 * All Nav2 servers in one process (configuration: config/nav2.yaml).
 *
 *     nav2_servers [--localization none|amcl] --ros-args ...
 *
 * A standard component container loads each node through a service. During the busy start of the
 * simulation, ROS 2 sometimes drops the answer to such a request, and Launch then waits forever.
 * This container loads its nodes itself, so there is no answer to lose. With amcl it also loads
 * AMCL, which then publishes map -> odom. The lifecycle manager starts exactly the loaded servers.
 */

#include <algorithm>
#include <cstdlib>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <composition_interfaces/srv/load_node.hpp>
#include <rcl_interfaces/msg/parameter.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/component_manager_isolated.hpp>

namespace hl_navigation
{

struct Server
{
  std::string package;
  std::string plugin;
  std::string name;
  std::vector<std::string> remap_rules;
};

// The servers also stop in this order. The collision monitor comes first: the last velocity of a
// stopping controller would crash it while it cleans up. The lifecycle manager comes last, because
// it starts the others.
const std::vector<Server> SERVERS = {
  {"nav2_collision_monitor", "nav2_collision_monitor::CollisionMonitor", "collision_monitor", {}},
  {"nav2_map_server", "nav2_map_server::MapServer", "map_server", {}},
  {"nav2_controller", "nav2_controller::ControllerServer", "controller_server",
    {"cmd_vel:=/hl/navigation/cmd_vel_raw"}},
  {"nav2_planner", "nav2_planner::PlannerServer", "planner_server", {}},
  {"nav2_bt_navigator", "nav2_bt_navigator::BtNavigator", "bt_navigator", {}},
  {"nav2_lifecycle_manager", "nav2_lifecycle_manager::LifecycleManager",
    "lifecycle_manager_navigation", {}},
};

// AMCL starts after the map server, whose map it matches the scans against.
const Server AMCL = {"nav2_amcl", "nav2_amcl::AmclNode", "amcl", {}};

std::vector<Server> servers_for(const std::string & localization)
{
  std::vector<Server> servers = SERVERS;
  if (localization == "amcl") {
    const auto map_server = std::find_if(
      servers.begin(), servers.end(), [](const Server & server) {
        return server.name == "map_server";
      });
    servers.insert(map_server + 1, AMCL);
  } else if (localization != "none") {
    throw std::invalid_argument("--localization must be none or amcl, not " + localization);
  }
  return servers;
}

// The value after --localization among the arguments that are not ROS arguments.
std::string localization_argument(int argc, char ** argv)
{
  const auto arguments = rclcpp::remove_ros_arguments(argc, argv);
  const auto flag = std::find(arguments.begin(), arguments.end(), "--localization");
  if (flag == arguments.end()) {
    return "none";
  }
  if (flag + 1 == arguments.end()) {
    throw std::invalid_argument("--localization needs a value: none or amcl");
  }
  return *(flag + 1);
}

class Nav2Servers : public rclcpp_components::ComponentManagerIsolated<>
{
public:
  using ComponentManagerIsolated::ComponentManagerIsolated;

  void load(
    const Server & server, const std::vector<rcl_interfaces::msg::Parameter> & parameters = {})
  {
    const auto request = std::make_shared<composition_interfaces::srv::LoadNode::Request>();
    const auto response = std::make_shared<composition_interfaces::srv::LoadNode::Response>();
    request->package_name = server.package;
    request->plugin_name = server.plugin;
    request->node_name = server.name;
    request->remap_rules = server.remap_rules;
    request->parameters = parameters;
    on_load_node(nullptr, request, response);
    if (!response->success) {
      throw std::runtime_error("cannot load " + server.name + ": " + response->error_message);
    }
  }

protected:
  // Unlike a standard container, let the nodes read the parameter files of this process.
  rclcpp::NodeOptions create_node_options(
    const std::shared_ptr<composition_interfaces::srv::LoadNode::Request> request) override
  {
    return ComponentManagerIsolated::create_node_options(request).use_global_arguments(true);
  }
};

}  // namespace hl_navigation

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  const auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  const auto servers = std::make_shared<hl_navigation::Nav2Servers>(executor, "nav2_servers");
  try {
    const auto selected = hl_navigation::servers_for(
      hl_navigation::localization_argument(argc, argv));
    std::vector<std::string> managed;
    for (const auto & server : selected) {
      if (server.package != "nav2_lifecycle_manager") {
        servers->load(server);
        managed.push_back(server.name);
        continue;
      }
      // Parameters of a load request override the parameter files of the process.
      servers->load(server, {rclcpp::Parameter("node_names", managed).to_parameter_msg()});
    }
  } catch (const std::exception & error) {
    RCLCPP_FATAL(servers->get_logger(), "%s", error.what());
    rclcpp::shutdown();
    return EXIT_FAILURE;
  }
  executor->add_node(servers);
  executor->spin();
  rclcpp::shutdown();
  return EXIT_SUCCESS;
}
