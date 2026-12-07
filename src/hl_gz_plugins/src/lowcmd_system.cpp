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

#include "hl_gz_plugins/lowcmd_system.hpp"

#include <gz/msgs/imu.pb.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <gz/sim/components/Imu.hh>
#include <gz/sim/components/JointForceCmd.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointPositionReset.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Sensor.hh>
#include <gz/transport/Node.hh>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "hardware_interface/lexical_casts.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "hl_gz_plugins/pd_actuator.hpp"
#include "pluginlib/class_list_macros.hpp"

// gz_ros2_control 1.2.x exchanges interfaces through the raw-pointer StateInterface /
// CommandInterface API that hardware_interface 4.x marks deprecated. This system follows the
// stock GazeboSimSystem of the same version, so the deprecation warnings are silenced here.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"

namespace hl_gz_plugins
{

namespace
{

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr char kKp[] = "kp";
constexpr char kKd[] = "kd";

double param_or(
  const std::unordered_map<std::string, std::string> & params, const std::string & key,
  double fallback)
{
  const auto it = params.find(key);
  return it == params.end() ? fallback : hardware_interface::stod(it->second);
}

bool flag_or(
  const std::unordered_map<std::string, std::string> & params, const std::string & key,
  bool fallback)
{
  const auto it = params.find(key);
  if (it == params.end()) {
    return fallback;
  }
  return it->second == "true" || it->second == "True" || it->second == "1";
}

}  // namespace

struct JointData
{
  std::string name;
  gz::sim::Entity entity = gz::sim::kNullEntity;

  // Exported to ros2_control.
  MotorCommand command{kNaN, kNaN, kNaN, kNaN, kNaN};
  double state_position = 0.0;
  double state_velocity = 0.0;
  double state_effort = 0.0;

  double default_kp = 0.0;
  double default_kd = 0.0;
  double initial_position = 0.0;
  ActuatorModel model;
  CommandDelay delay;

  std::atomic<std::uint8_t> claimed{kClaimNone};
  std::uint8_t last_claimed = kClaimNone;
  bool ever_claimed = false;
  double hold_position = 0.0;
};

struct ImuData
{
  std::string name;
  std::string topic;
  gz::sim::Entity entity = gz::sim::kNullEntity;
  std::array<double, 10> exported{0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  std::array<double, 10> latest{0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  std::mutex mutex;

  void on_imu(const gz::msgs::IMU & msg)
  {
    std::lock_guard<std::mutex> lock(mutex);
    latest = {
      msg.orientation().x(), msg.orientation().y(), msg.orientation().z(), msg.orientation().w(),
      msg.angular_velocity().x(), msg.angular_velocity().y(), msg.angular_velocity().z(),
      msg.linear_acceleration().x(), msg.linear_acceleration().y(),
      msg.linear_acceleration().z()};
  }
};

struct Stats
{
  bool started = false;
  rclcpp::Time window_start_sim;
  std::chrono::steady_clock::time_point window_start_wall;
  std::uint64_t writes = 0;
  std::uint64_t reads = 0;
  std::uint64_t saturated_steps = 0;
  std::uint64_t total_writes = 0;
  double max_effort_ratio = 0.0;
  std::vector<bool> saturated_joint;
};

struct LowCmdSystem::Impl
{
  gz::sim::EntityComponentManager * ecm = nullptr;
  unsigned int update_rate = 0;
  std::vector<std::unique_ptr<JointData>> joints;
  std::vector<std::unique_ptr<ImuData>> imus;
  std::unordered_map<std::string, std::pair<std::size_t, std::uint8_t>> interface_bits;
  std::vector<hardware_interface::StateInterface> state_interfaces;
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  gz::transport::Node node;

  bool hold_until_claimed = true;
  double stats_period = 1.0;
  Stats stats;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr stats_pub;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_pub;
};

LowCmdSystem::LowCmdSystem()
: impl_(std::make_unique<Impl>())
{
}

LowCmdSystem::~LowCmdSystem() = default;

bool LowCmdSystem::initSim(
  rclcpp::Node::SharedPtr & model_nh,
  std::map<std::string, gz::sim::Entity> & joints,
  const hardware_interface::HardwareInfo & hardware_info,
  gz::sim::EntityComponentManager & ecm,
  unsigned int update_rate)
{
  nh_ = model_nh;
  impl_->ecm = &ecm;
  impl_->update_rate = update_rate;
  const auto logger = nh_->get_logger();
  const auto & hw = hardware_info.hardware_parameters;

  const auto delay_steps = static_cast<std::size_t>(param_or(hw, "command_delay_steps", 0.0));
  const double viscous = param_or(hw, "viscous_friction", 0.0);
  const double coulomb = param_or(hw, "coulomb_friction", 0.0);
  impl_->stats_period = param_or(hw, "stats_period", 1.0);
  impl_->hold_until_claimed = flag_or(hw, "hold_initial_until_claimed", true);

  if (hardware_info.joints.empty()) {
    RCLCPP_ERROR(logger, "hl_gz_lowcmd_system: no joints in the <ros2_control> tag");
    return false;
  }

  for (const auto & info : hardware_info.joints) {
    auto joint = std::make_unique<JointData>();
    joint->name = info.name;
    const auto it = joints.find(info.name);
    if (it == joints.end()) {
      RCLCPP_ERROR(logger, "Joint '%s' is not in the Gazebo model", info.name.c_str());
      return false;
    }
    joint->entity = it->second;

    if (info.parameters.count(kKp) == 0U || info.parameters.count(kKd) == 0U) {
      RCLCPP_ERROR(logger, "Joint '%s' needs <param name=\"kp\"> and \"kd\"", info.name.c_str());
      return false;
    }
    joint->default_kp = hardware_interface::stod(info.parameters.at(kKp));
    joint->default_kd = hardware_interface::stod(info.parameters.at(kKd));

    const auto limits = hardware_info.limits.find(info.name);
    joint->model.effort_limit = param_or(
      info.parameters, "effort_limit",
      (limits != hardware_info.limits.end() && limits->second.has_effort_limits) ?
      limits->second.max_effort : 0.0);
    joint->model.velocity_limit =
      (limits != hardware_info.limits.end() && limits->second.has_velocity_limits) ?
      limits->second.max_velocity : 0.0;
    joint->model.saturation_effort = param_or(info.parameters, "saturation_effort", 0.0);
    joint->model.viscous_friction = viscous;
    joint->model.coulomb_friction = coulomb;
    if (!(joint->model.effort_limit > 0.0)) {
      RCLCPP_ERROR(logger, "Joint '%s' has no effort limit", info.name.c_str());
      return false;
    }
    joint->delay = CommandDelay(delay_steps);

    for (const auto & state : info.state_interfaces) {
      if (state.name == hardware_interface::HW_IF_POSITION && !state.initial_value.empty()) {
        joint->initial_position = hardware_interface::stod(state.initial_value);
      }
    }
    joint->state_position = joint->initial_position;
    joint->hold_position = joint->initial_position;
    joint->command.position = joint->initial_position;

    if (!ecm.EntityHasComponentType(joint->entity, gz::sim::components::JointPosition().TypeId())) {
      ecm.CreateComponent(joint->entity, gz::sim::components::JointPosition());
    }
    if (!ecm.EntityHasComponentType(joint->entity, gz::sim::components::JointVelocity().TypeId())) {
      ecm.CreateComponent(joint->entity, gz::sim::components::JointVelocity());
    }
    ecm.CreateComponent(joint->entity, gz::sim::components::JointForceCmd({0.0}));
    ecm.CreateComponent(
      joint->entity, gz::sim::components::JointPositionReset({joint->initial_position}));

    impl_->joints.push_back(std::move(joint));
  }

  for (std::size_t j = 0; j < impl_->joints.size(); ++j) {
    auto & joint = *impl_->joints[j];
    const auto & info = hardware_info.joints[j];
    for (const auto & state : info.state_interfaces) {
      double * value = nullptr;
      if (state.name == hardware_interface::HW_IF_POSITION) {
        value = &joint.state_position;
      } else if (state.name == hardware_interface::HW_IF_VELOCITY) {
        value = &joint.state_velocity;
      } else if (state.name == hardware_interface::HW_IF_EFFORT) {
        value = &joint.state_effort;
      } else {
        RCLCPP_ERROR(
          logger, "Joint '%s': unsupported state interface '%s'", joint.name.c_str(),
          state.name.c_str());
        return false;
      }
      impl_->state_interfaces.emplace_back(joint.name, state.name, value);
    }
    for (const auto & command : info.command_interfaces) {
      double * value = nullptr;
      std::uint8_t bit = kClaimNone;
      if (command.name == hardware_interface::HW_IF_POSITION) {
        value = &joint.command.position;
        bit = kClaimPosition;
      } else if (command.name == hardware_interface::HW_IF_VELOCITY) {
        value = &joint.command.velocity;
        bit = kClaimVelocity;
      } else if (command.name == hardware_interface::HW_IF_EFFORT) {
        value = &joint.command.effort;
        bit = kClaimEffort;
      } else if (command.name == kKp) {
        value = &joint.command.kp;
        bit = kClaimKp;
      } else if (command.name == kKd) {
        value = &joint.command.kd;
        bit = kClaimKd;
      } else {
        RCLCPP_ERROR(
          logger, "Joint '%s': unsupported command interface '%s'", joint.name.c_str(),
          command.name.c_str());
        return false;
      }
      impl_->command_interfaces.emplace_back(joint.name, command.name, value);
      impl_->interface_bits[joint.name + "/" + command.name] = {j, bit};
    }
  }

  // IMU sensors: matched by name between the <ros2_control> <sensor> tag and the Gazebo sensor.
  std::unordered_map<std::string, const hardware_interface::ComponentInfo *> sensors;
  for (const auto & sensor : hardware_info.sensors) {
    sensors.emplace(sensor.name, &sensor);
  }
  static const std::map<std::string, std::size_t> imu_index = {
    {"orientation.x", 0}, {"orientation.y", 1}, {"orientation.z", 2}, {"orientation.w", 3},
    {"angular_velocity.x", 4}, {"angular_velocity.y", 5}, {"angular_velocity.z", 6},
    {"linear_acceleration.x", 7}, {"linear_acceleration.y", 8}, {"linear_acceleration.z", 9}};
  bool imu_ok = true;
  ecm.Each<gz::sim::components::Imu, gz::sim::components::Name>(
    [&](const gz::sim::Entity & entity, const gz::sim::components::Imu *,
    const gz::sim::components::Name * name) -> bool
    {
      const auto it = sensors.find(name->Data());
      if (it == sensors.end()) {
        return true;
      }
      auto imu = std::make_unique<ImuData>();
      imu->name = name->Data();
      imu->entity = entity;
      for (const auto & state : it->second->state_interfaces) {
        const auto idx = imu_index.find(state.name);
        if (idx == imu_index.end()) {
          RCLCPP_ERROR(
            logger, "IMU '%s': unsupported state interface '%s'", imu->name.c_str(),
            state.name.c_str());
          imu_ok = false;
          return false;
        }
        impl_->state_interfaces.emplace_back(imu->name, state.name, &imu->exported[idx->second]);
      }
      RCLCPP_INFO(logger, "hl_gz_lowcmd_system: IMU '%s' registered", imu->name.c_str());
      impl_->imus.push_back(std::move(imu));
      return true;
    });
  if (!imu_ok) {
    return false;
  }
  for (const auto & sensor : hardware_info.sensors) {
    bool found = false;
    for (const auto & imu : impl_->imus) {
      found = found || imu->name == sensor.name;
    }
    if (!found) {
      RCLCPP_ERROR(logger, "Sensor '%s' has no Gazebo IMU of that name", sensor.name.c_str());
      return false;
    }
  }

  impl_->stats.saturated_joint.assign(impl_->joints.size(), false);
  impl_->stats_pub = nh_->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
    "/hl/hal/stats", rclcpp::QoS(10));
  impl_->diagnostics_pub = nh_->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
    "/diagnostics", rclcpp::QoS(10));

  RCLCPP_INFO(
    logger, "hl_gz_lowcmd_system: %zu joints, PD evaluated every physics step, "
    "controller_manager at %u Hz, command delay %zu steps, hold until claimed: %s",
    impl_->joints.size(), update_rate, delay_steps, impl_->hold_until_claimed ? "yes" : "no");
  return true;
}

CallbackReturn LowCmdSystem::on_init(const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> LowCmdSystem::export_state_interfaces()
{
  return std::move(impl_->state_interfaces);
}

std::vector<hardware_interface::CommandInterface> LowCmdSystem::export_command_interfaces()
{
  return std::move(impl_->command_interfaces);
}

hardware_interface::return_type LowCmdSystem::perform_command_mode_switch(
  const std::vector<std::string> & start_interfaces,
  const std::vector<std::string> & stop_interfaces)
{
  for (const auto & name : stop_interfaces) {
    const auto it = impl_->interface_bits.find(name);
    if (it != impl_->interface_bits.end()) {
      auto & joint = *impl_->joints[it->second.first];
      joint.claimed.fetch_and(static_cast<std::uint8_t>(~it->second.second));
    }
  }
  for (const auto & name : start_interfaces) {
    const auto it = impl_->interface_bits.find(name);
    if (it != impl_->interface_bits.end()) {
      auto & joint = *impl_->joints[it->second.first];
      joint.claimed.fetch_or(it->second.second);
    }
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type LowCmdSystem::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  auto & ecm = *impl_->ecm;
  for (auto & joint_ptr : impl_->joints) {
    auto & joint = *joint_ptr;
    const auto * position = ecm.Component<gz::sim::components::JointPosition>(joint.entity);
    const auto * velocity = ecm.Component<gz::sim::components::JointVelocity>(joint.entity);
    if (position != nullptr && !position->Data().empty()) {
      joint.state_position = position->Data()[0];
    }
    if (velocity != nullptr && !velocity->Data().empty()) {
      joint.state_velocity = velocity->Data()[0];
    }
  }
  for (auto & imu : impl_->imus) {
    if (imu->topic.empty()) {
      const auto * topic = ecm.Component<gz::sim::components::SensorTopic>(imu->entity);
      if (topic != nullptr && !topic->Data().empty()) {
        imu->topic = topic->Data();
        impl_->node.Subscribe(imu->topic, &ImuData::on_imu, imu.get());
        RCLCPP_INFO(
          nh_->get_logger(), "hl_gz_lowcmd_system: IMU '%s' on Gazebo topic %s",
          imu->name.c_str(), imu->topic.c_str());
      }
    }
    std::lock_guard<std::mutex> lock(imu->mutex);
    imu->exported = imu->latest;
  }
  ++impl_->stats.reads;
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type LowCmdSystem::write(
  const rclcpp::Time & time, const rclcpp::Duration & /*period*/)
{
  auto & ecm = *impl_->ecm;
  auto & stats = impl_->stats;
  for (std::size_t j = 0; j < impl_->joints.size(); ++j) {
    auto & joint = *impl_->joints[j];
    const auto * position = ecm.Component<gz::sim::components::JointPosition>(joint.entity);
    const auto * velocity = ecm.Component<gz::sim::components::JointVelocity>(joint.entity);
    if (position == nullptr || velocity == nullptr || position->Data().empty() ||
      velocity->Data().empty())
    {
      continue;
    }
    const MotorState state{position->Data()[0], velocity->Data()[0]};

    std::uint8_t claimed = joint.claimed.load(std::memory_order_acquire);
    if (claimed != kClaimNone) {
      joint.ever_claimed = true;
    }
    if ((claimed & kClaimPosition) != 0U && (joint.last_claimed & kClaimPosition) == 0U) {
      // Newly claimed: a NaN position command holds the joint where it is now.
      joint.hold_position = state.position;
    }
    joint.last_claimed = claimed;

    MotorCommand command = joint.delay.push(joint.command);
    if (!joint.ever_claimed && impl_->hold_until_claimed) {
      // Start-up: hold the spawn posture until a controller takes the joint over.
      claimed = kClaimPosition;
      command.position = joint.initial_position;
    }

    const TorqueResult result = compute_torque(
      command, claimed, joint.default_kp, joint.default_kd, joint.hold_position, state,
      joint.model);
    joint.state_effort = result.motor_torque;

    auto * force = ecm.Component<gz::sim::components::JointForceCmd>(joint.entity);
    if (force == nullptr) {
      ecm.CreateComponent(joint.entity, gz::sim::components::JointForceCmd({result.joint_torque}));
    } else if (force->Data().size() == 1U) {
      force->Data()[0] = result.joint_torque;
    } else {
      *force = gz::sim::components::JointForceCmd({result.joint_torque});
    }

    if (result.saturated) {
      ++stats.saturated_steps;
      stats.saturated_joint[j] = true;
    }
    stats.max_effort_ratio = std::max(
      stats.max_effort_ratio, std::abs(result.motor_torque) / joint.model.effort_limit);
  }
  ++stats.writes;
  ++stats.total_writes;

  const auto now_wall = std::chrono::steady_clock::now();
  if (!stats.started) {
    stats.started = true;
    stats.window_start_sim = time;
    stats.window_start_wall = now_wall;
    stats.writes = 0;
    stats.reads = 0;
    return hardware_interface::return_type::OK;
  }
  const double sim_dt = (time - stats.window_start_sim).seconds();
  if (sim_dt < impl_->stats_period) {
    return hardware_interface::return_type::OK;
  }
  const double wall_dt = std::chrono::duration<double>(now_wall - stats.window_start_wall).count();

  diagnostic_msgs::msg::DiagnosticStatus status;
  status.name = "hl_gz_lowcmd_system";
  status.hardware_id = "G1LowCmdSystem";
  const double write_hz = static_cast<double>(stats.writes) / sim_dt;
  const double read_hz = static_cast<double>(stats.reads) / sim_dt;
  std::string saturated_names;
  std::size_t unpowered = 0;
  for (std::size_t j = 0; j < impl_->joints.size(); ++j) {
    if (stats.saturated_joint[j]) {
      saturated_names += (saturated_names.empty() ? "" : ",") + impl_->joints[j]->name;
    }
    if (impl_->joints[j]->claimed.load() == kClaimNone &&
      (impl_->joints[j]->ever_claimed || !impl_->hold_until_claimed))
    {
      ++unpowered;
    }
  }
  const bool rate_ok = read_hz >= 0.95 * static_cast<double>(impl_->update_rate);
  status.level = rate_ok ? diagnostic_msgs::msg::DiagnosticStatus::OK :
    diagnostic_msgs::msg::DiagnosticStatus::WARN;
  status.message = rate_ok ? "OK" : "controller_manager runs below its update rate";
  auto kv = [&status](const std::string & key, const std::string & value) {
      diagnostic_msgs::msg::KeyValue pair;
      pair.key = key;
      pair.value = value;
      status.values.push_back(pair);
    };
  kv("write_rate_hz", std::to_string(write_hz));
  kv("read_rate_hz", std::to_string(read_hz));
  kv("expected_read_rate_hz", std::to_string(impl_->update_rate));
  kv("real_time_factor", std::to_string(wall_dt > 0.0 ? sim_dt / wall_dt : 0.0));
  kv("sim_time", std::to_string(time.seconds()));
  kv("window_sim_s", std::to_string(sim_dt));
  kv("saturated_steps", std::to_string(stats.saturated_steps));
  kv("saturated_joints", saturated_names);
  kv("max_effort_ratio", std::to_string(stats.max_effort_ratio));
  kv("unpowered_joints", std::to_string(unpowered));
  kv("total_writes", std::to_string(stats.total_writes));

  diagnostic_msgs::msg::DiagnosticArray array;
  array.header.stamp = time;
  array.status.push_back(status);
  impl_->stats_pub->publish(array);
  impl_->diagnostics_pub->publish(array);

  stats.window_start_sim = time;
  stats.window_start_wall = now_wall;
  stats.writes = 0;
  stats.reads = 0;
  stats.saturated_steps = 0;
  stats.max_effort_ratio = 0.0;
  stats.saturated_joint.assign(impl_->joints.size(), false);
  return hardware_interface::return_type::OK;
}

}  // namespace hl_gz_plugins

#pragma GCC diagnostic pop

PLUGINLIB_EXPORT_CLASS(hl_gz_plugins::LowCmdSystem, gz_ros2_control::GazeboSimSystemInterface)
