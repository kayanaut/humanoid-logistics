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

#include "hl_control/policy_controller.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <utility>

#include "onnxruntime_cxx_api.h"  // NOLINT(build/include_subdir)
#include "pluginlib/class_list_macros.hpp"
#include "yaml-cpp/yaml.h"

namespace hl_control
{

namespace
{
constexpr char kModelName[] = "Velocity-G1-History-v0";
constexpr char kPolicyJointPosition[] = "action_joint_pos";
constexpr char kPolicyJointKp[] = "action_joint_pos_kp_gains";
constexpr char kPolicyJointKd[] = "action_joint_pos_kd_gains";
constexpr char kImuTopic[] = "/imu/data";
constexpr char kCommandTopic[] = "/cmd_vel";
constexpr char kEstopTopic[] = "/hl/safety/estop";

std::string leaf_name(const std::string & name)
{
  const auto slash = name.rfind('/');
  return slash == std::string::npos ? name : name.substr(slash + 1);
}

size_t tensor_size(const std::vector<int64_t> & shape)
{
  size_t result = 1;
  for (const int64_t dimension : shape) {
    if (dimension <= 0) {
      throw std::runtime_error("policy tensors must have fixed positive dimensions");
    }
    result *= static_cast<size_t>(dimension);
  }
  return result;
}

std::array<double, 3> joint_limits(const std::string & joint)
{
  if (joint == "waist_roll_joint" || joint == "waist_pitch_joint") {
    return {-0.52, 0.52, 30.0};
  }
  if (joint.find("hip_pitch") != std::string::npos) {
    return {-2.5307, 2.8798, 32.0};
  }
  if (joint.find("hip_roll") != std::string::npos) {
    return joint.rfind("right_", 0) == 0 ?
           std::array<double, 3>{-2.9671, 0.5236, 20.0} :
           std::array<double, 3>{-0.5236, 2.9671, 20.0};
  }
  if (joint.find("hip_yaw") != std::string::npos) {
    return {-2.7576, 2.7576, 32.0};
  }
  if (joint.find("knee") != std::string::npos) {
    return {-0.087267, 2.8798, 20.0};
  }
  if (joint.find("ankle_pitch") != std::string::npos) {
    return {-0.87267, 0.5236, 30.0};
  }
  return {-0.2618, 0.2618, 30.0};
}

std::vector<std::string> yaml_names(const YAML::Node & tensor)
{
  std::vector<std::string> result;
  const auto names = tensor["element_names"];
  if (!names || !names.IsSequence() || names.size() == 0 || !names[0].IsSequence()) {
    return result;
  }
  for (const auto & value : names[0]) {
    result.push_back(value.as<std::string>());
  }
  return result;
}

std::string find_onnx_name(
  const std::string & semantic_name, const std::vector<std::string> & onnx_names)
{
  std::vector<std::string> matches;
  for (const auto & name : onnx_names) {
    if (name == semantic_name || leaf_name(name) == semantic_name) {
      matches.push_back(name);
    }
  }
  if (matches.size() != 1) {
    throw std::runtime_error(
            "ONNX tensor '" + semantic_name + "' has " + std::to_string(matches.size()) +
            " matches");
  }
  return matches.front();
}

std::string interface_key(const std::string & joint, const std::string & interface)
{
  return joint + "/" + interface;
}
}  // namespace

PolicyController::PolicyController() = default;
PolicyController::~PolicyController() = default;

controller_interface::CallbackReturn PolicyController::on_init()
{
  try {
    auto node = get_node();
    yaml_path_ = node->declare_parameter<std::string>("policy_yaml", "");
    model_path_ = node->declare_parameter<std::string>("model_path", "");
    update_period_s_ = node->declare_parameter<double>("policy_period_s", 0.02);
    ramp_time_s_ = node->declare_parameter<double>("ramp_time_s", 2.0);
    command_timeout_s_ = node->declare_parameter<double>("command_timeout_s", 0.5);
    policy_gain_scale_ = node->declare_parameter<double>("policy_gain_scale", 1.0);
    if (update_period_s_ <= 0.0 || ramp_time_s_ <= 0.0 || command_timeout_s_ <= 0.0) {
      throw std::runtime_error("policy timing parameters must be positive");
    }
    if (!std::isfinite(policy_gain_scale_) || policy_gain_scale_ < 0.25 ||
      policy_gain_scale_ > 2.0)
    {
      throw std::runtime_error("policy_gain_scale must be in [0.25, 2.0]");
    }
    if (!load_contract()) {
      return controller_interface::CallbackReturn::ERROR;
    }
    const auto fallback_kp = node->declare_parameter<std::vector<double>>("fallback_kp", {});
    const auto fallback_kd = node->declare_parameter<std::vector<double>>("fallback_kd", {});
    if (fallback_kp.size() != controlled_joint_names_.size() ||
      fallback_kd.size() != controlled_joint_names_.size())
    {
      throw std::runtime_error("fallback_kp and fallback_kd must follow the 14 YAML output joints");
    }
    fallback_kp_.clear();
    fallback_kd_.clear();
    for (size_t i = 0; i < fallback_kp.size(); ++i) {
      if (!std::isfinite(fallback_kp[i]) || !std::isfinite(fallback_kd[i]) ||
        fallback_kp[i] <= 0.0 || fallback_kd[i] <= 0.0)
      {
        throw std::runtime_error("fallback gains must be finite and positive");
      }
      fallback_kp_.push_back(static_cast<float>(fallback_kp[i]));
      fallback_kd_.push_back(static_cast<float>(fallback_kd[i]));
    }
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_node()->get_logger(), "Policy contract setup failed: %s", error.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

bool PolicyController::load_contract()
{
  if (yaml_path_.empty()) {
    throw std::runtime_error("policy_yaml must name the pinned LEAPP YAML file");
  }
  const auto root = YAML::LoadFile(yaml_path_);
  const auto model = root["models"][kModelName];
  if (!model || !model["inputs"].IsSequence() || !model["outputs"].IsSequence()) {
    throw std::runtime_error("policy YAML does not define the History model inputs and outputs");
  }

  input_names_.clear();
  input_shapes_.clear();
  std::vector<std::string> joint_velocity_names;
  for (const auto & tensor : model["inputs"]) {
    const auto name = tensor["name"].as<std::string>();
    std::vector<int64_t> shape;
    for (const auto & dimension : tensor["shape"]) {
      shape.push_back(dimension.as<int64_t>());
    }
    if (tensor_size(shape) == 0) {
      throw std::runtime_error("empty input tensor: " + name);
    }
    input_names_.push_back(name);
    input_shapes_.push_back(std::move(shape));
    if (tensor["is_state"] && tensor["is_state"].as<bool>()) {
      state_tensors_[name] = std::vector<float>(tensor_size(input_shapes_.back()), 0.0F);
    }
    if (name == "joint_pos") {
      observation_joint_names_ = yaml_names(tensor);
    } else if (name == "joint_vel") {
      joint_velocity_names = yaml_names(tensor);
    }
  }

  output_names_.clear();
  output_shapes_.clear();
  YAML::Node position_tensor;
  YAML::Node kp_tensor;
  YAML::Node kd_tensor;
  for (const auto & tensor : model["outputs"]) {
    const auto name = tensor["name"].as<std::string>();
    std::vector<int64_t> shape;
    for (const auto & dimension : tensor["shape"]) {
      shape.push_back(dimension.as<int64_t>());
    }
    output_names_.push_back(name);
    output_shapes_.push_back(std::move(shape));
    if (name == kPolicyJointPosition) {
      position_tensor = YAML::Node(tensor);
      controlled_joint_names_ = yaml_names(tensor);
    } else if (name == kPolicyJointKp) {
      kp_tensor = YAML::Node(tensor);
    } else if (name == kPolicyJointKd) {
      kd_tensor = YAML::Node(tensor);
    }
  }
  const auto shape_of = [](const YAML::Node & tensor) {
      std::vector<int64_t> shape;
      for (const auto & dimension : tensor["shape"]) {
        shape.push_back(dimension.as<int64_t>());
      }
      return shape;
    };
  const auto input_shape = [this](const std::string & name) {
      const auto found = std::find(input_names_.begin(), input_names_.end(), name);
      if (found == input_names_.end()) {
        return std::vector<int64_t>{};
      }
      return input_shapes_[static_cast<size_t>(std::distance(input_names_.begin(), found))];
    };
  const std::vector<int64_t> root_quat_shape{1, 4};
  const std::vector<int64_t> vector3_shape{1, 3};
  const std::vector<int64_t> joint_shape{1, 29};
  if (observation_joint_names_.size() != 29 || joint_velocity_names != observation_joint_names_ ||
    controlled_joint_names_.size() != 14 ||
    yaml_names(kp_tensor) != controlled_joint_names_ ||
    yaml_names(kd_tensor) != controlled_joint_names_ ||
    position_tensor["shape"].size() != 2 || position_tensor["shape"][0].as<int64_t>() != 1 ||
    position_tensor["shape"][1].as<int64_t>() != 14 ||
    shape_of(kp_tensor) != shape_of(position_tensor) ||
    shape_of(kd_tensor) != shape_of(position_tensor) ||
    input_shape("root_link_quat_w") != root_quat_shape ||
    input_shape("root_ang_vel_b") != vector3_shape ||
    input_shape("velocity_commands") != vector3_shape ||
    input_shape("joint_pos") != joint_shape || input_shape("joint_vel") != joint_shape)
  {
    throw std::runtime_error(
        "History bundle joint names or tensor shapes do not match the G1 contract");
  }

  const auto feedback = root["pipeline"]["feedback_flow"];
  if (!feedback || !feedback.IsMap()) {
    throw std::runtime_error("History bundle has no feedback_flow map");
  }
  for (const auto & item : feedback) {
    const auto output = leaf_name(item.first.as<std::string>());
    const auto targets = item.second;
    if (!targets.IsSequence() || targets.size() != 1) {
      throw std::runtime_error("policy feedback connections must have one target");
    }
    const auto input = leaf_name(targets[0].as<std::string>());
    if (state_tensors_.find(input) == state_tensors_.end()) {
      throw std::runtime_error("feedback target is not a state tensor: " + input);
    }
    feedback_outputs_[input] = output;
  }
  if (feedback_outputs_.size() != state_tensors_.size()) {
    throw std::runtime_error("not every History state tensor has a feedback connection");
  }

  if (model_path_.empty()) {
    model_path_ = (std::filesystem::path(yaml_path_).parent_path() /
      model["parameters"]["model_path"].as<std::string>()).string();
  }
  return true;
}

bool PolicyController::load_model()
{
  try {
    ort_env_ = std::make_unique<Ort::Env>(ORT_LOGGING_LEVEL_WARNING, "hl_policy_controller");
    Ort::SessionOptions options;
    options.SetIntraOpNumThreads(1);
    options.SetInterOpNumThreads(1);
    options.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
    session_ = std::make_unique<Ort::Session>(*ort_env_, model_path_.c_str(), options);

    Ort::AllocatorWithDefaultOptions allocator;
    std::vector<std::string> runtime_inputs;
    std::vector<std::string> runtime_outputs;
    for (size_t i = 0; i < session_->GetInputCount(); ++i) {
      runtime_inputs.emplace_back(session_->GetInputNameAllocated(i, allocator).get());
    }
    for (size_t i = 0; i < session_->GetOutputCount(); ++i) {
      runtime_outputs.emplace_back(session_->GetOutputNameAllocated(i, allocator).get());
    }
    for (size_t i = 0; i < input_names_.size(); ++i) {
      const auto actual_name = find_onnx_name(input_names_[i], runtime_inputs);
      const auto actual = std::find(runtime_inputs.begin(), runtime_inputs.end(), actual_name);
      const auto index = static_cast<size_t>(std::distance(runtime_inputs.begin(), actual));
      const auto type_info = session_->GetInputTypeInfo(index);
      const auto tensor_info = type_info.GetTensorTypeAndShapeInfo();
      if (tensor_info.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT ||
        tensor_info.GetShape() != input_shapes_[i])
      {
        throw std::runtime_error("ONNX input type or shape differs from the LEAPP YAML: " +
                input_names_[i]);
      }
    }
    for (size_t i = 0; i < output_names_.size(); ++i) {
      const auto actual_name = find_onnx_name(output_names_[i], runtime_outputs);
      const auto actual = std::find(runtime_outputs.begin(), runtime_outputs.end(), actual_name);
      const auto index = static_cast<size_t>(std::distance(runtime_outputs.begin(), actual));
      const auto type_info = session_->GetOutputTypeInfo(index);
      const auto tensor_info = type_info.GetTensorTypeAndShapeInfo();
      if (tensor_info.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT ||
        tensor_info.GetShape() != output_shapes_[i])
      {
        throw std::runtime_error("ONNX output type or shape differs from the LEAPP YAML: " +
                output_names_[i]);
      }
    }
  } catch (const std::exception & error) {
    RCLCPP_ERROR(get_node()->get_logger(), "Could not load CPU ONNX policy '%s': %s",
      model_path_.c_str(), error.what());
    return false;
  }
  return true;
}

controller_interface::CallbackReturn PolicyController::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (!load_model()) {
    return controller_interface::CallbackReturn::ERROR;
  }
  imu_sub_ = get_node()->create_subscription<sensor_msgs::msg::Imu>(
    kImuTopic, rclcpp::SensorDataQoS(), [this](const sensor_msgs::msg::Imu::SharedPtr message) {
      ImuSample sample;
      sample.quaternion_wxyz = {
        static_cast<float>(message->orientation.w), static_cast<float>(message->orientation.x),
        static_cast<float>(message->orientation.y), static_cast<float>(message->orientation.z)};
      sample.angular_velocity = {
        static_cast<float>(message->angular_velocity.x),
        static_cast<float>(message->angular_velocity.y),
        static_cast<float>(message->angular_velocity.z)};
      sample.valid = true;
      imu_buffer_.writeFromNonRT(sample);
    });
  command_sub_ = get_node()->create_subscription<geometry_msgs::msg::TwistStamped>(
    kCommandTopic, rclcpp::QoS(1),
    [this](const geometry_msgs::msg::TwistStamped::SharedPtr message) {
      if (!message->header.frame_id.empty() && message->header.frame_id != "base_footprint") {
        RCLCPP_WARN_THROTTLE(
          get_node()->get_logger(), *get_node()->get_clock(), 1000,
          "Ignoring policy command in frame '%s'; expected base_footprint",
          message->header.frame_id.c_str());
        return;
      }
      CommandSample command;
      command.velocity = {
        static_cast<float>(message->twist.linear.x),
        static_cast<float>(message->twist.linear.y),
        static_cast<float>(message->twist.angular.z)};
      command.stamp_ns = get_node()->now().nanoseconds();
      command.valid = true;
      command_buffer_.writeFromNonRT(command);
    });
  estop_sub_ = get_node()->create_subscription<std_msgs::msg::Bool>(
    kEstopTopic, rclcpp::QoS(1).reliable().transient_local(),
    [this](const std_msgs::msg::Bool::SharedPtr message) {estop_.store(message->data);});

  target_pub_ = get_node()->create_publisher<sensor_msgs::msg::JointState>(
    "/hl/policy/joint_targets", 10);
  kp_pub_ = get_node()->create_publisher<std_msgs::msg::Float32MultiArray>(
    "/hl/policy/kp", 10);
  kd_pub_ = get_node()->create_publisher<std_msgs::msg::Float32MultiArray>(
    "/hl/policy/kd", 10);
  input_pub_ = get_node()->create_publisher<std_msgs::msg::Float32MultiArray>(
    "/hl/policy/inputs", 10);
  timing_pub_ = get_node()->create_publisher<std_msgs::msg::Float32MultiArray>(
    "/hl/policy/timing", 10);
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration PolicyController::command_interface_configuration()
const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & joint : controlled_joint_names_) {
    for (const auto * interface : {"position", "velocity", "kp", "kd"}) {
      config.names.push_back(interface_key(joint, interface));
    }
  }
  return config;
}

controller_interface::InterfaceConfiguration PolicyController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & joint : observation_joint_names_) {
    config.names.push_back(interface_key(joint, "position"));
    config.names.push_back(interface_key(joint, "velocity"));
  }
  return config;
}

controller_interface::CallbackReturn PolicyController::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  state_interfaces_by_name_.clear();
  command_interfaces_by_name_.clear();
  for (size_t i = 0; i < state_interfaces_.size(); ++i) {
    state_interfaces_by_name_[state_interfaces_[i].get_name()] = i;
  }
  for (size_t i = 0; i < command_interfaces_.size(); ++i) {
    command_interfaces_by_name_[command_interfaces_[i].get_name()] = i;
  }
  std::vector<float> positions;
  std::vector<float> velocities;
  if (!read_state(positions, velocities)) {
    RCLCPP_ERROR(get_node()->get_logger(), "No fresh G1 state is available for policy activation");
    return controller_interface::CallbackReturn::ERROR;
  }
  // positions follows observation_joint_names_, so each joint is looked up there. state_index()
  // counts the position and velocity interfaces: it would read another joint, or past the end.
  hold_position_.clear();
  for (const auto & joint : controlled_joint_names_) {
    const auto observed = std::find(
      observation_joint_names_.begin(), observation_joint_names_.end(), joint);
    if (observed == observation_joint_names_.end()) {
      RCLCPP_ERROR(get_node()->get_logger(), "Controlled joint %s is not observed", joint.c_str());
      return controller_interface::CallbackReturn::ERROR;
    }
    hold_position_.push_back(
      positions[static_cast<size_t>(std::distance(observation_joint_names_.begin(), observed))]);
  }
  latest_position_ = hold_position_;
  latest_velocity_.assign(controlled_joint_names_.size(), 0.0F);
  latest_kp_ = fallback_kp_;
  latest_kd_ = fallback_kd_;
  has_inference_ = false;
  for (auto & state : state_tensors_) {
    std::fill(state.second.begin(), state.second.end(), 0.0F);
  }
  elapsed_s_ = 0.0;
  blend_ratio_ = 0.0;
  deadline_misses_ = 0;
  estop_.store(false);
  imu_buffer_.writeFromNonRT(ImuSample{});
  command_buffer_.writeFromNonRT(CommandSample{});
  write_targets();
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn PolicyController::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  return controller_interface::CallbackReturn::SUCCESS;
}

size_t PolicyController::state_index(const std::string & joint, const std::string & interface) const
{
  const auto key = interface_key(joint, interface);
  const auto found = state_interfaces_by_name_.find(key);
  if (found == state_interfaces_by_name_.end()) {
    throw std::runtime_error("missing state interface " + key);
  }
  return found->second;
}

size_t PolicyController::command_index(
  const std::string & joint,
  const std::string & interface) const
{
  const auto key = interface_key(joint, interface);
  const auto found = command_interfaces_by_name_.find(key);
  if (found == command_interfaces_by_name_.end()) {
    throw std::runtime_error("missing command interface " + key);
  }
  return found->second;
}

bool PolicyController::read_state(
  std::vector<float> & joint_position, std::vector<float> & joint_velocity) const
{
  joint_position.resize(observation_joint_names_.size());
  joint_velocity.resize(observation_joint_names_.size());
  for (size_t i = 0; i < observation_joint_names_.size(); ++i) {
    const auto position = state_interfaces_[
      state_index(observation_joint_names_[i], "position")].get_optional();
    const auto velocity = state_interfaces_[
      state_index(observation_joint_names_[i], "velocity")].get_optional();
    if (!position.has_value() || !velocity.has_value() ||
      !std::isfinite(*position) || !std::isfinite(*velocity))
    {
      return false;
    }
    joint_position[i] = static_cast<float>(*position);
    joint_velocity[i] = static_cast<float>(*velocity);
  }
  return true;
}

bool PolicyController::infer(const rclcpp::Time & time)
{
  const ImuSample imu = *imu_buffer_.readFromRT();
  if (!imu.valid) {
    return false;
  }
  std::vector<float> positions;
  std::vector<float> velocities;
  if (!read_state(positions, velocities)) {
    return false;
  }
  CommandSample command = *command_buffer_.readFromRT();
  const int64_t age_ns = command.valid ? time.nanoseconds() - command.stamp_ns : INT64_MAX;
  if (!command.valid || age_ns < 0 ||
    static_cast<double>(age_ns) / 1.0e9 > command_timeout_s_ || estop_.load())
  {
    command.velocity = {0.0F, 0.0F, 0.0F};
  }

  std::unordered_map<std::string, std::vector<float>> values;
  values["root_link_quat_w"] = {
    imu.quaternion_wxyz[0], imu.quaternion_wxyz[1], imu.quaternion_wxyz[2], imu.quaternion_wxyz[3]};
  values["root_ang_vel_b"] = {
    imu.angular_velocity[0], imu.angular_velocity[1], imu.angular_velocity[2]};
  values["velocity_commands"] = {
    command.velocity[0], command.velocity[1], command.velocity[2]};
  values["joint_pos"] = positions;
  values["joint_vel"] = velocities;
  for (const auto & state : state_tensors_) {
    values[state.first] = state.second;
  }

  Ort::AllocatorWithDefaultOptions allocator;
  std::vector<std::string> actual_input_names;
  for (size_t i = 0; i < session_->GetInputCount(); ++i) {
    actual_input_names.emplace_back(session_->GetInputNameAllocated(i, allocator).get());
  }
  std::vector<std::string> actual_output_names;
  for (size_t i = 0; i < session_->GetOutputCount(); ++i) {
    actual_output_names.emplace_back(session_->GetOutputNameAllocated(i, allocator).get());
  }

  std::vector<Ort::Value> tensors;
  std::vector<const char *> input_name_pointers;
  std::vector<std::string> resolved_input_names;
  std::vector<std::vector<float>> input_storage;
  input_storage.reserve(input_names_.size());
  tensors.reserve(input_names_.size());
  resolved_input_names.reserve(input_names_.size());
  for (size_t i = 0; i < input_names_.size(); ++i) {
    const auto found = values.find(input_names_[i]);
    if (found == values.end() || found->second.size() != tensor_size(input_shapes_[i])) {
      return false;
    }
    input_storage.push_back(found->second);
    auto storage = &input_storage.back();
    tensors.push_back(Ort::Value::CreateTensor<float>(
      Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault), storage->data(),
      storage->size(), input_shapes_[i].data(), input_shapes_[i].size()));
    resolved_input_names.push_back(find_onnx_name(input_names_[i], actual_input_names));
    input_name_pointers.push_back(resolved_input_names.back().c_str());
  }

  std::vector<const char *> output_name_pointers;
  std::vector<std::string> resolved_output_names;
  output_name_pointers.reserve(output_names_.size());
  resolved_output_names.reserve(output_names_.size());
  for (const auto & name : output_names_) {
    resolved_output_names.push_back(find_onnx_name(name, actual_output_names));
    output_name_pointers.push_back(resolved_output_names.back().c_str());
  }
  auto results = session_->Run(
    Ort::RunOptions{nullptr}, input_name_pointers.data(), tensors.data(), tensors.size(),
    output_name_pointers.data(), output_name_pointers.size());

  std::unordered_map<std::string, std::vector<float>> output_values;
  for (size_t i = 0; i < results.size(); ++i) {
    const auto count = tensor_size(output_shapes_[i]);
    const float * data = results[i].GetTensorData<float>();
    output_values[output_names_[i]] = std::vector<float>(data, data + count);
  }
  for (const auto & feedback : feedback_outputs_) {
    const auto found = output_values.find(feedback.second);
    if (found == output_values.end()) {
      return false;
    }
    state_tensors_[feedback.first] = found->second;
  }

  const std::vector<float> previous_position = latest_position_;
  latest_position_ = output_values.at(kPolicyJointPosition);
  latest_kp_ = output_values.at(kPolicyJointKp);
  latest_kd_ = output_values.at(kPolicyJointKd);
  if (latest_position_.size() != controlled_joint_names_.size() ||
    latest_kp_.size() != controlled_joint_names_.size() ||
    latest_kd_.size() != controlled_joint_names_.size())
  {
    return false;
  }
  for (size_t i = 0; i < latest_kp_.size(); ++i) {
    if (!std::isfinite(latest_position_[i]) || !std::isfinite(latest_kp_[i]) ||
      !std::isfinite(latest_kd_[i]))
    {
      return false;
    }
    // The exported model may leave gain outputs at zero. Keep the training actuator gains then.
    if (latest_kp_[i] <= 0.0F || latest_kd_[i] <= 0.0F) {
      latest_kp_[i] = fallback_kp_[i];
      latest_kd_[i] = fallback_kd_[i];
    } else {
      latest_kp_[i] = static_cast<float>(latest_kp_[i] * policy_gain_scale_);
      latest_kd_[i] = static_cast<float>(latest_kd_[i] * policy_gain_scale_);
    }
    const auto limits = joint_limits(controlled_joint_names_[i]);
    const double margin = 0.05 * (limits[1] - limits[0]);
    const double previous = has_inference_ ? previous_position[i] : hold_position_[i];
    const double maximum_step = limits[2] * update_period_s_;
    const double safe_target = std::clamp(
      static_cast<double>(latest_position_[i]), limits[0] + margin, limits[1] - margin);
    latest_position_[i] = static_cast<float>(std::clamp(
        safe_target, previous - maximum_step, previous + maximum_step));
  }
  has_inference_ = true;
  if (estop_.load()) {
    blend_ratio_ = 0.0;
  } else {
    blend_ratio_ = std::min(1.0, blend_ratio_ + update_period_s_ / ramp_time_s_);
  }

  auto target = sensor_msgs::msg::JointState();
  target.header.stamp = time;
  target.name = controlled_joint_names_;
  target.position.resize(controlled_joint_names_.size());
  for (size_t i = 0; i < controlled_joint_names_.size(); ++i) {
    target.position[i] = hold_position_[i] + blend_ratio_ *
      (latest_position_[i] - hold_position_[i]);
  }
  target_pub_->publish(target);
  std_msgs::msg::Float32MultiArray kp_message;
  kp_message.data = latest_kp_;
  kp_pub_->publish(kp_message);
  std_msgs::msg::Float32MultiArray kd_message;
  kd_message.data = latest_kd_;
  kd_pub_->publish(kd_message);
  std_msgs::msg::Float32MultiArray input_message;
  for (const auto & name : input_names_) {
    const auto & tensor = values.at(name);
    std_msgs::msg::MultiArrayDimension dimension;
    dimension.label = name;
    dimension.size = static_cast<uint32_t>(tensor.size());
    dimension.stride = static_cast<uint32_t>(tensor.size());
    input_message.layout.dim.push_back(dimension);
    input_message.data.insert(input_message.data.end(), tensor.begin(), tensor.end());
  }
  input_pub_->publish(input_message);
  return true;
}

void PolicyController::write_targets()
{
  if (hold_position_.size() != controlled_joint_names_.size()) {
    return;
  }
  for (size_t i = 0; i < controlled_joint_names_.size(); ++i) {
    const double blended =
      hold_position_[i] + blend_ratio_ * (latest_position_[i] - hold_position_[i]);
    (void)command_interfaces_[command_index(controlled_joint_names_[i], "position")].set_value(
      blended);
    (void)command_interfaces_[command_index(controlled_joint_names_[i], "velocity")].set_value(
      0.0);
    (void)command_interfaces_[command_index(controlled_joint_names_[i], "kp")].set_value(
      static_cast<double>(latest_kp_[i]));
    (void)command_interfaces_[command_index(controlled_joint_names_[i], "kd")].set_value(
      static_cast<double>(latest_kd_[i]));
  }
}

controller_interface::return_type PolicyController::update(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  elapsed_s_ += period.seconds();
  if (elapsed_s_ >= update_period_s_) {
    const bool late_update = elapsed_s_ >= 2.0 * update_period_s_;
    elapsed_s_ = std::fmod(elapsed_s_, update_period_s_);
    const auto started = std::chrono::steady_clock::now();
    try {
      if (!infer(time)) {
        blend_ratio_ = 0.0;
        latest_position_ = hold_position_;
        latest_kp_ = fallback_kp_;
        latest_kd_ = fallback_kd_;
        for (auto & state : state_tensors_) {
          std::fill(state.second.begin(), state.second.end(), 0.0F);
        }
        RCLCPP_WARN_THROTTLE(
          get_node()->get_logger(), *get_node()->get_clock(), 2000,
          "Policy skipped an update because its inputs or output tensors were invalid");
      }
    } catch (const std::exception & error) {
      RCLCPP_ERROR_THROTTLE(
        get_node()->get_logger(), *get_node()->get_clock(), 1000,
        "Policy inference failed: %s", error.what());
      blend_ratio_ = 0.0;
      latest_position_ = hold_position_;
      latest_kp_ = fallback_kp_;
      latest_kd_ = fallback_kd_;
      for (auto & state : state_tensors_) {
        std::fill(state.second.begin(), state.second.end(), 0.0F);
      }
    }
    last_inference_ms_ = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - started).count();
    if (late_update || last_inference_ms_ > update_period_s_ * 1000.0) {
      ++deadline_misses_;
    }
    std_msgs::msg::Float32MultiArray timing;
    timing.data = {
      static_cast<float>(last_inference_ms_), static_cast<float>(deadline_misses_),
      static_cast<float>(blend_ratio_)};
    std_msgs::msg::MultiArrayDimension timing_dimension;
    timing_dimension.label = "inference_ms,deadline_misses,blend_ratio";
    timing_dimension.size = 3;
    timing_dimension.stride = 3;
    timing.layout.dim.push_back(timing_dimension);
    timing_pub_->publish(timing);
  }
  write_targets();
  return controller_interface::return_type::OK;
}

}  // namespace hl_control

PLUGINLIB_EXPORT_CLASS(hl_control::PolicyController, controller_interface::ControllerInterface)
