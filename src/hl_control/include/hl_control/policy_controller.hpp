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

#ifndef HL_CONTROL__POLICY_CONTROLLER_HPP_
#define HL_CONTROL__POLICY_CONTROLLER_HPP_

#include <atomic>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"

namespace Ort
{
class Env;
class Session;
}

namespace hl_control
{

class PolicyController final : public controller_interface::ControllerInterface
{
public:
  PolicyController();
  ~PolicyController() override;

  controller_interface::CallbackReturn on_init() override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::return_type update(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  struct ImuSample
  {
    std::array<float, 4> quaternion_wxyz{1.0F, 0.0F, 0.0F, 0.0F};
    std::array<float, 3> angular_velocity{0.0F, 0.0F, 0.0F};
    bool valid{false};
  };

  struct CommandSample
  {
    std::array<float, 3> velocity{0.0F, 0.0F, 0.0F};
    int64_t stamp_ns{0};
    bool valid{false};
  };

  bool load_contract();
  bool load_model();
  bool infer(const rclcpp::Time & time);
  bool read_state(std::vector<float> & joint_position, std::vector<float> & joint_velocity) const;
  void write_targets();
  size_t state_index(const std::string & joint, const std::string & interface) const;
  size_t command_index(const std::string & joint, const std::string & interface) const;

  std::string yaml_path_;
  std::string model_path_;
  double update_period_s_{0.02};
  double ramp_time_s_{2.0};
  double command_timeout_s_{0.5};
  double policy_gain_scale_{1.0};

  std::vector<std::string> input_names_;
  std::vector<std::vector<int64_t>> input_shapes_;
  std::vector<std::string> output_names_;
  std::vector<std::vector<int64_t>> output_shapes_;
  std::vector<std::string> observation_joint_names_;
  std::vector<std::string> controlled_joint_names_;
  std::unordered_map<std::string, std::string> feedback_outputs_;
  std::unordered_map<std::string, std::vector<float>> state_tensors_;
  std::unordered_map<std::string, size_t> state_interfaces_by_name_;
  std::unordered_map<std::string, size_t> command_interfaces_by_name_;

  std::unique_ptr<Ort::Env> ort_env_;
  std::unique_ptr<Ort::Session> session_;
  std::vector<float> hold_position_;
  std::vector<float> latest_position_;
  std::vector<float> latest_velocity_;
  std::vector<float> latest_kp_;
  std::vector<float> latest_kd_;
  std::vector<float> fallback_kp_;
  std::vector<float> fallback_kd_;
  bool has_inference_{false};
  double elapsed_s_{0.0};
  double last_inference_ms_{0.0};
  double blend_ratio_{0.0};
  uint64_t deadline_misses_{0};
  std::atomic<bool> estop_{false};

  realtime_tools::RealtimeBuffer<ImuSample> imu_buffer_;
  realtime_tools::RealtimeBuffer<CommandSample> command_buffer_;

  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr command_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr target_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr kp_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr kd_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr input_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr timing_pub_;
};

}  // namespace hl_control

#endif  // HL_CONTROL__POLICY_CONTROLLER_HPP_
