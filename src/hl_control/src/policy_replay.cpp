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

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "onnxruntime_cxx_api.h"  // NOLINT(build/include_subdir)
#include "yaml-cpp/yaml.h"

namespace
{
constexpr char kModelName[] = "Velocity-G1-History-v0";
constexpr char kActionName[] = "action_joint_pos";
constexpr std::array<const char *, 5> kAdapterInputNames{
  "root_link_quat_w", "root_ang_vel_b", "velocity_commands", "joint_pos", "joint_vel"};

std::string leaf_name(const std::string & name)
{
  const auto slash = name.rfind('/');
  return slash == std::string::npos ? name : name.substr(slash + 1);
}

std::string find_name(const std::string & semantic_name, const std::vector<std::string> & names)
{
  std::vector<std::string> matches;
  for (const auto & name : names) {
    if (name == semantic_name || leaf_name(name) == semantic_name) {
      matches.push_back(name);
    }
  }
  if (matches.size() != 1) {
    throw std::runtime_error("ONNX tensor '" + semantic_name + "' has " +
            std::to_string(matches.size()) + " matches");
  }
  return matches.front();
}

std::vector<int64_t> shape_of(const YAML::Node & tensor)
{
  std::vector<int64_t> shape;
  for (const auto & dimension : tensor["shape"]) {
    shape.push_back(dimension.as<int64_t>());
  }
  return shape;
}

std::vector<std::string> joint_names(const YAML::Node & tensor)
{
  std::vector<std::string> names;
  const auto elements = tensor["element_names"];
  if (!elements || !elements.IsSequence() || elements.size() == 0 || !elements[0].IsSequence()) {
    return names;
  }
  for (const auto & item : elements[0]) {
    names.push_back(item.as<std::string>());
  }
  return names;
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

size_t tensor_size(const std::vector<int64_t> & shape)
{
  size_t size = 1;
  for (const int64_t dimension : shape) {
    if (dimension <= 0) {
      throw std::runtime_error("trace replay needs fixed positive tensor shapes");
    }
    size *= static_cast<size_t>(dimension);
  }
  return size;
}

struct Options
{
  std::filesystem::path policy_yaml;
  std::filesystem::path trace;
  double tolerance_rad{0.001};
  double target_tolerance_rad{0.00001};
  double adapter_tolerance{1.0e-5};
};

Options parse_options(int argc, char ** argv)
{
  Options options;
  for (int i = 1; i < argc; ++i) {
    const std::string flag(argv[i]);
    if (flag == "--policy-yaml" && i + 1 < argc) {
      options.policy_yaml = argv[++i];
    } else if (flag == "--trace" && i + 1 < argc) {
      options.trace = argv[++i];
    } else if (flag == "--abs-tolerance-rad" && i + 1 < argc) {
      options.tolerance_rad = std::stod(argv[++i]);
    } else if (flag == "--joint-target-tolerance-rad" && i + 1 < argc) {
      options.target_tolerance_rad = std::stod(argv[++i]);
    } else if (flag == "--adapter-abs-tolerance" && i + 1 < argc) {
      options.adapter_tolerance = std::stod(argv[++i]);
    } else if (flag == "--help" || flag == "-h") {
      std::cout << "Usage: p3_policy_replay --policy-yaml FILE --trace JSONL "
        "[--abs-tolerance-rad 0.001] [--joint-target-tolerance-rad 0.00001] "
        "[--adapter-abs-tolerance 0.00001]\n";
      std::exit(0);
    } else {
      throw std::runtime_error("unknown or incomplete argument: " + flag);
    }
  }
  if (options.policy_yaml.empty() || options.trace.empty()) {
    throw std::runtime_error("--policy-yaml and --trace are required");
  }
  if (!std::isfinite(options.tolerance_rad) || options.tolerance_rad <= 0.0 ||
    !std::isfinite(options.target_tolerance_rad) || options.target_tolerance_rad <= 0.0 ||
    !std::isfinite(options.adapter_tolerance) || options.adapter_tolerance <= 0.0)
  {
    throw std::runtime_error("replay tolerances must be finite and positive");
  }
  return options;
}

}  // namespace

int main(int argc, char ** argv)
{
  try {
    const auto options = parse_options(argc, argv);
    const auto root = YAML::LoadFile(options.policy_yaml.string());
    const auto model = root["models"][kModelName];
    if (!model || !model["inputs"].IsSequence() || !model["outputs"].IsSequence()) {
      throw std::runtime_error("policy YAML does not define the History model contract");
    }

    std::vector<std::string> input_names;
    std::vector<std::vector<int64_t>> input_shapes;
    std::unordered_map<std::string, std::vector<float>> state_tensors;
    size_t flattened_input_count = 0;
    for (const auto & tensor : model["inputs"]) {
      input_names.push_back(tensor["name"].as<std::string>());
      input_shapes.push_back(shape_of(tensor));
      flattened_input_count += tensor_size(input_shapes.back());
      if (tensor["is_state"] && tensor["is_state"].as<bool>()) {
        state_tensors[input_names.back()] =
          std::vector<float>(tensor_size(input_shapes.back()), 0.0F);
      }
    }
    for (const char * name : kAdapterInputNames) {
      if (std::find(input_names.begin(), input_names.end(), name) == input_names.end()) {
        throw std::runtime_error(std::string("policy YAML misses adapter input: ") + name);
      }
    }

    std::vector<std::string> output_names;
    std::vector<std::vector<int64_t>> output_shapes;
    std::vector<std::string> controlled_joint_names;
    std::vector<std::string> observed_joint_names;
    size_t action_index = output_names.size();
    for (const auto & tensor : model["inputs"]) {
      if (tensor["name"].as<std::string>() == "joint_pos") {
        observed_joint_names = joint_names(tensor);
      }
    }
    for (const auto & tensor : model["outputs"]) {
      const auto name = tensor["name"].as<std::string>();
      output_names.push_back(name);
      output_shapes.push_back(shape_of(tensor));
      if (name == kActionName) {
        action_index = output_names.size() - 1;
        controlled_joint_names = joint_names(tensor);
      }
    }
    if (action_index >= output_names.size() || controlled_joint_names.size() != 14 ||
      observed_joint_names.size() != 29 ||
      output_shapes[action_index] != std::vector<int64_t>{1, 14})
    {
      throw std::runtime_error("policy YAML action_joint_pos must have shape [1, 14]");
    }
    std::unordered_map<std::string, std::string> feedback_outputs;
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
      if (state_tensors.find(input) == state_tensors.end()) {
        throw std::runtime_error("feedback target is not a state tensor: " + input);
      }
      if (std::find_if(output_names.begin(), output_names.end(), [&output](const auto & name) {
          return leaf_name(name) == output;
        }) == output_names.end())
      {
        throw std::runtime_error("feedback output is not declared by the policy: " + output);
      }
      feedback_outputs[input] = output;
    }
    if (feedback_outputs.size() != state_tensors.size()) {
      throw std::runtime_error("not every History state tensor has a feedback connection");
    }
    for (const auto & name : input_names) {
      if (state_tensors.find(name) == state_tensors.end() &&
        std::find(kAdapterInputNames.begin(), kAdapterInputNames.end(), name) ==
        kAdapterInputNames.end())
      {
        throw std::runtime_error("replay has no raw source for policy input: " + name);
      }
    }
    const auto model_path = std::filesystem::path(options.policy_yaml).parent_path() /
      model["parameters"]["model_path"].as<std::string>();

    Ort::Env env(ORT_LOGGING_LEVEL_WARNING, "hl_p3_policy_replay");
    Ort::SessionOptions session_options;
    session_options.SetIntraOpNumThreads(1);
    session_options.SetInterOpNumThreads(1);
    session_options.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
    Ort::Session session(env, model_path.c_str(), session_options);

    Ort::AllocatorWithDefaultOptions allocator;
    std::vector<std::string> runtime_inputs;
    std::vector<std::string> runtime_outputs;
    for (size_t i = 0; i < session.GetInputCount(); ++i) {
      runtime_inputs.emplace_back(session.GetInputNameAllocated(i, allocator).get());
    }
    for (size_t i = 0; i < session.GetOutputCount(); ++i) {
      runtime_outputs.emplace_back(session.GetOutputNameAllocated(i, allocator).get());
    }

    std::vector<std::string> resolved_input_names;
    std::vector<const char *> input_name_pointers;
    resolved_input_names.reserve(input_names.size());
    input_name_pointers.reserve(input_names.size());
    for (size_t i = 0; i < input_names.size(); ++i) {
      resolved_input_names.push_back(find_name(input_names[i], runtime_inputs));
      input_name_pointers.push_back(resolved_input_names.back().c_str());
      const auto runtime_index = static_cast<size_t>(std::distance(
          runtime_inputs.begin(), std::find(runtime_inputs.begin(), runtime_inputs.end(),
          resolved_input_names.back())));
      const auto type_info = session.GetInputTypeInfo(runtime_index);
      const auto info = type_info.GetTensorTypeAndShapeInfo();
      if (info.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT ||
        info.GetShape() != input_shapes[i])
      {
        throw std::runtime_error("ONNX input type or shape differs from YAML: " + input_names[i]);
      }
    }
    std::vector<std::string> resolved_output_names;
    std::vector<const char *> output_name_pointers;
    resolved_output_names.reserve(output_names.size());
    output_name_pointers.reserve(output_names.size());
    for (size_t i = 0; i < output_names.size(); ++i) {
      resolved_output_names.push_back(find_name(output_names[i], runtime_outputs));
      output_name_pointers.push_back(resolved_output_names.back().c_str());
      const auto runtime_index = static_cast<size_t>(std::distance(
          runtime_outputs.begin(), std::find(runtime_outputs.begin(), runtime_outputs.end(),
          resolved_output_names.back())));
      const auto type_info = session.GetOutputTypeInfo(runtime_index);
      const auto info = type_info.GetTensorTypeAndShapeInfo();
      if (info.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT ||
        info.GetShape() != output_shapes[i])
      {
        throw std::runtime_error(
                "ONNX output type or shape differs from YAML: " + output_names[i]);
      }
    }

    std::ifstream trace(options.trace);
    if (!trace) {
      throw std::runtime_error("could not open trace: " + options.trace.string());
    }
    const auto memory = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    size_t samples = 0;
    size_t deadline_misses = 0;
    double max_abs_error = 0.0;
    double max_adapter_input_error = 0.0;
    size_t adapter_values_checked = 0;
    double max_history_state_error = 0.0;
    size_t history_values_checked = 0;
    double squared_error_sum = 0.0;
    double total_inference_ms = 0.0;
    double max_inference_ms = 0.0;
    double max_joint_target_error = 0.0;
    double max_blended_target_error = 0.0;
    size_t joint_target_samples = 0;
    size_t blended_target_samples = 0;
    std::vector<double> hold_position;
    std::vector<double> previous_target;
    bool has_inference = false;
    double blend_ratio = 0.0;
    std::string line;
    while (std::getline(trace, line)) {
      if (line.empty()) {
        continue;
      }
      const auto sample = YAML::Load(line);
      if (!sample["inputs_flat"].IsSequence() || !sample["action"].IsSequence() ||
        sample["inputs_flat"].size() != flattened_input_count || sample["action"].size() != 14)
      {
        throw std::runtime_error("trace row must have all flattened inputs and 14 actions");
      }
      std::vector<float> flattened_inputs;
      flattened_inputs.reserve(flattened_input_count);
      for (const auto & value : sample["inputs_flat"]) {
        const double number = value.as<double>();
        if (!std::isfinite(number)) {
          throw std::runtime_error("trace contains a non-finite policy input");
        }
        flattened_inputs.push_back(static_cast<float>(number));
      }

      std::vector<std::vector<float>> input_storage;
      std::vector<Ort::Value> tensors;
      input_storage.reserve(input_names.size());
      tensors.reserve(input_names.size());
      size_t offset = 0;
      for (size_t i = 0; i < input_names.size(); ++i) {
        const size_t count = tensor_size(input_shapes[i]);
        std::vector<float> current_input;
        current_input.reserve(count);
        const auto state = state_tensors.find(input_names[i]);
        if (std::find(kAdapterInputNames.begin(), kAdapterInputNames.end(),
            input_names[i]) != kAdapterInputNames.end())
        {
          const auto adapter_input = sample["adapter_inputs"][input_names[i]];
          if (!adapter_input.IsSequence() || adapter_input.size() != count) {
            throw std::runtime_error("trace misses raw adapter input: " + input_names[i]);
          }
          for (size_t j = 0; j < count; ++j) {
            const double expected = adapter_input[j].as<double>();
            if (!std::isfinite(expected)) {
              throw std::runtime_error("trace contains a non-finite adapter input");
            }
            max_adapter_input_error = std::max(max_adapter_input_error,
              std::abs(static_cast<double>(flattened_inputs[offset + j]) - expected));
            ++adapter_values_checked;
            current_input.push_back(static_cast<float>(expected));
          }
        } else if (state != state_tensors.end()) {
          for (size_t j = 0; j < count; ++j) {
            max_history_state_error = std::max(max_history_state_error,
              std::abs(static_cast<double>(flattened_inputs[offset + j]) - state->second[j]));
            ++history_values_checked;
          }
          current_input = state->second;
        }
        input_storage.push_back(std::move(current_input));
        tensors.push_back(Ort::Value::CreateTensor<float>(memory, input_storage.back().data(),
          input_storage.back().size(), input_shapes[i].data(), input_shapes[i].size()));
        offset += count;
      }

      const auto started = std::chrono::steady_clock::now();
      auto output = session.Run(
        Ort::RunOptions{nullptr}, input_name_pointers.data(), tensors.data(), tensors.size(),
        output_name_pointers.data(), output_name_pointers.size());
      const double inference_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - started).count();
      total_inference_ms += inference_ms;
      max_inference_ms = std::max(max_inference_ms, inference_ms);
      deadline_misses += inference_ms > 20.0 ? 1 : 0;

      for (const auto & feedback : feedback_outputs) {
        const auto output_name = std::find_if(output_names.begin(), output_names.end(),
            [&feedback](const auto & name) {return leaf_name(name) == feedback.second;});
        const size_t output_index = static_cast<size_t>(
          std::distance(output_names.begin(), output_name));
        const size_t count = tensor_size(output_shapes[output_index]);
        if (count != state_tensors.at(feedback.first).size()) {
          throw std::runtime_error("feedback output shape differs from state input: " +
                  feedback.first);
        }
        const float * data = output[output_index].GetTensorData<float>();
        state_tensors[feedback.first] = std::vector<float>(data, data + count);
      }

      const float * predicted = output[action_index].GetTensorData<float>();
      const auto target_trace = sample["joint_targets"];
      const auto blended_trace = sample["blended_joint_targets"];
      if (target_trace || blended_trace) {
        const auto observed_position = sample["adapter_inputs"]["joint_pos"];
        if (!observed_position.IsSequence() || observed_position.size() != 29 ||
          (target_trace && (!target_trace.IsSequence() || target_trace.size() != 14)) ||
          (blended_trace && (!blended_trace.IsSequence() || blended_trace.size() != 14)))
        {
          throw std::runtime_error("target trace has invalid adapter positions or target widths");
        }
        if (hold_position.empty()) {
          hold_position.resize(controlled_joint_names.size());
          previous_target.resize(controlled_joint_names.size());
          for (size_t i = 0; i < controlled_joint_names.size(); ++i) {
            const auto found = std::find(observed_joint_names.begin(), observed_joint_names.end(),
              controlled_joint_names[i]);
            if (found == observed_joint_names.end()) {
              throw std::runtime_error("controlled joint is absent from the position input");
            }
            const size_t index = static_cast<size_t>(
              std::distance(observed_joint_names.begin(), found));
            hold_position[i] = observed_position[index].as<double>();
            previous_target[i] = hold_position[i];
          }
        }
        blend_ratio = std::min(1.0, blend_ratio + 0.02 / 2.0);
        for (size_t i = 0; i < controlled_joint_names.size(); ++i) {
          const auto limits = joint_limits(controlled_joint_names[i]);
          const double margin = 0.05 * (limits[1] - limits[0]);
          const double safe = std::clamp(
            static_cast<double>(predicted[i]), limits[0] + margin, limits[1] - margin);
          const double previous = has_inference ? previous_target[i] : hold_position[i];
          const double maximum_step = limits[2] * 0.02;
          const double converted = std::clamp(safe, previous - maximum_step,
            previous + maximum_step);
          const double blended = hold_position[i] + blend_ratio * (converted - hold_position[i]);
          if (target_trace) {
            const double expected = target_trace[i].as<double>();
            if (!std::isfinite(expected)) {
              throw std::runtime_error("trace contains a non-finite joint target");
            }
            max_joint_target_error = std::max(max_joint_target_error,
              std::abs(converted - expected));
          }
          if (blended_trace) {
            const double expected = blended_trace[i].as<double>();
            if (!std::isfinite(expected)) {
              throw std::runtime_error("trace contains a non-finite blended target");
            }
            max_blended_target_error = std::max(max_blended_target_error,
              std::abs(blended - expected));
          }
          previous_target[i] = converted;
        }
        has_inference = true;
        if (target_trace) {
          ++joint_target_samples;
        }
        if (blended_trace) {
          ++blended_target_samples;
        }
      }
      for (size_t i = 0; i < 14; ++i) {
        const double expected = sample["action"][i].as<double>();
        if (!std::isfinite(expected) || !std::isfinite(predicted[i])) {
          throw std::runtime_error("trace or inference contains a non-finite target");
        }
        const double error = std::abs(static_cast<double>(predicted[i]) - expected);
        max_abs_error = std::max(max_abs_error, error);
        squared_error_sum += error * error;
      }
      ++samples;
    }
    if (samples == 0) {
      throw std::runtime_error("trace contains no paired reference samples");
    }
    if ((joint_target_samples != 0 && joint_target_samples != samples) ||
      (blended_target_samples != 0 && blended_target_samples != samples))
    {
      throw std::runtime_error("trace has target conversion data for only part of the sequence");
    }
    if (adapter_values_checked == 0 || history_values_checked == 0) {
      throw std::runtime_error("trace lacks raw adapter or history feedback inputs");
    }
    const double mean_ms = total_inference_ms / static_cast<double>(samples);
    const double rmse = std::sqrt(squared_error_sum / static_cast<double>(samples * 14));
    const bool passed = max_abs_error <= options.tolerance_rad &&
      max_adapter_input_error <= options.adapter_tolerance &&
      max_history_state_error <= options.adapter_tolerance &&
      (joint_target_samples == 0 || max_joint_target_error <= options.target_tolerance_rad) &&
      (blended_target_samples == 0 || max_blended_target_error <= options.target_tolerance_rad);
    std::cout << std::setprecision(8)
              << "{\"samples\":" << samples
              << ",\"max_abs_error_rad\":" << max_abs_error
              << ",\"max_adapter_input_error\":" << max_adapter_input_error
              << ",\"adapter_values_checked\":" << adapter_values_checked
              << ",\"max_history_state_error\":" << max_history_state_error
              << ",\"history_values_checked\":" << history_values_checked
              << ",\"max_joint_target_error_rad\":" << max_joint_target_error
              << ",\"joint_target_values_checked\":" << joint_target_samples * 14
              << ",\"max_blended_target_error_rad\":" << max_blended_target_error
              << ",\"blended_target_values_checked\":" << blended_target_samples * 14
              << ",\"rmse_rad\":" << rmse
              << ",\"tolerance_rad\":" << options.tolerance_rad
              << ",\"joint_target_tolerance_rad\":" << options.target_tolerance_rad
              << ",\"adapter_tolerance\":" << options.adapter_tolerance
              << ",\"mean_inference_ms\":" << mean_ms
              << ",\"max_inference_ms\":" << max_inference_ms
              << ",\"deadline_misses_at_20ms\":" << deadline_misses
              << ",\"passed\":" << (passed ? "true" : "false") << "}\n";
    return passed ? 0 : 1;
  } catch (const std::exception & error) {
    std::cerr << "p3_policy_replay: " << error.what() << '\n';
    return 2;
  }
}
