#!/usr/bin/env python3
# Copyright 2026 The humanoid-logistics authors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Export paired NVIDIA InferenceController debug tensors from an MCAP trace."""

import argparse
import bisect
import json
import math
import pathlib
import sys

from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from rosidl_runtime_py.utilities import get_message
import yaml


FLOAT_ARRAY_TYPE = 'std_msgs/msg/Float64MultiArray'
IMU_TYPE = 'sensor_msgs/msg/Imu'
JOINT_STATE_TYPE = 'sensor_msgs/msg/JointState'
TWIST_TYPES = ('geometry_msgs/msg/Twist', 'geometry_msgs/msg/TwistStamped')
STATE_INPUTS = ('root_link_quat_w', 'root_ang_vel_b', 'velocity_commands',
                'joint_pos', 'joint_vel')


def load_topic_samples(bag, expected_types):
    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(bag), storage_id='mcap'), ConverterOptions('', ''))
    topics = {item.name: item.type for item in reader.get_all_topics_and_types()}
    for topic, expected in expected_types.items():
        if topic not in topics:
            raise RuntimeError(f'MCAP does not contain {topic}')
        if isinstance(expected, tuple):
            valid = topics[topic] in expected
        else:
            valid = topics[topic] == expected
        if not valid:
            raise RuntimeError(f'{topic} has unsupported type {topics[topic]}')
    message_types = {topic: get_message(topics[topic]) for topic in expected_types}
    samples = {topic: [] for topic in expected_types}
    debug_topics = {topic for topic, expected in expected_types.items()
                    if expected == FLOAT_ARRAY_TYPE}
    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic not in samples:
            continue
        message = deserialize_message(serialized, message_types[topic])
        value = ([float(item) for item in message.data]
                 if topic in debug_topics else message)
        samples[topic].append((int(timestamp_ns), value))
    for values in samples.values():
        values.sort(key=lambda item: item[0])
    return samples


def pair_samples(observations, actions, slop_ns):
    if not observations or not actions:
        raise RuntimeError('MCAP has no debug observations or debug actions')
    pairs = []
    action_index = 0
    for observation_index, (observation_time, observation) in enumerate(observations):
        if action_index >= len(actions):
            raise RuntimeError('fewer action samples than observation samples')
        while (action_index + 1 < len(actions) and
               abs(actions[action_index + 1][0] - observation_time) <=
               abs(actions[action_index][0] - observation_time)):
            action_index += 1
        action_time, action = actions[action_index]
        if abs(action_time - observation_time) > slop_ns:
            raise RuntimeError(
                f'no action within {slop_ns / 1e6:.1f} ms of observation at {observation_time}')
        pairs.append((observation_time, observation, action))
        action_index += 1
        if action_index >= len(actions) and observation_index + 1 < len(observations):
            raise RuntimeError('fewer action samples than observation samples')
    return pairs


def nearest_sample(samples, timestamps, target_time, slop_ns, topic):
    if not samples:
        raise RuntimeError(f'MCAP has no samples for {topic}')
    right = bisect.bisect_left(timestamps, target_time)
    candidates = [index for index in (right - 1, right) if 0 <= index < len(samples)]
    index = min(candidates, key=lambda item: abs(samples[item][0] - target_time))
    timestamp, message = samples[index]
    if abs(timestamp - target_time) > slop_ns:
        raise RuntimeError(f'no {topic} sample within {slop_ns / 1e6:.1f} ms')
    return message


def command_values(message):
    twist = message.twist if hasattr(message, 'twist') else message
    return [float(twist.linear.x), float(twist.linear.y), float(twist.angular.z)]


def adapter_inputs(imu, joints, command, joint_names):
    joint_index = {name: index for index, name in enumerate(joints.name)}
    if any(name not in joint_index for name in joint_names):
        missing = [name for name in joint_names if name not in joint_index]
        raise RuntimeError(f'joint_states misses YAML joints: {missing}')
    ordered_positions = [float(joints.position[joint_index[name]]) for name in joint_names]
    ordered_velocities = [float(joints.velocity[joint_index[name]]) for name in joint_names]
    values = {
        'root_link_quat_w': [float(imu.orientation.w), float(imu.orientation.x),
                             float(imu.orientation.y), float(imu.orientation.z)],
        'root_ang_vel_b': [float(imu.angular_velocity.x), float(imu.angular_velocity.y),
                           float(imu.angular_velocity.z)],
        'velocity_commands': command_values(command),
        'joint_pos': ordered_positions,
        'joint_vel': ordered_velocities,
    }
    if any(not math.isfinite(number) for group in values.values() for number in group):
        raise RuntimeError('raw reference inputs contain a non-finite value')
    return values


def load_contract(policy_yaml):
    root = yaml.safe_load(policy_yaml.read_text())
    model = root['models']['Velocity-G1-History-v0']
    tensors = model['inputs']
    by_name = {item['name']: item for item in tensors}
    missing = [name for name in STATE_INPUTS if name not in by_name]
    if missing:
        raise RuntimeError(f'History YAML misses adapter inputs: {missing}')
    joint_names = by_name['joint_pos']['element_names'][0]
    if by_name['joint_vel']['element_names'][0] != joint_names:
        raise RuntimeError('joint_pos and joint_vel YAML orders differ')
    return joint_names


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bag', type=pathlib.Path, required=True)
    parser.add_argument('--output', type=pathlib.Path, required=True)
    parser.add_argument('--input-topic', default='/inference_controller/debug_observation')
    parser.add_argument('--action-topic', default='/inference_controller/debug_action')
    parser.add_argument('--imu-topic', default='/imu/data')
    parser.add_argument('--joint-topic', default='/joint_states')
    parser.add_argument('--command-topic', default='/cmd_vel')
    parser.add_argument('--policy-yaml', type=pathlib.Path)
    parser.add_argument('--pair-slop-ms', type=float, default=10.0)
    parser.add_argument('--state-slop-ms', type=float, default=40.0)
    args = parser.parse_args(argv)
    if args.pair_slop_ms <= 0.0 or args.state_slop_ms <= 0.0:
        parser.error('sample slops must be positive')
    try:
        if args.policy_yaml is None:
            from ament_index_python.packages import get_package_share_directory
            args.policy_yaml = pathlib.Path(get_package_share_directory('hl_control')) / \
                'policies/Velocity-G1-History-v0/agile_velocity.yaml'
        joint_names = load_contract(args.policy_yaml)
        expected = {
            args.input_topic: FLOAT_ARRAY_TYPE,
            args.action_topic: FLOAT_ARRAY_TYPE,
            args.imu_topic: IMU_TYPE,
            args.joint_topic: JOINT_STATE_TYPE,
            args.command_topic: TWIST_TYPES,
        }
        samples = load_topic_samples(args.bag, expected)
        timestamps = {topic: [item[0] for item in values]
                      for topic, values in samples.items()}
        pairs = pair_samples(samples[args.input_topic], samples[args.action_topic],
                             int(args.pair_slop_ms * 1.0e6))
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open('w') as stream:
            for timestamp_ns, observation, action in pairs:
                state_ns = int(args.state_slop_ms * 1.0e6)
                imu = nearest_sample(samples[args.imu_topic], timestamps[args.imu_topic],
                                     timestamp_ns, state_ns,
                                     args.imu_topic)
                joints = nearest_sample(samples[args.joint_topic], timestamps[args.joint_topic],
                                        timestamp_ns, state_ns,
                                        args.joint_topic)
                command = nearest_sample(
                    samples[args.command_topic], timestamps[args.command_topic], timestamp_ns,
                    state_ns, args.command_topic)
                local = adapter_inputs(imu, joints, command, joint_names)
                stream.write(json.dumps({
                    'timestamp_ns': timestamp_ns,
                    'inputs_flat': observation,
                    'action': action,
                    'adapter_inputs': local,
                }, separators=(',', ':')) + '\n')
    except Exception as error:
        print(f'p3_replay_trace: {error}', file=sys.stderr)
        return 2
    print(json.dumps({
        'output': str(args.output),
        'paired_samples': len(pairs),
        'input_width': len(pairs[0][1]),
        'action_width': len(pairs[0][2]),
        'pair_slop_ms': args.pair_slop_ms,
        'state_slop_ms': args.state_slop_ms,
    }))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
