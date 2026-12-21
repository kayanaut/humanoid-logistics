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

"""Run the pinned 60-second AGILE reference in local CPU MuJoCo."""

import argparse
import hashlib
import json
import math
import pathlib
import statistics
import sys
import time


def sha256(path):
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def installation_root():
    # Keep an install-space symlink path intact; resolving it points back to the source file.
    path = pathlib.Path(__file__).absolute()
    if path.parents[2].joinpath('share', 'hl_control').is_dir():
        return path.parents[2]
    return path.parents[3]


def package_paths():
    root = installation_root()
    source_layout = root.joinpath('src', 'hl_control').is_dir()
    if source_layout:
        return {
            'root': root,
            'policy_dir': root / 'src/hl_control/policies/Velocity-G1-History-v0',
            'description_share': root / 'src/hl_description',
            'actuator_config': root / 'src/hl_description/config/joint_actuators.yaml',
            'experiment_config': root / 'src/hl_experiments/config/p3_mujoco_reference.yaml',
        }
    return {
        'root': root,
        'policy_dir': root / 'share/hl_control/policies/Velocity-G1-History-v0',
        'description_share': root / 'share/hl_description',
        'actuator_config': root / 'share/hl_description/config/joint_actuators.yaml',
        'experiment_config': root / 'share/hl_experiments/config/p3_mujoco_reference.yaml',
    }


def resolve_name(names, semantic_name):
    matches = [name for name in names if name == semantic_name or
               name.rsplit('/', maxsplit=1)[-1] == semantic_name]
    if len(matches) != 1:
        raise RuntimeError(f'expected one runtime name for {semantic_name}, found {matches}')
    return matches[0]


def joint_rate_limit(name):
    if name in ('waist_roll_joint', 'waist_pitch_joint'):
        return 30.0
    if 'hip_pitch' in name:
        return 32.0
    if 'hip_roll' in name:
        return 20.0
    if 'hip_yaw' in name:
        return 32.0
    if 'knee' in name:
        return 20.0
    if 'ankle_pitch' in name:
        return 30.0
    return 30.0


def joint_limits(name):
    if name in ('waist_roll_joint', 'waist_pitch_joint'):
        return -0.52, 0.52
    if 'hip_pitch' in name:
        return -2.5307, 2.8798
    if 'hip_roll' in name:
        return (-2.9671, 0.5236) if name.startswith('right_') else (-0.5236, 2.9671)
    if 'hip_yaw' in name:
        return -2.7576, 2.7576
    if 'knee' in name:
        return -0.087267, 2.8798
    if 'ankle_pitch' in name:
        return -0.87267, 0.5236
    return -0.2618, 0.2618


def policy_tensor_names(policy_yaml, policy_model, yaml_module, ort):
    root = yaml_module.safe_load(policy_yaml.read_text())
    model = root['models']['Velocity-G1-History-v0']
    input_defs = model['inputs']
    output_defs = model['outputs']
    session = ort.InferenceSession(str(policy_model), providers=['CPUExecutionProvider'])
    runtime_inputs = [item.name for item in session.get_inputs()]
    runtime_outputs = [item.name for item in session.get_outputs()]
    input_names = [resolve_name(runtime_inputs, item['name']) for item in input_defs]
    output_names = [resolve_name(runtime_outputs, item['name']) for item in output_defs]
    for spec, runtime_name in zip(input_defs, input_names):
        node = next(item for item in session.get_inputs() if item.name == runtime_name)
        if node.type != 'tensor(float)' or list(node.shape) != spec['shape']:
            raise RuntimeError(f'ONNX input does not match YAML: {spec["name"]}')
    for spec, runtime_name in zip(output_defs, output_names):
        node = next(item for item in session.get_outputs() if item.name == runtime_name)
        if node.type != 'tensor(float)' or list(node.shape) != spec['shape']:
            raise RuntimeError(f'ONNX output does not match YAML: {spec["name"]}')
    return root, model, input_defs, output_defs, input_names, output_names, session


def load_actuators(path, yaml_module):
    config = yaml_module.safe_load(path.read_text())
    return config['joints']


def flatten_inputs(input_defs, values):
    flat = []
    for spec in input_defs:
        tensor = values[spec['name']]
        flat.extend(float(value) for value in tensor.reshape(-1))
    return flat


def make_options():
    paths = package_paths()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=pathlib.Path, default=paths['experiment_config'])
    parser.add_argument('--policy-yaml', type=pathlib.Path,
                        default=paths['policy_dir'] / 'agile_velocity.yaml')
    parser.add_argument('--policy-model', type=pathlib.Path,
                        default=paths['policy_dir'] / 'agile_velocity.onnx')
    parser.add_argument('--description-share', type=pathlib.Path,
                        default=paths['description_share'])
    parser.add_argument('--actuator-config', type=pathlib.Path, default=paths['actuator_config'])
    parser.add_argument('--output-dir', type=pathlib.Path,
                        default=pathlib.Path('data/p3/mujoco_reference'))
    return parser


def main(argv=None):
    args = make_options().parse_args(argv)
    try:
        import mujoco
        import numpy as np
        import onnxruntime as ort
        import yaml
    except ImportError as error:
        print('p3_mujoco_reference needs mujoco, onnxruntime, numpy and PyYAML in this Python',
              file=sys.stderr)
        print(f'import failed: {error}', file=sys.stderr)
        return 2

    try:
        config = yaml.safe_load(args.config.read_text())
        policy_cfg = config['policy']
        mujoco_cfg = config['mujoco']
        controller_cfg = config['controller']
        gantry_cfg = config['gantry']
        sequence = config['sequence']
        manifest_path = args.description_share / mujoco_cfg['manifest']
        model_xml = args.description_share / mujoco_cfg['model']
        model_path = args.policy_model
        if args.policy_yaml.name != policy_cfg['config'] or model_path.name != policy_cfg['model']:
            raise RuntimeError('policy filenames differ from the frozen reference config')
        pinned_files = (
            (args.policy_yaml, policy_cfg['config_sha256']),
            (model_path, policy_cfg['model_sha256']),
            (model_xml, mujoco_cfg['model_sha256']),
            (args.actuator_config, mujoco_cfg['actuator_config_sha256']),
        )
        for path, digest in pinned_files:
            actual = sha256(path)
            if actual != digest:
                raise RuntimeError(f'checksum mismatch for {path}: {actual}')
        for line in manifest_path.read_text().splitlines():
            if not line.strip():
                continue
            expected, relative = line.split(maxsplit=1)
            path = manifest_path.parent / relative.strip()
            if sha256(path) != expected:
                raise RuntimeError(f'Unitree MJCF asset checksum mismatch: {path}')
        if mujoco.__version__ != str(mujoco_cfg['version']):
            raise RuntimeError(
                f'MuJoCo version {mujoco.__version__} differs from pinned {mujoco_cfg["version"]}')
        if args.output_dir.exists() and any(args.output_dir.iterdir()):
            raise RuntimeError(f'output directory already contains evidence: {args.output_dir}')
        args.output_dir.mkdir(parents=True, exist_ok=True)

        (yaml_root, policy_model, input_defs, output_defs, runtime_inputs, runtime_outputs,
         session) = policy_tensor_names(args.policy_yaml, model_path, yaml, ort)
        del yaml_root
        input_by_name = {item['name']: index for index, item in enumerate(input_defs)}
        output_by_name = {item['name']: index for index, item in enumerate(output_defs)}
        joint_input_names = input_defs[input_by_name['joint_pos']]['element_names'][0]
        joint_velocity_names = input_defs[input_by_name['joint_vel']]['element_names'][0]
        action_names = output_defs[output_by_name['action_joint_pos']]['element_names'][0]
        if joint_velocity_names != joint_input_names or len(joint_input_names) != 29 or \
                len(action_names) != 14:
            raise RuntimeError('policy joint order does not match the pinned History contract')

        mujoco_model = mujoco.MjModel.from_xml_path(str(model_xml))
        data = mujoco.MjData(mujoco_model)
        timestep_s = float(mujoco_cfg['timestep_s'])
        policy_period_s = float(controller_cfg['period_s'])
        control_stride = round(policy_period_s / timestep_s)
        duration_s = sum(float(item['duration_s']) for item in sequence)
        total_steps = round(duration_s / timestep_s)
        if abs(mujoco_model.opt.timestep - timestep_s) > 1.0e-12:
            mujoco_model.opt.timestep = timestep_s
        if control_stride < 1 or abs(control_stride * timestep_s - policy_period_s) > 1.0e-12:
            raise RuntimeError('physics timestep must divide the policy period exactly')
        armature = float(mujoco_cfg['armature_kg_m2'])
        for joint_id in range(mujoco_model.njnt):
            if mujoco_model.jnt_type[joint_id] == mujoco.mjtJoint.mjJNT_FREE:
                continue
            dof = int(mujoco_model.jnt_dofadr[joint_id])
            mujoco_model.dof_armature[dof] = armature
        if mujoco_model.nu != 29:
            raise RuntimeError(f'expected 29 direct torque motors, found {mujoco_model.nu}')

        joint_actuators = load_actuators(args.actuator_config, yaml)
        joint_ids = {}
        qpos_addresses = {}
        dof_addresses = {}
        actuator_ids = {}
        for name in joint_input_names:
            joint_id = mujoco.mj_name2id(mujoco_model, mujoco.mjtObj.mjOBJ_JOINT, name)
            actuator_id = mujoco.mj_name2id(mujoco_model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
            if joint_id < 0 or actuator_id < 0 or name not in joint_actuators:
                raise RuntimeError(f'MuJoCo or actuator config misses {name}')
            joint_ids[name] = joint_id
            qpos_addresses[name] = int(mujoco_model.jnt_qposadr[joint_id])
            dof_addresses[name] = int(mujoco_model.jnt_dofadr[joint_id])
            actuator_ids[name] = actuator_id

        pelvis_id = mujoco.mj_name2id(mujoco_model, mujoco.mjtObj.mjOBJ_BODY, 'pelvis')
        gantry_body_id = mujoco.mj_name2id(
            mujoco_model, mujoco.mjtObj.mjOBJ_BODY, gantry_cfg['body_name'])
        sensor_name = mujoco_cfg['root_gyro_sensor']
        sensor_id = mujoco.mj_name2id(mujoco_model, mujoco.mjtObj.mjOBJ_SENSOR, sensor_name)
        if pelvis_id < 0 or gantry_body_id < 0 or sensor_id < 0:
            raise RuntimeError('MuJoCo model misses pelvis, gantry body or root gyro sensor')
        gyro_adr = int(mujoco_model.sensor_adr[sensor_id])
        gyro_dim = int(mujoco_model.sensor_dim[sensor_id])
        if gyro_dim != 3:
            raise RuntimeError('root gyro must provide three angular velocity values')

        pelvis_xyz = mujoco_cfg['initial_pelvis_xyz_m']
        data.qpos[:3] = np.asarray(pelvis_xyz, dtype=np.float64)
        data.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
        initial = mujoco_cfg['initial_joint_positions_rad']
        for name in joint_input_names:
            data.qpos[qpos_addresses[name]] = float(initial.get(name, 0.0))
        mujoco.mj_forward(mujoco_model, data)
        gantry_offset = np.asarray(gantry_cfg['body_offset_m'], dtype=np.float64)
        attach_world = data.xpos[gantry_body_id] + \
            data.xmat[gantry_body_id].reshape(3, 3) @ gantry_offset
        gantry_anchor = np.asarray([
            attach_world[0], attach_world[1], float(gantry_cfg['anchor_height_m'])],
            dtype=np.float64)
        gantry_rope_length = max(
            float(gantry_cfg['minimum_rope_length_m']),
            abs(float(gantry_anchor[2] - attach_world[2])))
        gantry_previous_distance = -1.0
        gantry_distance_rate = 0.0
        gantry_release_s = float(gantry_cfg['enabled_during_initial_stand_s'])

        feedback = yaml.safe_load(args.policy_yaml.read_text())['pipeline']['feedback_flow']
        output_by_leaf = {name.rsplit('/', maxsplit=1)[-1]: name for name in runtime_outputs}
        state_by_input = {}
        feedback_by_input = {}
        for spec in input_defs:
            if spec.get('is_state'):
                state_by_input[spec['name']] = np.zeros(spec['shape'], dtype=np.float32)
        for output_key, targets in feedback.items():
            target = targets[0].rsplit('/', maxsplit=1)[-1]
            source = output_key.rsplit('/', maxsplit=1)[-1]
            if target not in state_by_input or source not in output_by_leaf:
                raise RuntimeError(f'bad History feedback mapping {output_key}: {targets}')
            feedback_by_input[target] = source
        if len(feedback_by_input) != len(state_by_input):
            raise RuntimeError('not all History state tensors have feedback connections')

        hold_positions = np.asarray(
            [data.qpos[qpos_addresses[name]] for name in action_names], dtype=np.float64)
        last_targets = hold_positions.copy()
        has_inference = False
        blend_ratio = 0.0
        ramp_time_s = float(controller_cfg['ramp_time_s'])
        target_limit_fraction = float(controller_cfg['target_limit_fraction'])
        root_angles = []
        first_fall_sim_s = None
        output_path = args.output_dir / 'reference.jsonl'
        timing_ms = []
        sample_count = 0
        started = time.monotonic()
        next_stage_index = 0
        stage_end_s = float(sequence[0]['duration_s'])
        current_stage = sequence[0]
        with output_path.open('w') as stream:
            for step in range(total_steps):
                sim_time_s = step * timestep_s
                while sim_time_s >= stage_end_s and next_stage_index + 1 < len(sequence):
                    next_stage_index += 1
                    current_stage = sequence[next_stage_index]
                    stage_end_s += float(current_stage['duration_s'])
                if step % control_stride == 0:
                    positions = np.asarray(
                        [data.qpos[qpos_addresses[name]] for name in joint_input_names],
                        dtype=np.float32)
                    velocities = np.asarray(
                        [data.qvel[dof_addresses[name]] for name in joint_input_names],
                        dtype=np.float32)
                    orientation = np.asarray(data.xquat[pelvis_id], dtype=np.float32)
                    angular_velocity = np.asarray(
                        data.sensordata[gyro_adr:gyro_adr + gyro_dim], dtype=np.float32)
                    command = np.asarray([
                        float(current_stage['vx_m_s']), float(current_stage['vy_m_s']),
                        float(current_stage['wz_rad_s'])], dtype=np.float32)
                    values = {
                        'root_link_quat_w': orientation.reshape(1, 4),
                        'root_ang_vel_b': angular_velocity.reshape(1, 3),
                        'velocity_commands': command.reshape(1, 3),
                        'joint_pos': positions.reshape(1, 29),
                        'joint_vel': velocities.reshape(1, 29),
                    }
                    values.update(state_by_input)
                    for spec in input_defs:
                        actual = values[spec['name']]
                        if list(actual.shape) != spec['shape'] or not np.isfinite(actual).all():
                            raise RuntimeError(f'invalid policy input {spec["name"]}')
                    feeds = {runtime_name: values[spec['name']]
                             for spec, runtime_name in zip(input_defs, runtime_inputs)}
                    infer_started = time.perf_counter()
                    outputs = session.run(runtime_outputs, feeds)
                    inference_ms = (time.perf_counter() - infer_started) * 1000.0
                    timing_ms.append(inference_ms)
                    result = {spec['name']: outputs[index]
                              for index, spec in enumerate(output_defs)}
                    for state_name, output_name in feedback_by_input.items():
                        state_by_input[state_name] = result[output_name].copy()

                    raw_target = np.asarray(
                        result['action_joint_pos'], dtype=np.float64).reshape(-1)
                    gain_kp = np.asarray(
                        result['action_joint_pos_kp_gains'], dtype=np.float64).reshape(-1)
                    gain_kd = np.asarray(
                        result['action_joint_pos_kd_gains'], dtype=np.float64).reshape(-1)
                    actual_target = np.empty(14, dtype=np.float64)
                    for index, name in enumerate(action_names):
                        lo, hi = joint_limits(name)
                        margin = target_limit_fraction * (hi - lo)
                        previous = last_targets[index] if has_inference else hold_positions[index]
                        safe = min(max(raw_target[index], lo + margin), hi - margin)
                        max_step = joint_rate_limit(name) * policy_period_s
                        actual_target[index] = min(
                            max(safe, previous - max_step), previous + max_step)
                        if gain_kp[index] <= 0.0 or gain_kd[index] <= 0.0:
                            gain_kp[index] = joint_actuators[name]['kp']
                            gain_kd[index] = joint_actuators[name]['kd']
                    has_inference = True
                    last_targets = actual_target.copy()
                    blend_ratio = min(1.0, blend_ratio + policy_period_s / ramp_time_s)
                    blended_target = hold_positions + blend_ratio * (
                        actual_target - hold_positions)

                    adapter_inputs = {
                        'root_link_quat_w': values['root_link_quat_w'].reshape(-1).tolist(),
                        'root_ang_vel_b': values['root_ang_vel_b'].reshape(-1).tolist(),
                        'velocity_commands': values['velocity_commands'].reshape(-1).tolist(),
                        'joint_pos': values['joint_pos'].reshape(-1).tolist(),
                        'joint_vel': values['joint_vel'].reshape(-1).tolist(),
                    }
                    row = {
                        'timestamp_ns': int(round(sim_time_s * 1.0e9)),
                        'stage': current_stage['stage'],
                        'command': {
                            'vx_m_s': command[0].item(), 'vy_m_s': command[1].item(),
                            'wz_rad_s': command[2].item()},
                        'adapter_inputs': adapter_inputs,
                        'inputs_flat': flatten_inputs(input_defs, values),
                        'action': raw_target.tolist(),
                        'joint_targets': actual_target.tolist(),
                        'blended_joint_targets': blended_target.tolist(),
                        'kp': gain_kp.tolist(),
                        'kd': gain_kd.tolist(),
                        'blend_ratio': blend_ratio,
                        'inference_ms': inference_ms,
                        'gantry_enabled': sim_time_s < gantry_release_s,
                    }
                    pelvis_position = np.asarray(data.xpos[pelvis_id], dtype=np.float64)
                    pelvis_quaternion = np.asarray(data.xquat[pelvis_id], dtype=np.float64)
                    qw, qx, qy, qz = pelvis_quaternion
                    roll = math.atan2(2.0 * (qw * qx + qy * qz),
                                      1.0 - 2.0 * (qx * qx + qy * qy))
                    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (qw * qy - qz * qx))))
                    root_angles.append(float(pelvis_position[2]))
                    if first_fall_sim_s is None and (pelvis_position[2] < 0.55 or
                                                     abs(roll) > 0.9 or abs(pitch) > 0.9):
                        first_fall_sim_s = sim_time_s
                    row['base_state'] = {
                        'pelvis_xyz_m': pelvis_position.tolist(),
                        'pelvis_quaternion_wxyz': pelvis_quaternion.tolist(),
                        'roll_rad': roll,
                        'pitch_rad': pitch,
                    }
                    stream.write(json.dumps(row, separators=(',', ':')) + '\n')
                    sample_count += 1
                # The PD law runs at every physics step, as in Gazebo; only its targets change at
                # 50 Hz. Torques held for a whole policy period make the robot fall.
                for name, target in zip(action_names, blended_target):
                    actuator_id = actuator_ids[name]
                    q = data.qpos[qpos_addresses[name]]
                    qd = data.qvel[dof_addresses[name]]
                    data.ctrl[actuator_id] = gain_kp[action_names.index(name)] * (target - q) - \
                        gain_kd[action_names.index(name)] * qd
                controlled = set(action_names)
                for name in joint_input_names:
                    if name in controlled:
                        continue
                    actuator = joint_actuators[name]
                    q = data.qpos[qpos_addresses[name]]
                    qd = data.qvel[dof_addresses[name]]
                    target = float(initial.get(name, 0.0))
                    data.ctrl[actuator_ids[name]] = \
                        float(actuator['kp']) * (target - q) - float(actuator['kd']) * qd

                data.xfrc_applied[:] = 0.0
                if sim_time_s < gantry_release_s:
                    attach_world = data.xpos[gantry_body_id] + \
                        data.xmat[gantry_body_id].reshape(3, 3) @ gantry_offset
                    rope_vector = attach_world - gantry_anchor
                    rope_distance = float(np.linalg.norm(rope_vector))
                    if rope_distance > gantry_rope_length and rope_distance > 1.0e-6:
                        if gantry_previous_distance >= 0.0:
                            raw_rate = (rope_distance - gantry_previous_distance) / timestep_s
                            gantry_distance_rate = 0.2 * raw_rate + 0.8 * gantry_distance_rate
                        gantry_previous_distance = rope_distance
                        extension = rope_distance - gantry_rope_length
                        damping = float(gantry_cfg['damping_n_s_m']) * max(
                            gantry_distance_rate, 0.0)
                        tension = float(gantry_cfg['stiffness_n_m']) * extension + damping
                        force_world = -tension * rope_vector / rope_distance
                        torque_world = np.cross(attach_world - data.xipos[gantry_body_id],
                                                force_world)
                        data.xfrc_applied[gantry_body_id, :3] = force_world
                        data.xfrc_applied[gantry_body_id, 3:] = torque_world
                    else:
                        gantry_previous_distance = -1.0
                        gantry_distance_rate = 0.0
                mujoco.mj_step(mujoco_model, data)

        elapsed_wall = time.monotonic() - started
        summary = {
            'result': 'complete',
            'reference_kind': 'local_cpu_mujoco',
            'official_isaac_ros_runtime': False,
            'policy_task': policy_cfg['task'],
            'policy_yaml': str(args.policy_yaml),
            'policy_model': str(model_path),
            'policy_yaml_sha256': sha256(args.policy_yaml),
            'policy_model_sha256': sha256(model_path),
            'unitree_mjcf_commit': mujoco_cfg['source_commit'],
            'unitree_mjcf_sha256': sha256(model_xml),
            'actuator_config_sha256': sha256(args.actuator_config),
            'mujoco_version': mujoco.__version__,
            'onnxruntime_version': ort.__version__,
            'numpy_version': np.__version__,
            'sequence_duration_sim_s': duration_s,
            'physics_timestep_s': timestep_s,
            'policy_period_s': policy_period_s,
            'policy_update_hz': 1.0 / policy_period_s,
            'policy_updates': sample_count,
            'wall_time_s': elapsed_wall,
            'simulated_to_wall_ratio': duration_s / elapsed_wall,
            'inference_mean_ms': statistics.fmean(timing_ms),
            'inference_p99_ms': float(np.percentile(timing_ms, 99)),
            'inference_max_ms': max(timing_ms),
            'inference_deadline_misses_over_20ms': sum(value > 20.0 for value in timing_ms),
            'final_pelvis_xyz_m': [float(value) for value in data.xpos[pelvis_id]],
            'minimum_pelvis_height_m': min(root_angles),
            'maximum_pelvis_height_m': max(root_angles),
            'fall_count_at_0p55m_or_0p9rad': int(first_fall_sim_s is not None),
            'first_fall_sim_time_s': first_fall_sim_s,
            'gantry': {
                'upstream_behavior': 'one-sided rope spring-damper, force only after extension',
                'reference_release': gantry_cfg['reference_release'],
                'reference_commit': gantry_cfg['reference_commit'],
                'enabled_initial_sim_time_s': gantry_release_s,
                'release_sim_time_s': gantry_release_s,
                'body_name': gantry_cfg['body_name'],
                'initial_rope_length_m': gantry_rope_length,
                'stiffness_n_m': float(gantry_cfg['stiffness_n_m']),
                'damping_n_s_m': float(gantry_cfg['damping_n_s_m']),
            },
            'joint_order': joint_input_names,
            'controlled_joint_order': action_names,
            'physics_settings': {
                'timestep_s': float(mujoco_model.opt.timestep),
                'gravity_m_s2': [float(value) for value in mujoco_model.opt.gravity],
                'uniform_dof_armature_kg_m2': armature,
                'integrator_enum': int(mujoco_model.opt.integrator),
                'solver_enum': int(mujoco_model.opt.solver),
            },
            'artifacts': {'reference_jsonl': str(output_path)},
        }
        summary_path = args.output_dir / 'summary.json'
        summary_path.write_text(json.dumps(summary, indent=2) + '\n')
        print(json.dumps(summary, indent=2))
    except Exception as error:
        print(f'p3_mujoco_reference: {error}', file=sys.stderr)
        return 2
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
