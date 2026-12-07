# Policy contract: the WBC-AGILE G1 velocity policy

The candidate walking policy fits our PD HAL, but it is a privileged teacher policy. Four interface checks and three plant alignments stand between it and a first walking trial; two limits remain after that (section 6).

The `Velocity-G1-v0` bundle commands the 12 leg joints at 50 Hz with position targets and PD gains. Our HAL accepts both through its `position`, `kp` and `kd` command interfaces (ADR-4). The policy also reads the true pelvis velocity, which Gazebo can supply and a real G1 cannot.

WP3.2 can build `hl_policy_controller` against this contract now. WP3.3 closes the alignment gaps before the policy drives the robot.

**Why this document exists.** P3 makes the G1 walk in Gazebo with a pre-trained policy imported as ONNX (ADR-2). A policy transfers only if the simulator gives it what it saw in training: the same inputs, rates, gains and actuator. This contract records what the candidate expects, as read on 2026-12-07, and where our stack differs.

## 1. The candidate is the privileged teacher from WBC-AGILE v1.3.0

| Item | Value |
|---|---|
| Repository | [nvidia-isaac/WBC-AGILE](https://github.com/nvidia-isaac/WBC-AGILE), read at commit `862d135a1b292ecc4161f9fc103561105e99f25d` (tag v1.4.0, 2026-11-15) |
| Bundle | `agile/data/policy/velocity_g1/leapp/Velocity-G1-v0/`, added in release v1.3.0 (commit `408a27cd`, 2026-08-17) |
| Model | `Velocity-G1-v0.onnx`: 530,604 bytes in Git LFS, ONNX opset 20 |
| Model SHA-256 | `4c92c5a64d1220ab02b042e77bdd69bcd2c0310590755c3dd53b5bde229d26e4` (MD5 `f38b037bd50a2734c9418bba14a05377`) |
| Contract file | `Velocity-G1-v0.yaml` (LEAPP config 1.1): tensor names, shapes, element names, feedback flow, 50 Hz |
| Initial state | `Velocity-G1-v0_initial_values.safetensors`: start value of the fed-back action |
| Exporter | LEAPP 0.5.2, PyTorch 2.11.0 with CUDA 12.6, Python 3.12, Ubuntu 24.04 |
| Training task | `Velocity-G1-Teacher-v0` (`velocity_env_cfg.G1LowerVelocityEnvCfg`), inferred below |
| Robot model in training | `G1_29DOF_DELAYED_DC_MOTOR` in `agile/rl_env/assets/robots/unitree_g1.py` |
| License | Apache-2.0; the repository's BSD-3-Clause part covers only `third_party/rsl_rl/patches/` |

The bundle does not name its training task. Four facts point to the teacher task rather than to the deployable history student, `Velocity-G1-History-v0`:

| Fact in the bundle | Teacher task | History student |
|---|---|---|
| `base_velocity` has 4 elements | 3 velocities plus the target pelvis height | 3 velocities only |
| `robot_root_lin_vel_b` is an input | observes the base linear velocity | does not |
| 12 action outputs | acts on the 12 leg joints | acts on 14 joints: legs plus waist roll and pitch |
| Only the last action is fed back | has no observation history | needs a 5-step history |

The student policy therefore ships only as a PyTorch checkpoint, `unitree_g1_velocity_history_state_dict.pt`. Exporting it needs Isaac Lab, which open question Q3 decides (roadmap §8).

## 2. The policy reads seven inputs and writes four outputs at 50 Hz

Each call covers one time step of 20 ms; every tensor is `float32` with a batch size of 1. The runtime feeds `last_action_out` back into `last_action_in` for the next call (LEAPP `feedback_flow`).

| # | Input | Shape | Content and unit | Frame | Source in our stack |
|---|---|---|---|---|---|
| 1 | `base_velocity` | 1 × 4 | v_x, v_y [m/s], ω_z [rad/s], target pelvis height [m] | pelvis | `/cmd_vel` from Nav2 or teleop; height 0.72 m (check V4) |
| 2 | `robot_root_lin_vel_b` | 1 × 3 | pelvis linear velocity [m/s] | pelvis | Gazebo ground truth; EKF from WP3.6 (limit P1) |
| 3 | `robot_root_ang_vel_b` | 1 × 3 | pelvis angular velocity [rad/s] | pelvis | IMU `imu_in_pelvis`; the mount has no rotation |
| 4 | `robot_root_quat_w` | 1 × 4 | pelvis orientation; the YAML names the order x, y, z, w | world | IMU orientation (check V3) |
| 5 | `robot_joint_pos` | 1 × 29 | absolute joint positions [rad] | joint | HAL `position` state interfaces, bound by name |
| 6 | `robot_joint_vel` | 1 × 29 | joint velocities [rad/s] | joint | HAL `velocity` state interfaces, bound by name |
| 7 | `last_action_in` | 1 × 12 | previous raw action [–] | – | previous `last_action_out` |

| # | Output | Shape | Content and unit | Use in our stack |
|---|---|---|---|---|
| 1 | `joint_pos` | 1 × 12 | leg joint position targets [rad], as Isaac Lab wrote them with `set_joint_position_target` | HAL `position` command interfaces (check V1) |
| 2 | `joint_pos_kp_gains` | 1 × 12 | stiffness written to the simulator [N·m/rad] | HAL `kp` command interfaces (check V2) |
| 3 | `joint_pos_kd_gains` | 1 × 12 | damping written to the simulator [N·m·s/rad] | HAL `kd` command interfaces (check V2) |
| 4 | `last_action_out` | 1 × 12 | raw action before scaling [–] | fed back as input 7 |

The graph builds the teacher's 83-element observation from these raw inputs, as the training configuration defines it:

- the command (4 elements);
- the base linear and angular velocity (3 + 3);
- the projected gravity, computed from the orientation (3);
- the joint positions minus the default pose (29);
- the joint velocities times 0.1 (29);
- the last action, clipped to ±10 (12).

The runtime therefore passes raw states and scales nothing itself. Check V1 confirms this before the first run.

## 3. Joints bind by name, because three orders meet

The policy's 29-joint inputs use Isaac Lab's articulation order, which interleaves left, right and waist joints. Its 12 outputs use the same order, filtered to the legs. Our `/joint_states` and the HAL use the order of `hl_description/config/joint_actuators.yaml`.

`hl_policy_controller` must therefore bind every index by joint name at load time. It refuses to start on a missing or an extra name, and this table is the reference for its contract test.

| Joint | Input index | Output index | `/joint_states` index | Training default [rad] | Our `stand` [rad] |
|---|---:|---:|---:|---:|---:|
| `left_hip_pitch_joint` | 0 | 0 | 0 | −0.1 | −0.1 |
| `right_hip_pitch_joint` | 1 | 1 | 6 | −0.1 | −0.1 |
| `waist_yaw_joint` | 2 | – | 12 | 0 | 0 |
| `left_hip_roll_joint` | 3 | 2 | 1 | 0 | 0 |
| `right_hip_roll_joint` | 4 | 3 | 7 | 0 | 0 |
| `waist_roll_joint` | 5 | – | 13 | 0 | 0 |
| `left_hip_yaw_joint` | 6 | 4 | 2 | 0 | 0 |
| `right_hip_yaw_joint` | 7 | 5 | 8 | 0 | 0 |
| `waist_pitch_joint` | 8 | – | 14 | 0 | 0 |
| `left_knee_joint` | 9 | 6 | 3 | 0.3 | 0.3 |
| `right_knee_joint` | 10 | 7 | 9 | 0.3 | 0.3 |
| `left_shoulder_pitch_joint` | 11 | – | 15 | 0 | 0.2 |
| `right_shoulder_pitch_joint` | 12 | – | 22 | 0 | 0.2 |
| `left_ankle_pitch_joint` | 13 | 8 | 4 | −0.2 | −0.2 |
| `right_ankle_pitch_joint` | 14 | 9 | 10 | −0.2 | −0.2 |
| `left_shoulder_roll_joint` | 15 | – | 16 | 0 | 0.2 |
| `right_shoulder_roll_joint` | 16 | – | 23 | 0 | −0.2 |
| `left_ankle_roll_joint` | 17 | 10 | 5 | 0 | 0 |
| `right_ankle_roll_joint` | 18 | 11 | 11 | 0 | 0 |
| `left_shoulder_yaw_joint` | 19 | – | 17 | 0 | 0 |
| `right_shoulder_yaw_joint` | 20 | – | 24 | 0 | 0 |
| `left_elbow_joint` | 21 | – | 18 | 0 | 0.6 |
| `right_elbow_joint` | 22 | – | 25 | 0 | 0.6 |
| `left_wrist_roll_joint` | 23 | – | 19 | 0 | 0 |
| `right_wrist_roll_joint` | 24 | – | 26 | 0 | 0 |
| `left_wrist_pitch_joint` | 25 | – | 20 | 0 | 0 |
| `right_wrist_pitch_joint` | 26 | – | 27 | 0 | 0 |
| `left_wrist_yaw_joint` | 27 | – | 21 | 0 | 0 |
| `right_wrist_yaw_joint` | 28 | – | 28 | 0 | 0 |

The training default pose bends only the hips, knees and ankles; every other joint is at 0 rad. Our `stand` posture uses the same leg angles, so the handover to the policy starts without a leg jump. Our arm angles differ, which limit E1 covers.

## 4. Training ran a delayed DC-motor model behind 200 Hz physics

**Timing.** PhysX stepped at 200 Hz (5 ms), and the policy ran on every 4th step, at 50 Hz. Each actuator group delayed its setpoints by 0 to 4 physics steps, that is 0 to 20 ms. The delay was drawn uniformly at every episode reset; the arm group had none.

**Control law.** The actuator applied τ = kp · (q\* − q) + kd · (0 − q̇), so the velocity target was zero. It then clipped τ to a DC-motor envelope that shrinks with speed:

- τ_max(q̇) = clip(τ_sat · (1 − q̇ / q̇_max), 0, τ_lim)
- τ_min(q̇) = clip(τ_sat · (−1 − q̇ / q̇_max), −τ_lim, 0)

**Action.** The raw action a becomes the target q\* = q_default + 0.25 · clip(a, −4, 4). A target therefore lies at most 1.0 rad from the default pose.

| Group | Joints | kp [N·m/rad] | kd [N·m·s/rad] | τ_lim [N·m] | q̇_max [rad/s] | τ_sat [N·m] | Armature [kg·m²] | Delay [ms] |
|---|---|---:|---:|---:|---:|---:|---:|---|
| legs | hip pitch, roll, yaw | 100 | 2.5 | 88 | 32 | 180 | 0.02 | 0–20 |
| legs | knee | 200 | 5.0 | 139 | 20 | 180 | 0.02 | 0–20 |
| feet | ankle pitch | 20 | 0.2 | 50 | 37 | 80 | 0.02 | 0–20 |
| feet | ankle roll | 20 | 0.1 | 50 | 37 | 80 | 0.02 | 0–20 |
| waist | yaw | 300 | 5.0 | 88 | 32 | 120 | 0.02 | 0–20 |
| waist | roll, pitch | 300 | 5.0 | 50 | 37 | 120 | 0.02 | 0–20 |
| arms | shoulder pitch | 90 | 2.0 | 25 | 37 | 40 | 0.02 | 0 |
| arms | shoulder roll | 60 | 1.0 | 25 | 37 | 40 | 0.02 | 0 |
| arms | shoulder yaw | 20 | 0.4 | 25 | 37 | 40 | 0.02 | 0 |
| arms | elbow | 60 | 1.0 | 25 | 37 | 40 | 0.02 | 0 |
| arms | wrist roll | 4 | 0.2 | 25 | 37 | 40 | 0.02 | 0 |
| arms | wrist pitch, yaw | 4 | 0.2 | 5 | 22 | 40 | 0.02 | 0 |

**Commands.** Training drew v_x and v_y from −1.0 to 1.0 m/s and ω_z from −1.0 to 1.0 rad/s. One robot in five stood still. The target pelvis height stayed at 0.72 m, and commands changed every 5 to 10 s.

**Model and episodes.** The robot was NVIDIA's `Robots/Unitree/G1/g1.usd` with both hands removed and self-collisions on. A random-action term moved the arms and waist yaw while the robot stood, and paused while it walked. A harness term could push the pelvis during training; the exported policy does not contain it.

## 5. Our HAL reproduces the control law; delays, limits and inertia differ

The HAL already implements the training control law, the DC-motor envelope and a setpoint delay (`hl_gz_plugins`). P0 runs it with the envelope and the delay off, and with Unitree's URDF limits. The table lists every difference that section 6 turns into work.

| Property | Training (Isaac Lab, PhysX) | Our stack after P0 (Gazebo, DART) |
|---|---|---|
| PD law, velocity target 0 | yes | yes; an unclaimed `velocity` interface means a target of 0 |
| PD update | every physics step, 200 Hz | every physics step, 1 kHz |
| Policy rate | 50 Hz | 50 Hz fits: it divides the 500 Hz controller manager rate |
| DC-motor envelope | on, τ_sat per group | implemented; on per joint through `saturation_effort`, off by default |
| Setpoint delay | uniform 0–20 ms, per episode | fixed `command_delay_steps` × 1 ms; default 0 ms |
| Armature | 0.02 kg·m² on every joint | 0.0036–0.0251 kg·m² per motor class, as rotor-disk inertia |
| Effort limit, hip roll | 88 N·m | 139 N·m (URDF) |
| Effort limit, ankles | 50 N·m | 35 N·m (URDF) |
| Effort limit, waist roll and pitch | 50 N·m | 35 N·m (URDF) |
| Velocity limit, hip roll | 32 rad/s | 20 rad/s (URDF) |
| Velocity limit, ankles | 37 rad/s | 30 rad/s (URDF) |
| Robot model | Isaac Nucleus `g1.usd`, hands removed | `unitree_ros` `g1_29dof_rev_1_0`, rubber hands, box collisions |
| Foot contact | collision shapes of the USD model | four spheres of 5 mm radius per foot, from the URDF |
| Physics engine | PhysX, 8 position and 4 velocity solver iterations | DART, 1 ms step |

## 6. Nine gaps remain, and four of them close without a simulator

The gaps fall into three groups, ordered by when they can close. Four interface checks run offline on the ONNX graph. Three plant alignments need the WP3.3 test matrix, and two limits stay and shape the mission.

### 6.1 Four interface checks run offline, before any simulation (WP3.2)

| ID | Question | Risk if wrong | Check |
|---|---|---|---|
| V1 | Is `joint_pos` the absolute target, with the 0.25 scale and the default offset inside the graph? | The legs jump by up to 1.0 rad at handover | On the default state, require `joint_pos` = q_default + 0.25 · clip(`last_action_out`, −4, 4) within 1e-5 rad |
| V2 | Do the kp and kd outputs carry the nominal leg gains of section 4? | Isaac Lab sets the simulator gains of explicit actuators to 0; zero gains would leave the legs limp | Evaluate both outputs; if they are 0, command the gains of section 4 and ignore the outputs |
| V3 | Is `robot_root_quat_w` ordered x, y, z, w, as the YAML says, or w, x, y, z, as Isaac Lab stores it? | Projected gravity flips, and the robot falls at once | Read which element the graph's gravity projection uses as the scalar part |
| V4 | Is the 4th `base_velocity` element the target pelvis height? | The policy crouches or stretches | The teacher's command appends the target height to the 3 velocities; feed 0.72 m. Our `stand` pelvis sits at 0.784 m, so expect a 64 mm drop after handover |

**The runtime question is already answered.** Jazzy's `onnxruntime_vendor` 0.1.1 ships ONNX Runtime 1.24.3 for the CPU. ONNX Runtime supports opset 20 from version 1.17 on, and WP3.2 still loads the model as its first test.

### 6.2 Three plant alignments need the WP3.3 test matrix

| ID | Difference | Proposed resolution | Measure |
|---|---|---|---|
| A1 | Actuator: delay, armature, DC-motor envelope and PD update rate | Enable the envelope with the τ_sat of section 4. Run delays of 0, 10 and 20 ms and both armature sets. Add a 5 ms zero-order hold only if the 1 kHz PD update matters | Velocity tracking error and falls per minute |
| A2 | Limits: effort limits of hip roll, ankles and waist roll and pitch; velocity limits of hip roll and ankles | Run with the training limits, set through the HAL's per-joint `effort_limit` parameter, and with the URDF limits | Peak and saturated torque per joint |
| A3 | Body and contact: USD versus URDF model, 5 mm foot spheres, DART versus PhysX | Give the feet box or multi-sphere soles; compare masses with the USD if Q3 grants access to Isaac assets; try Bullet-Featherstone | Standing drift and foot slip under a zero command |

### 6.3 Two limits remain and shape the mission

| ID | Limit | Consequence | Owner |
|---|---|---|---|
| P1 | The policy needs the true pelvis linear velocity | Gazebo ground truth feeds it in P3, tagged as privileged (ADR-9). A real G1 would need the student policy or an estimator (WP3.6) | WP3.2, WP3.6 |
| E1 | Training covered speeds up to 1.0 m/s and 1.0 rad/s, a 0.72 m stance, arms at 0 rad while walking, and no payload | Nav2 limits stay inside the envelope that WP3.4 measures. Walking with our arm poses or a 2 kg box lies outside the training data, a P4 risk | WP3.4, P4 |

## 7. WP3.2 integrates the policy as one controller chain that replaces the leg freeze controller

- `hl_policy_controller`, chained through `hl_safety_controller`, claims the 12 leg joints plus waist roll and pitch. That is the set of `legs_freeze_controller`, so one STRICT switch swaps the two (architecture §6.3).
- It drives the 12 leg joints from the policy at 50 Hz, through their `position`, `kp` and `kd` interfaces.
- It holds waist roll and pitch at 0 rad with the training gains of 300 N·m/rad and 5 N·m·s/rad, as the training actuator did.
- It leaves `velocity` and `effort` unclaimed, so the HAL applies a velocity target of 0 and no feed-forward torque, as in training.
- At load, it checks the SHA-256, every tensor name and shape, and the joint binding of section 3. It refuses to activate on any mismatch.
- `hl_safety_controller` ramps from the freeze targets to the policy targets. It can also clamp targets to the training soft limit, 90 % of each joint range.

## Sources

- WBC-AGILE at commit `862d135a` (v1.4.0): the bundle YAML; `agile/rl_env/tasks/locomotion/g1/velocity_env_cfg.py` and `velocity_history_env_cfg.py`; `agile/rl_env/assets/robots/unitree_g1.py`; `agile/rl_env/mdp/actuators/actuators.py`; `agile/rl_env/mdp/commands/commands.py`; `LICENCE`; `docs/source/deploy-policies.md`.
- WBC-AGILE release v1.3.0 (commit `408a27cd`), which added the bundle. Its task registry and teacher configuration match v1.4.0.
- This repository: `src/hl_description/config/joint_actuators.yaml`, `src/hl_description/config/postures.yaml`, `src/hl_gz_plugins/README.md`, `src/hl_control/config/controllers_pinned.yaml`.
