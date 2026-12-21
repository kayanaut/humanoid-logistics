# Policy contract: NVIDIA AGILE Velocity-G1-History-v0

Use the shipped History export for P3 because it matches the intended 14-joint, proprioceptive
controller. The older `Velocity-G1-v0` teacher contract in this document's history described a
different model and no longer guides implementation.

## The build pins the History export and model

| Item | Pinned value |
|---|---|
| Task | `Velocity-G1-History-v0` |
| Config | `isaac_ros_learned_policies` commit `564e93b`, `agile_velocity.yaml` |
| Config SHA-256 | `b2648754c57863704225f47035b6628d6e1a68829673b759bff2e40cced0c0c2` |
| Model source | WBC-AGILE commit `ad4ff6ee6b38da207592b3e71dcee4c118049f6d` |
| Installed model name | `agile_velocity.onnx` |
| Model SHA-256 | `8995f2462ba2d0d83afe08905148f6373990d50018610663a539225d268ef33b` |
| Runtime | ONNX Runtime CPU, one intra-op and one inter-op thread |
| Control interval | 20 ms, or 50 Hz |
| Initial state file | None in NVIDIA's shipped G1 bundle; feedback state starts at zero |

`hl_control` downloads both files into its build tree and installs them together. CMake verifies
both SHA-256 digests and checks that the YAML names the same task, model and model digest. The
YAML and ONNX URLs name immutable source commits.

The History YAML defines seven feedback state inputs. It does not reference a separate
`.safetensors` file. The controller resets all seven state tensors to zero at activation, then
feeds the corresponding ONNX outputs back on each inference.

## The YAML defines proprioceptive inputs and 14 controlled joints

| Input | Shape | Meaning and units |
|---|---:|---|
| `root_link_quat_w` | 1 × 4 | Pelvis orientation, world frame, quaternion order w, x, y, z |
| `root_ang_vel_b` | 1 × 3 | Pelvis angular velocity, body frame, rad/s |
| `velocity_commands` | 1 × 3 | Body forward and lateral velocity in m/s, yaw rate in rad/s |
| `joint_pos` | 1 × 29 | G1 joint positions in rad, ordered by YAML names |
| `joint_vel` | 1 × 29 | G1 joint velocities in rad/s, ordered by YAML names |
| `last_actions` | 1 × 14 | Previous policy action, fed back from the ONNX graph |
| `base_ang_vel_history` | 1 × 5 × 3 | Five angular-velocity samples |
| `projected_gravity_history` | 1 × 5 × 3 | Five projected-gravity samples |
| `velocity_commands_history` | 1 × 5 × 3 | Five command samples |
| `controlled_joint_pos_history` | 1 × 5 × 14 | Five controlled-position samples |
| `controlled_joint_vel_history` | 1 × 5 × 14 | Five controlled-velocity samples |
| `actions_history` | 1 × 5 × 14 | Five action samples |

The action order comes from `action_joint_pos.element_names`:

`left_hip_pitch`, `right_hip_pitch`, `left_hip_roll`, `right_hip_roll`, `waist_roll`,
`left_hip_yaw`, `right_hip_yaw`, `waist_pitch`, `left_knee`, `right_knee`, `left_ankle_pitch`,
`right_ankle_pitch`, `left_ankle_roll`, and `right_ankle_roll`.

The full joint names use the `_joint` suffix. The controller binds every input and output by name,
checks every tensor shape and rejects any mismatch before activation.

## The controller ramps targets and holds on invalid input

`policy_controller` reads 29 position and velocity state interfaces. It reads `/imu/data` and
`/cmd_vel`, then runs the ONNX graph at 50 Hz. It claims position, velocity, `kp` and `kd` command
interfaces for the 14 policy joints. The upper-body freeze controllers keep the arms and waist yaw
at their spawned posture.

The controller starts from the measured joint pose and ramps policy influence over 2 s. It limits
each output to 95% of the URDF joint range and the URDF velocity limit. Invalid inputs or failed
inference return the joints to the captured pose. Zero or invalid policy gains fall back to the
WBC-AGILE training gains.

The debug topics expose ordered inputs, target positions, gains and timing:

| Topic | Contents |
|---|---|
| `/hl/policy/inputs` | Flattened inputs; each MultiArray dimension carries its YAML input name |
| `/hl/policy/joint_targets` | Policy joint names and blended target positions |
| `/hl/policy/kp`, `/hl/policy/kd` | Gains in policy output order |
| `/hl/policy/timing` | Inference ms, deadline misses and blend ratio |

## The reference sequence gives repeatable MuJoCo commands

`p3_command_sequence.py --profile reference --direct-cmd-vel` runs a 60 s sequence through
NVIDIA's `/cmd_vel` interface. It stands for 10 s, walks forward at 0.25 m/s for 20 s, stops for
10 s, turns at 0.2 rad/s for 10 s, then stops for 10 s. The forward segment requests 5 m, and the
turn requests 2 rad.

Enable NVIDIA's `publish_debug_topics` option and select `action_joint_pos` as the debug action.
Start an MCAP recording before the command sequence:

```bash
ros2 bag record --use-sim-time --storage mcap -o data/p3/mujoco_reference/reference \
  /cmd_vel /imu/data /joint_states \
  /inference_controller/debug_observation /inference_controller/debug_action
```

Then run the sequence with simulation time enabled. It sends a zero twist for 1 s, enables NVIDIA's
safety blend, and runs the 60 s profile:

```bash
ros2 run hl_experiments p3_command_sequence.py --profile reference --direct-cmd-vel \
  --enable-nvidia-policy --output data/p3/mujoco_reference/commands.csv \
  --ros-args -p use_sim_time:=true
```

`p3_replay_trace.py` pairs NVIDIA inputs and actions within 10 ms. It also joins raw IMU, joint
state, and command samples from the MCAP. CPU replay rebuilds observations in YAML order. It checks
seven history tensors against reset and feedback, then runs the pinned ONNX model. It compares 14
joint targets within 0.001 rad and adapter inputs within `1e-5` in each input's native unit. It
reports mean and maximum inference time plus updates above 20 ms:

```bash
ros2 run hl_experiments p3_replay_trace.py --bag data/p3/mujoco_reference/reference \
  --output data/p3/mujoco_reference/reference.jsonl
ros2 run hl_control p3_policy_replay \
  --policy-yaml "$(ros2 pkg prefix hl_control)/share/hl_control/policies/Velocity-G1-History-v0/agile_velocity.yaml" \
  --trace data/p3/mujoco_reference/reference.jsonl --abs-tolerance-rad 0.001
```

The CPU adapter built, and Gazebo traces show 50 Hz updates with no inference deadline misses.
The host runs ROS Jazzy, and NVIDIA's Isaac ROS 5.0 binary setup targets ROS Lyrical. The trace
and replay from NVIDIA's runtime therefore remain pending. A local CPU MuJoCo reference stands in
for them and passes the replay; see the [pilot report](performance/p3_pilot.md).

## The Gazebo pilot keeps G3 unchanged

`p3.launch.py` is opt-in. It selects a floating base, a flat world, neutral arms, and disabled
camera and LiDAR. A collision-free detachable pelvis support holds the robot while the policy
ramps in. The pilot releases that support at 5 s, then stands unsupported for 30 s, walks 5 m at
0.25 m/s, and stops over 10 s.

`run_p3_pilot.py --trials 3` starts three fresh headless local Gazebo trials. Each result stores an
MCAP, command CSV, monitor CSV, monitor JSON, logs and separate startup, active simulated, active
wall, shutdown and total wall times. The monitor records fall tilt, pelvis height, command versus
actual velocity, ankle-link clearance and slip proxy, joint torque and HAL saturation. An ankle
link is a clearance proxy; the current robot has no dedicated foot contact sensor.

The pilot is diagnostic evidence. It does not change G3's 20-run course, zero-fall, velocity RMSE,
RTF or navigation-success criteria.
