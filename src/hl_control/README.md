# hl_control

ros2_control controllers and their configuration: the freeze controller, the planar base
controller, the controller sets of each locomotion mode, and joint ownership (architecture §6.3).

**Status:** P0: freeze controllers, pinned configuration. P1: upper-body trajectory controller (waist yaw and both arms).
P2: planar base controller. P3: the walking policy, used in Gate 3.
**Walking:** the `dynamic` activation set loads `policy_controller` for NVIDIA's
`Velocity-G1-History-v0` bundle. CMake downloads the YAML and ONNX model into the build tree,
pins the YAML to Isaac ROS learned-policies commit `564e93b` and the model to AGILE commit
`ad4ff6e`, verifies both SHA-256 hashes, then installs both under
`share/hl_control/policies/`. This export has no safetensors initial-state file; its recurrent
feedback tensors start at zero.
The P3 launch exposes `policy_gain_scale` from 0.25 to 2.0 for the one-factor alignment sweep.
Its default of 1.0 preserves the exported policy gains.

## One owner per joint

Every joint has exactly one owning controller at any time; a joint nobody owns is unpowered by the
HAL (`hl_gz_plugins`). `config/activation_sets.yaml` lists, per locomotion mode, the controllers
that are active together. `test/test_joint_ownership.py` checks that each set owns each joint exactly
once (29 in the pinned mode, 32 with the virtual joints of the planar mode), and that controllers swapped in one switch claim identical joints.

| Controller | Type | Joints | Active (pinned and planar base) |
|---|---|---|---|
| `joint_state_broadcaster` | stock | all (read) | always, 250 Hz |
| `imu_sensor_broadcaster` | stock | `imu_in_pelvis` (read) | always, 250 Hz |
| `legs_freeze_controller` | `hl_control/FreezeController` | 12 legs + waist roll/pitch | always |
| `waist_yaw_freeze_controller` | `hl_control/FreezeController` | waist yaw | upper body idle |
| `arms_freeze_controller` | `hl_control/FreezeController` | 14 arm joints | upper body idle |
| `upper_body_trajectory_controller` | `JointTrajectoryController` (position + velocity; partial goals allowed) | waist yaw + 14 arm joints | upper body acquired (starts inactive) |
| `planar_base_controller` | `hl_control/PlanarBaseController` | virtual x, y, yaw | always on the planar base |
| `base_state_broadcaster` | stock | virtual x, y, yaw (read) | always on the planar base, 100 Hz |
| `policy_controller` | `hl_control/PolicyController` | History bundle's 14 named leg and waist joints | P3 pilot, 50 Hz |
| `step_test_controller` | `ForwardCommandController` (position) | all 29 | test only (`config/step_test_controller.yaml`) |

The upper body changes owner in **one STRICT** `switch_controller` call. Both freeze controllers together claim the same 15 joints as the trajectory controller (`swaps` in `config/activation_sets.yaml`):

```bash
ros2 control switch_controllers --strict \
  --deactivate arms_freeze_controller waist_yaw_freeze_controller \
  --activate upper_body_trajectory_controller
```

A goal may name the arm joints only: the waist then holds its position. The place skill turns the waist to face the shelf.

`controller_manager` runs at 500 Hz, and the HAL runs the motor PD law at the 1 kHz physics rate.
Controllers send references (position, velocity) and, if they claim them, gains.

## `hl_control/FreezeController`

Holds its joints: the owner of every joint that no skill or policy drives.

| Parameter | Default | Meaning |
|---|---|---|
| `joints` | (required) | Joints to own. Claims `position` and `velocity` of each. |
| `kp`, `kd` | `[]` | Hold gains per joint. Empty: the HAL's defaults (`hl_description/config/joint_actuators.yaml`), and the `kp`/`kd` interfaces stay unclaimed. |
| `target_positions` | `[]` | Optional posture to move to after activation. Empty: hold the activation pose. |
| `ramp_time` | 2.0 s | Duration of the smooth (smoothstep) move to `target_positions`, with matching velocity feed-forward. |
| `bumpless_max_offset` | 0.1 rad | On activation, start from the position command already on the interface (the HAL's boot hold or the previous owner's last reference) if it is within this distance of the measured position, else from the measured position. This keeps gravity sag (up to 0.07 rad at the wrists with the default gains) from accumulating over controller swaps, without following a diverged previous owner. |

## `hl_control/PlanarBaseController`

Moves the planar robot over the floor. It reads `/cmd_vel` (`geometry_msgs/TwistStamped`, in the
frame of the robot) and the stop lock `/hl/safety/estop`, and writes position and velocity
references for the three virtual joints. `config/controllers_planar.yaml` sets the envelope.

| Parameter | Value | Meaning |
|---|---|---|
| `max_velocity` | 0.5 m/s, 0.2 m/s, 0.6 rad/s | forwards, sideways and turning |
| `max_acceleration` | 0.5 m/s², 0.4 m/s², 1.0 rad/s² | while a command is followed |
| `stop_deceleration` | 1.5 m/s², 1.0 m/s², 3.0 rad/s² | on an E-stop, and when commands end |
| `command_timeout` | 0.5 s | time without a command until the base brakes |
| `max_lead` | 20 mm, 20 mm, 0.04 rad | how far the reference may run ahead of a blocked base |

The base stops by itself: it needs no other node to brake. After an E-stop it accepts commands only
when the lock is clear.

Tests: `test/test_freeze_controller.cpp` (in-memory interfaces), `test/test_policy_controller.cpp` (the posture the walking policy holds), `test/test_planar_base.cpp` (limits,
turns, timeout, E-stop and a blocked base), `test/test_load_controllers.cpp` (pluginlib exports), `test/test_joint_ownership.py` (static ownership of every activation set). The
runtime checks (STRICT swap, PD step response, base limits and stops) are simulator tests in `hl_bringup`.

See [architecture.md §6.3](../../docs/architecture.md) and the [roadmap](../../docs/roadmap.md).
