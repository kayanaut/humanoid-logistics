# hl_control

ros2_control controllers and their configuration: the freeze controller, the controller sets of
each locomotion mode, and joint ownership (architecture §6.3).

**Status:** P0: freeze controllers, pinned (L0) configuration. P1: upper-body trajectory controller (waist yaw and both arms).
**Later:** P2: planar base controller. P3: policy and safety controllers.

## One owner per joint

Every joint has exactly one owning controller at any time; a joint nobody owns is unpowered by the
HAL (`hl_gz_plugins`). `config/activation_sets.yaml` lists, per locomotion mode, the controllers
that are active together. `test/test_joint_ownership.py` checks that each set owns each of the 29
joints exactly once, and that controllers swapped in one switch claim identical joints.

| Controller | Type | Joints | Active (L0 pinned) |
|---|---|---|---|
| `joint_state_broadcaster` | stock | all (read) | always, 250 Hz |
| `imu_sensor_broadcaster` | stock | `imu_in_pelvis` (read) | always, 250 Hz |
| `legs_freeze_controller` | `hl_control/FreezeController` | 12 legs + waist roll/pitch | always |
| `waist_yaw_freeze_controller` | `hl_control/FreezeController` | waist yaw | upper body idle |
| `arms_freeze_controller` | `hl_control/FreezeController` | 14 arm joints | upper body idle |
| `upper_body_trajectory_controller` | `JointTrajectoryController` (position + velocity; partial goals allowed) | waist yaw + 14 arm joints | upper body acquired (starts inactive) |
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

Tests: `test/test_freeze_controller.cpp` (in-memory interfaces), `test/test_load_freeze_controller.cpp`
(pluginlib export), `test/test_joint_ownership.py` (static ownership of every activation set). The
runtime checks (STRICT swap, PD step response) are simulator tests in `hl_bringup`.

See [architecture.md §6.3](../../docs/architecture.md) and the [roadmap](../../docs/roadmap.md).
