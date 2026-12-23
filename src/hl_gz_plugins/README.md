# hl_gz_plugins

`hl_gz_lowcmd_system` is the motor-level hardware abstraction (HAL) of the simulated G1 (ADR-4). It turns Unitree `rt/lowcmd`-style commands (q, q̇, τ, kp, kd) into joint torques on every 1 ms physics step. Controllers and imported policies therefore drive a motor PD loop, as on the real robot.

**Status:** P0, implemented; all 29 joints pass the step-response test (`hl_bringup`).
**Later:** actuator alignment with the policy contract (WP3.3), which P3 planned but did not run. The scenario randomiser lives in `hl_gazebo`.

## The HAL evaluates the motor law at the physics rate

Each joint receives τ = τ_ff + kp · (q\* − q) + kd · (q̇\* − q̇), clamped to its actuator limits.

`gz_ros2_control` 1.2.20 calls `write()` on every physics step but `read()` only at the controller manager rate. The HAL therefore reads q and q̇ from Gazebo inside `write()`. The PD loop thus runs at 1 kHz, while `controller_manager` runs at 500 Hz.

`/hl/hal/stats` measures both rates in simulated time: 1000 Hz for `write()` and 500 Hz for `read()` in every P0 run.

## Claims decide which terms act

A controller powers a joint only through the command interfaces it claims. This is the HAL contract that joint ownership in `hl_control` relies on.

| Claimed interfaces of a joint | Torque the HAL applies |
|---|---|
| none | 0 N·m: the joint is unpowered |
| `position` | kp · (q\* − q) + kd · (0 − q̇); a NaN position holds the position measured at claim time |
| `velocity` | kd · (q̇\* − q̇); with `position` also claimed, q̇\* replaces the 0 |
| `effort` | adds the feed-forward torque τ_ff |
| `kp`, `kd` | per-step gains from the command; unclaimed or non-finite gains fall back to the joint's defaults |

**Boot hold.** Until a controller first claims a joint, the HAL holds the spawn posture with the default gains (`hold_initial_until_claimed`). From then on, a joint without claims is unpowered, and `/hl/hal/stats` counts it in `unpowered_joints`.

## Interfaces and parameters

| Interface | Names | Unit |
|---|---|---|
| Command, per joint | `position`, `velocity`, `effort`, `kp`, `kd` | rad, rad/s, N·m, N·m/rad, N·m·s/rad |
| State, per joint | `position`, `velocity`, `effort` | rad, rad/s, N·m (motor torque after clamping) |
| State, IMU `imu_in_pelvis` | `orientation.{x,y,z,w}`, `angular_velocity.{x,y,z}`, `linear_acceleration.{x,y,z}` | –, rad/s, m/s² |

The IMU values come from the Gazebo IMU sensor of the same name, over gz-transport.

| Parameter | Scope | Default | Meaning |
|---|---|---|---|
| `kp`, `kd` | joint, required | – | default gains; `hl_description/config/joint_actuators.yaml` |
| `effort_limit` | joint | URDF `<limit effort>` | torque clamp [N·m] |
| `saturation_effort` | joint | 0 (off) | stall torque of the DC-motor torque–speed line [N·m]; the URDF velocity limit is the no-load speed |
| `initial_value` | joint, position state | 0 rad | spawn posture, held until the first claim |
| `command_delay_steps` | hardware | 0 | setpoint delay in physics steps of 1 ms |
| `viscous_friction`, `coulomb_friction` | hardware | 0 | gearbox friction [N·m·s/rad], [N·m]; acts even when unpowered |
| `hold_initial_until_claimed` | hardware | true | boot hold, see above |
| `stats_period` | hardware | 1.0 s | simulated time between two statistics messages |

## Statistics show rates, saturation and unpowered joints

The HAL publishes a `diagnostic_msgs/DiagnosticArray` on `/hl/hal/stats` and `/diagnostics` once per simulated second. Its keys are `write_rate_hz`, `read_rate_hz`, `expected_read_rate_hz`, `real_time_factor`, `sim_time`, `window_sim_s`, `saturated_steps`, `saturated_joints`, `max_effort_ratio`, `unpowered_joints` and `total_writes`. The level turns to WARN when `read()` runs below 95 % of the controller manager rate.

## Tests

- `test/test_pd_actuator.cpp`: the motor law, every claim rule, NaN handling, clamps, the DC-motor envelope, friction and the delay.
- `test/test_plugin_loading.cpp`: the plugin is exported for `gz_ros2_control`.
- `hl_bringup/test/test_pd_step_response.py` (label `simulator`): all 29 joints against the predicted second-order response.

## Known limits

- SDF 1.11 and gz-physics 7 have no rotor armature. `hl_description` adds it to the child link as a rotor disk, which keeps the explicit PD loop stable at 1 kHz.
- The delay is fixed for a run, whereas Isaac Lab draws it per episode ([policy contract](../../docs/policy_contract_wbc_agile_g1.md), gap A1).

See [architecture.md §6.3](../../docs/architecture.md#63-hal-plugin-and-controllers-hl_gz_plugins-hl_control) and the [roadmap](../../docs/roadmap.md).
