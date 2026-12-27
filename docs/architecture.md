# System Architecture: How the Humanoid Logistics Simulation Works

**Status:** v0.5, 2026-12-26, after Gate 4. This is the current architecture; phases add components to it, not layers.
**Companion documents:** [literature_review.md](literature_review.md) · [roadmap.md](roadmap.md) · [glossary](glossary.md) · [original brief](archive/project_context.md)

The simulation runs as six layers, from the Gazebo world (L0) up to the mission API (L5), plus a safety supervisor, observability and an experiment runner beside them. This document describes each layer in enough detail to build it: operating modes, interfaces, timing, safety, orchestration and data. The decision record is at the end (§13).

---

## 1. Reading guide

| If you want to know…                                          | Read     |
| -------------------------------------------------------------- | -------- |
| The decisions the architecture rests on                        | §2      |
| The big picture                                                | §3–§4 |
| How we get a full mission working before dynamic walking works | §5      |
| What has to be built for the G1 robot in Gazebo                | §6      |
| Exact topics, actions, frames and rates                        | §7      |
| Safe stop and recovery                                         | §8–§9 |
| How KPIs are measured                                          | §10     |
| Where code lives                                               | §11     |

---

## 2. Four fixed decisions frame the architecture

- **ROS 2 Jazzy with Gazebo Harmonic.** Gazebo is the only runtime simulator; walking policies trained elsewhere enter as ONNX files (ADR-1, ADR-2).
- **Unitree G1 with 29 degrees of freedom.** The MVP uses rubber hands and a two-handed squeeze grasp (ADR-3).
- **Foxglove for visualisation,** with MCAP recordings of every trial (ADR-7).
- **Phases and gates, not calendar dates.** Each phase adds components to the layers below; the layers themselves stay fixed ([roadmap](roadmap.md)).

---

## 3. Design principles

1. **Swappable hardware abstraction.** Everything above the hardware abstraction layer (HAL) talks to `ros2_control` interfaces and standard ROS topics. Gazebo today and the real G1 later are different HAL plugins, not different stacks.
2. **One owner per joint.** Each joint belongs to exactly one controller at any instant. A controller switch is atomic: it either fully happens or nothing changes. A joint that no controller claims is unpowered, by design. This pattern is taken from grove-g1 and isaac_ros_deploy.
3. **Skills are actions.** Anything that runs for longer than one control cycle is a cancellable action with feedback, and its failure message names the phase that failed.
4. **Safety does not depend on mission logic.** Stopping never requires the behaviour tree to be alive.
5. **Ground truth and real estimators publish on the same interfaces.** Simulator ground truth (object poses, odometry) is published on the *same* topics as real estimators, tagged with its source. Skills never know which source they are reading. Components refuse sim-only sources when not in simulation.
6. **Every run is measurable.** Each trial is seeded, recorded to MCAP, and produces one KPI record.
7. **Degrade, don't block.** Every advanced capability (dynamic walking, learned perception, physics-only grasping) has a simpler mode behind the same interface. The end-to-end mission can always run.

---

## 4. Layered architecture

Commands flow down from the mission to the joints, and sensor data flows back up. The safety supervisor acts on the control layer directly, so a stop never depends on the mission logic.

![System architecture: six runtime layers from the Gazebo world (L0) to the mission API (L5), with the safety supervisor, observability and the experiment runner beside them](system_architecture.svg)

| Layer                           | Responsibility                                                                     | Main components                                                                                                                                                                   | Rates                                         |
| ------------------------------- | ---------------------------------------------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | --------------------------------------------- |
| **L0 Simulation**         | Physics, world, sensors                                                            | Gazebo Harmonic (DART), world SDF, G1 model, DetachableJoint, scenario randomiser                                                                                                 | Physics at 1 kHz                              |
| **L1 Platform / HAL**     | Turns joint commands into torques; exposes sensors as ROS 2                        | `hl_gz_lowcmd_system` (a custom `gz_ros2_control` system), `ros_gz_bridge`, `robot_state_publisher`                                                                       | 500–1000 Hz control, sensors at native rates |
| **L2 Real-time control**  | Balance or base motion, arm trajectories, joint ownership, controller-level safety | `controller_manager`, `hl_planar_base_controller` / `policy_controller`, `hl_freeze_controller`, `JointTrajectoryController`, broadcasters | 50 Hz policy inside a 500–1000 Hz loop       |
| **L3 Robot intelligence** | Perceive, localise, plan motion and paths, run skills                              | Perception and `hl_object_pose_source`, state estimation, Nav2, MoveIt 2, `hl_manipulation`, `hl_locomotion_skills`                                                         | 5–30 Hz                                      |
| **L4 Orchestration**      | Sequence skills into a mission, handle failures, report status                     | `hl_mission_manager`, BT executor (BT.CPP v4), Groot2                                                                                                        | BT ticks at 10–20 Hz                         |
| **L5 Application**        | Mission requests from an operator or a test                                        | `/hl/mission/execute` action, Foxglove panels | On demand                                     |
| **Cross-cutting**         | Safety supervisor, observability, experiments                                      | `hl_safety`, `hl_monitoring`, `hl_experiments`                                                                                                                              | 1–100 Hz                                     |

---

## 5. Operating modes: how the mission runs before walking works

### 5.1 Locomotion modes

Every mode takes the same `/cmd_vel` input and publishes the same `/odom` and TF. Nav2, the skills and the behaviour tree **do not change** between modes. Only the controller set and the robot-description variant change, and both are selected by a launch argument: `locomotion_mode:=pinned|planar|dynamic`. The modes are numbered L0–L3 in older records; the [glossary](glossary.md) maps the numbers, which differ from the layer numbers of §4.

| Mode                               | Description variant                                                                                                                    | Controller on the legs                                                                                                                                                                                               | What it shows                                                        | Used in  |
| ---------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | -------------------------------------------------------------------- | -------- |
| **Pinned** (`pinned`)        | Pelvis welded to the world                                                                                                             | `hl_freeze_controller` holds a standing pose                                                                                                                                                                       | Stationary manipulation and perception                               | P1       |
| **Planar base** (`planar`)   | Three virtual joints (x, y, yaw) between the world and the pelvis at standing height. Legs are frozen and the feet hang 5 mm above the floor. | `hl_planar_base_controller` turns `/cmd_vel` into references for the virtual joints, inside a walking-like envelope: 0.5 m/s forwards, 0.2 m/s sideways and 0.6 rad/s, with acceleration limits | The **end-to-end mission**: navigation, approach, carry, place | P2 (MVP) |
| **Walking** (`dynamic`)      | Floating base. A detachable pelvis support holds the robot through the policy ramp.                                                     | `policy_controller` (ONNX velocity policy at 50 Hz), with target limits and a captured-pose hold on invalid input; `robot_localization` fuses IMU and stance-foot velocity for odometry; AMCL corrects it on the LiDAR | Walking between stations with Nav2 and AMCL, without a box (Gate 3) | P3       |
| **Walking with payload** (up to 1 kg) | Same as walking                                                                                                                  | The same walking policy; a carry posture keeps the box close to the torso, and the velocity gate lowers the limits                                                                                                                  | The **end-to-end mission** while walking, with AMCL and a LiDAR measurement of the truck (Gate 4) | P4       |

> **Honesty rule:** the active locomotion mode is shown in Foxglove and stored in every KPI record. A planar-base run is reported as "kinematic locomotion", never as walking.

### 5.2 Grasp modes

- **physics**: the box is held only by the palms' contact forces, from the two-handed squeeze.
- **assisted**: once both palms are in contact and the squeeze offset has been reached, the manipulation server publishes `/hl/grasp_assist/attach`. A DetachableJoint then fixes the box to one palm. On place, it publishes `/hl/grasp_assist/detach`.
- Both modes run the same MoveIt plans. KPIs report the grasp success rate *per mode*. The gap between the two modes is a direct measure of contact-simulation fidelity.

### 5.3 Perception sources

`hl_object_pose_source` publishes `/hl/objects` (`vision_msgs/Detection3DArray`, poses in `map`) from one configured source:

| `object_source`    | Input                                                                            | Use                                                          |
| -------------------- | -------------------------------------------------------------------------------- | ------------------------------------------------------------ |
| `sim_ground_truth` | Gazebo PosePublisher via the bridge                                              | P1 bring-up; the baseline for pose-error KPIs                |
| `fiducial`         | ArUco or AprilTag on the box faces (RGB) plus depth                              | P1 and P2. Robust, and comparable to labels on real parcels. |
| `learned`          | A 2D detector or segmenter on RGB, then a cuboid fitted to the depth point cloud | Planned, not implemented; would train on synthetic Gazebo renders |

---

## 6. Platform, simulation and HAL: what must be built

### 6.1 Every box and slot lies inside the measured reach of the robot

- **Dock-height warehouse**, about 20 × 15 m. The floor is level with the truck bed, so there are no steps. It contains:
  - a **pick station**: a table or roller conveyor at 0.75–0.85 m with boxes on it;
  - a **dock door with a dock leveler**: a plate that lies flush with the floor, so the planar base can cross it;
  - a **box truck** reversed onto the dock, doors open;
  - a **placement zone** inside the truck: a shelf or roll cage at 0.75–0.85 m. Placing on the floor is a stretch goal.
- **Boxes:** 0.30 × 0.20 × 0.20 m, 0.5–2.0 kg, friction μ ≈ 0.5, fiducial markers on the faces.
- **Scenario randomiser** (`hl_gz_plugins` or a spawn script). Using a seed, it varies:
  - box pose (±0.10 m, ±20° yaw), mass and friction;
  - which slot in the truck to use;
  - the robot's start pose;
  - lighting.
- **P1 cell world** (`config/p1_cell.yaml`, rendered per seed by `hl_gazebo/scenario.py`): the pinned robot faces a 0.75 m table from x = 0.15–0.34 m. The adjacent shelf spans x = 0.34–0.95 m and y = −0.55–0.20 m. Its table-facing edge stays open.
  The box centre samples x = 0.30–0.325 m, y = ±0.05 m, and yaw = ±12°. Mass ranges from 0.5–2.0 kg; friction ranges from μ = 0.4–0.6. The slot centre is (0.38, 0.00) m and preserves pickup yaw.
  The box catalogue contains three sizes. Tests check reach and cell clearances in `src/hl_manipulation/test/`. The campaign reports grasp and mission rates separately.

- **P2 warehouse** (`config/p2_warehouse.yaml`, same renderer): a flat hall with a 0.75 m pick table and the open side of a truck, whose deck lies at 0.75–0.85 m. Each piece of furniture is described in the frame of its **station**, the place on the floor where the robot stands at work. The mission reads the stations from the scenario record.
  The robot starts 2.0 m from the table. The truck stands 2.4 m to the side, turned by 90°, so every delivery contains a turn with the box. The seed also draws the light (`lighting:=varied`, the default for P2), from a dim hall to full sun through the dock door. Dock details follow with the full warehouse (WP2.1).

### 6.2 Robot description (`hl_description`)

- **Source:** the official `unitree_ros/robots/g1_description` (BSD-3). The MVP uses `g1_29dof_rev_1_0.urdf`: 29 actuated joints and passive `*_rubber_hand` links. The Dex3-1 variant `g1_29dof_with_hand_rev_1_0.urdf` (43 joints) is optional later.
- **xacro wrapper** with:
  - the `ros2_control` tags;
  - Gazebo sensors: an `rgbd_camera` on `d435_link`, a `gpu_lidar` on `mid360_link`, and an `imu` on `imu_in_pelvis`;
  - simplified collision geometry (boxes for the feet and palm pads);
  - three variants for the locomotion modes: `pinned`, `planar`, `floating`. The virtual joints of `planar` exist only in the simulated robot; MoveIt uses the same model in every mode.
- **Tasks:** add the world attachment for each variant (the URDF's own `world` link and floating joint are commented out); check masses and inertias; tune foot and palm contact (μ, soft-contact parameters); check every joint limit and effort limit against `rt/lowcmd` conventions.

### 6.3 HAL plugin and controllers (`hl_gz_plugins`, `hl_control`)

**`hl_gz_lowcmd_system`** is a `gz_ros2_control` system plugin that emulates Unitree motor-level commands.

- **Command interfaces per joint:** `position`, `velocity`, `effort`, `kp`, `kd`.
- **Control law:** τ = τ_ff + kp·(q* − q) + kd·(dq* − dq), clamped to the URDF effort limits.
- **Optional actuator model:** command delay, torque–speed limit and joint friction. These parameters are tuned so that imported policies see the actuator they were trained on.
- **State interfaces:** position, velocity and effort per joint, plus the IMU (orientation, angular velocity, linear acceleration).
- **Rate:** the PD law is evaluated at the physics rate (1 kHz). P0 verified that `gz_ros2_control` calls `write()` on every physics step and `read()` at the `controller_manager` rate, so `controller_manager` runs at 500 Hz (ADR-11).
- **Why not the stock interfaces?** The stock position interface is not a motor-like PD loop. Policies and the real robot both use kp/kd PD, so this plugin is what lets controllers move from simulation to robot unchanged (ADR-4).

**Controllers.** The pattern follows grove-g1 and isaac_ros_deploy. Every joint has exactly one owner:

| Controller                                                     | Joints                     | Active when                                                                                                        |
| -------------------------------------------------------------- | -------------------------- | ------------------------------------------------------------------------------------------------------------------ |
| `legs_freeze_controller`                                     | 12 legs + waist roll/pitch | pinned and planar base; inactive while walking                                                                      |
| `hl_planar_base_controller`                                  | virtual x, y, yaw          | planar base                                                                                                        |
| `policy_controller`                                      | 12 legs + waist roll/pitch | walking                                                                                                            |
| `waist_yaw_freeze_controller`                                | waist yaw                  | until the upper body is acquired                                                                                   |
| `arms_freeze_controller`                                     | 14 arm joints              | until the upper body is acquired                                                                                   |
| `upper_body_trajectory_controller` (JTC)                     | waist yaw + the 14 arm joints | while a manipulation skill holds the upper body; it turns the torso within ±2.618 rad to reach the shelf      |
| `joint_state_broadcaster`, `imu_sensor_broadcaster`        | —                         | always                                                                                                             |

- **Upper body.** The two freeze controllers together claim the same 15 joints as the upper-body trajectory controller. They are swapped in **one** `switch_controller` call, so the joints are never left unclaimed.
- **Planar base.** `hl_planar_base_controller` integrates `/cmd_vel` into position and velocity references, and the HAL drives the three virtual joints with the same PD law as the motors.
  - The push is limited to 300 N and 100 N·m. If something blocks the base, the reference waits at most 20 mm ahead of it, so the robot cannot build up force against a table.
  - The virtual yaw drive has a rotor inertia of 1 kg·m², because the waist and the hips give way within one physics step (ADR-15).
- **Walking safety.** `policy_controller` ramps over 2 s, clamps targets to 95% of the URDF joint
  range, and enforces each URDF velocity limit. Invalid inputs return the policy joints to their
  captured posture. `p3_monitor.py` latches the E-stop after a fall; the runner closes Gazebo to
  reset the trial. A chained safety controller that detects a fall inside the control loop is planned for P4 (hazard H8).

---

## 7. Interfaces, frames and timing

### 7.1 Interface contract

Project interfaces live under `/hl/`, and their types are in `hl_msgs`. QoS: **R** = reliable, **BE** = best effort, **TL** = transient local.

| Interface                                                                              | Kind / type                                        | Producer → consumer                                                       | Rate / QoS                              |
| -------------------------------------------------------------------------------------- | -------------------------------------------------- | -------------------------------------------------------------------------- | --------------------------------------- |
| `/clock`                                                                             | `rosgraph_msgs/Clock`                            | Gazebo → all nodes (`use_sim_time: true`)                               | Physics rate                            |
| `/joint_states`                                                                      | `sensor_msgs/JointState`                         | `joint_state_broadcaster` → RSP, MoveIt, skills                         | 200 Hz, R                               |
| `/imu/data`                                                                          | `sensor_msgs/Imu`                                | `imu_sensor_broadcaster` → state estimation, policy                     | 200–500 Hz, BE                         |
| `/head_camera/color/image_raw`, `/head_camera/depth/image_raw`, `…/camera_info` | `sensor_msgs/Image`, `CameraInfo`              | bridge → perception, Foxglove                                             | 15–30 Hz, BE                           |
| `/lidar/points`                                                                      | `sensor_msgs/PointCloud2`                        | bridge → `hl_navigation` LiDAR filter → costmaps and collision monitor                                         | 10 Hz, BE                               |
| `/hl/sim/ground_truth/poses`, `/hl/sim/scenario` | `tf2_msgs/TFMessage`, `std_msgs/String` (YAML) | Gazebo bridge → object source; scenario → mission manager, manipulation (**sim only**) | 50 Hz; once, R, TL |
| `/hl/stations` | `vision_msgs/Detection3DArray` (in `map`) | `hl_navigation` station fit → locomotion skills, BT (AMCL only) | up to 10 Hz, R |
| `/hl/objects`                                                                        | `vision_msgs/Detection3DArray` (in `map`)      | `hl_object_pose_source` → skills, BT, Foxglove                          | 5–15 Hz, R                             |
| `/odom` | `nav_msgs/Odometry` | `hl_state_estimation` → Nav2, locomotion skills, safety supervisor | 100 Hz |
| `/tf`, `/tf_static`                                                                | `tf2_msgs/TFMessage`                             | see §7.2                                                                  | —                                      |
| `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | BT → Nav2 | action |
| `/cmd_vel_nav`, `/hl/cmd_vel_skill`, `/cmd_vel_teleop`                           | `geometry_msgs/TwistStamped`*                    | Nav2 (after collision monitor), approach skill, teleop → `cmd_vel` gate | 20–50 Hz                               |
| `/cmd_vel` | `geometry_msgs/TwistStamped`* | `cmd_vel` gate, the only publisher → locomotion controller | 20–100 Hz, with a 0.5 s timeout → braking to zero |
| `/hl/cmd_vel_source`, `/speed_limit` | `std_msgs/String`, `nav2_msgs/SpeedLimit` | `cmd_vel` gate → operator; Nav2 | on change, R, TL; 1 Hz |
| `/hl/approach_object`, `/hl/retreat`                                               | `hl_msgs/action/ApproachObject`, `Retreat`     | BT → `hl_locomotion_skills`                                             | action                                  |
| `/hl/manipulation/pick`, `/hl/manipulation/place`, `/hl/manipulation/set_posture` | `hl_msgs/action/Pick`, `Place`, `SetPosture` | BT → `hl_manipulation` | action |
| `/hl/manipulation/arms` | `std_msgs/String`: `home`, `holding` or `reaching` | `hl_manipulation` → LiDAR filter and footprint, `cmd_vel` gate | on change, R, TL |
| `/move_action`                                                                       | `moveit_msgs/action/MoveGroup`                   | `hl_manipulation` → `move_group`                                      | action                                  |
| `/hl/grasp_assist/attach`, `/detach`                                               | `std_msgs/Empty` (bridged to Gazebo)             | `hl_manipulation` → DetachableJoint                                     | event                                   |
| `/hl/mission/execute` | `hl_msgs/action/ExecuteMission` | operator or experiment runner → mission manager | action |
| `/hl/mission/pause`, `/hl/mission/resume`                                          | `std_srvs/Trigger`                               | operator → mission manager                                                | service                                 |
| `/hl/mission/status` | `hl_msgs/MissionStatus` (state, current step, progress) | mission manager → Foxglove, KPI logger | every BT tick, R |
| `/hl/events`                                                                         | `hl_msgs/MissionEvent`                           | mission manager, safety supervisor → KPI logger                           | on event, R, TL (last 50)               |
| `/hl/safety/estop` | `std_msgs/Bool` (lock) | safety supervisor → locomotion controller, `cmd_vel` gate, skills, mission manager | on change, R, TL |
| `/hl/safety/set_estop`, `/hl/safety/reset` | `hl_msgs/srv/SetEStop` | operator (Foxglove) → safety supervisor | service |
| `/hl/perception/alive`, `/hl/navigation/points` | `std_msgs/Header`, `sensor_msgs/PointCloud2` | detector, LiDAR filter → safety supervisor (heartbeats) | every image, BE; 10 Hz, BE |
| `/diagnostics`                                                                       | `diagnostic_msgs/DiagnosticArray`                | all nodes → `diagnostic_aggregator` → Foxglove                         | 1 Hz                                    |

\*Nav2 on Jazzy publishes a plain `Twist` unless `enable_stamped_cmd_vel` is set. Every component in the chain sets it.

### 7.2 TF tree and ownership

```mermaid
flowchart TD
  map -->|"hl_state_estimation (identity) or AMCL in hl_navigation"| odom
  odom -->|"hl_state_estimation"| base_footprint
  base_footprint -->|"hl_state_estimation"| pelvis
  pelvis -->|"robot_state_publisher"| torso_link
  pelvis --> imu_in_pelvis
  torso_link --> head_link
  torso_link --> d435_link
  torso_link --> mid360_link
  d435_link --> camera_color_optical_frame
  torso_link --> left_rubber_hand
  torso_link --> right_rubber_hand
  map -->|"static, from world config"| truck_cargo
  map -->|"static, from world config"| pick_station
```

- **`map → odom`.** By default `hl_state_estimation` publishes it as identity. With `localization:=amcl` (P3), AMCL in the Nav2 process owns it and matches a planar LiDAR scan against the hall map. The trial monitor benchmarks the result against ground truth.
- **`odom → base_footprint → pelvis`.** Published only by `hl_state_estimation`. The source depends on the mode:
  - Pinned: static transforms. Planar base: odometry from the virtual joints at 100 Hz, with `map → odom` as identity.
  - Walking: `robot_localization` fuses IMU yaw and yaw rate with stance-foot leg velocity;
    IMU acceleration stays out, because its bias drove the velocity estimate. The pelvis attitude TF uses IMU roll and pitch plus EKF yaw. Gazebo
    publishes a separate ground-truth odometry topic for drift and fall-height measurement; that
    stream does not feed the EKF or TF. Gate 3 used the EKF, with AMCL publishing `map → odom` from the LiDAR; `state_estimator:=ground_truth`
    remains a diagnostic.
    The stance detector uses ankle height and vertical speed, since the model has no
    foot-force sensor. Acceptance does not rest on the EKF: ground truth checks every arrival, and AMCL bounds the drift ([P3 navigation report](performance/p3_navigation.md)).
- **Object poses** are *not* TF frames. They travel on `/hl/objects` in `map`, so they do not move when the robot does.
- **Arm chains.** In the URDF, both hands hang off `torso_link` through the 7-joint arm chains. The diagram abbreviates those chains.

### 7.3 Timing budget

| Loop                                    | Rate                | Notes                                                                               |
| --------------------------------------- | ------------------- | ----------------------------------------------------------------------------------- |
| Gazebo physics (DART)                   | 1000 Hz (1 ms step) | Real-time factor ≥ 0.8 is the target (Gate 0)                                     |
| `controller_manager`                  | 500–1000 Hz        | PD law in the HAL at the physics rate (§6.3)                                       |
| Locomotion policy                       | 50 Hz               | Decimation of the controller rate. Inference about 0.3 ms on CPU (grove-g1 figure). |
| Arm JTC interpolation                   | Controller rate     | —                                                                                  |
| IMU / joint states                      | 200–500 / 200 Hz   | —                                                                                  |
| RGB-D camera / LiDAR                    | 15–30 / 10 Hz      | Rates can be lowered to protect the real-time factor                                |
| Perception output                       | 5–15 Hz            | —                                                                                  |
| Nav2 controller (MPPI, omnidirectional) | 20 Hz               | Conservative velocity and acceleration limits                                       |
| Safety supervisor                       | 50–100 Hz          | Separate executor and process                                                       |
| BT tick                                 | 10–20 Hz           | —                                                                                  |
| Diagnostics / mission status            | 1 / 2 Hz            | —                                                                                  |

---

## 8. Safety architecture

| Tier                    | Where                               | Reaction time     | Mechanisms                                                                                                                                                                                                                                                                                                                                                                                                                                                                  |
| ----------------------- | ----------------------------------- | ----------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| **T1 Controller** | `ros2_control` (L1/L2)            | One control cycle | Torque clamps in the HAL; joint-rate clamps; `/cmd_vel` timeout → zero velocity; joint ownership, so no joint is double-commanded. The walking policy ramps in over 2 s, holds the captured pose on invalid input and zeroes its command on an E-stop. *Planned for P4:* a chained safety controller that detects a fall and switches STRICT to the freeze controllers. Until then, the Gate 3 test monitor latches the E-stop on a fall and the runner ends the trial.                                                                                                                                                                                                                                  |
| **T2 Supervisor** | `hl_safety` node, its own process | ≤ 20 ms          | Operator E-stop (a Foxglove service call to `/hl/safety/set_estop`) → latched `/hl/safety/estop` lock, an arm freeze (one STRICT switch to the freeze controllers, retried until confirmed) and a braking base: the locomotion controller reads the lock itself and stops within one braking distance. The `cmd_vel` gate closes as well. Heartbeat watchdogs on `controller_manager`, odometry and the mission manager latch the stop; those on the camera and the LiDAR report. The velocity gate in `hl_navigation` limits the robot to 0.3 m/s while it carries a box. Nav2 `collision_monitor` slowdown and stop polygons. Publishes its events and diagnostics. |
| **T3 Mission**    | BT and mission manager              | One BT tick       | The mission manager reads the stop lock before every tick and pauses the mission. Per-skill timeouts. Bounded retries. A **safe abort** subtree: bring a held box back to the table, lower the arms, report.                                                                                                                                                                                                                         |

**Rules**

- T2 never depends on T3. Resetting the stop lock is an explicit operator action, `/hl/safety/reset`.
- A stop pauses the mission. The reset only permits motion; the robot moves again only after a separate resume, `/hl/mission/resume`. The mission manager refuses a resume and new missions until the reset.
- While walking, a fall ends the trial and the simulation is reset. Today the Gate 3 test monitor detects the fall, not `hl_safety`.
- Four losses latch the stop after 1.5 s: joint states, a safe controller set, odometry, and the mission manager during a mission. Nobody else would react to them.
- Two losses are only reported, as `PERCEPTION_LOST`: the camera detector and the LiDAR cloud. Their users already react: the mission step fails, and the collision monitor holds the robot. The approach and the retreat count a lost cloud as an obstacle and stop.
- The approach and the retreat bypass the collision monitor, because they work 0.30 m from the furniture. They check the LiDAR cloud themselves: any point in a zone around the robot that the map does not explain stops the robot (`hl_locomotion_skills/clearance.py`).
- `test_estop_during_pick.py`, `test_planar_base.py` and the fault campaign verify the stops in the simulator; the [hazard log](safety/hazard_log.md) records the evidence.
- On an E-stop the planar base brakes at 1.5 m/s² and then ignores `/cmd_vel`. The supervisor refuses a reset while the base still moves faster than 0.01 m/s.
- Safety events go to `/hl/events` and are counted in the KPIs (safety stops per trial).
- The tier design follows established principles (protective stop, speed and separation limits) and is written down so it can later be mapped to ISO 25785-1 (see [literature_review.md §2](literature_review.md#2-industrial-context)).

---

## 9. Mission orchestration

### 9.1 Mission flow

```mermaid
sequenceDiagram
  autonumber
  participant OP as Operator or experiment runner
  participant MM as Mission manager
  participant BT as BT executor
  participant PER as Perception
  participant NAV as Nav2
  participant LSK as Locomotion skills
  participant MAN as Manipulation server
  participant SUP as Safety supervisor
  OP->>MM: ExecuteMission(box_id, truck_slot)
  MM->>SUP: preflight check
  SUP-->>MM: ok, no stop lock, controllers active
  MM->>BT: start tree DeliverBox
  BT->>NAV: NavigateToPose(pick_station_view)
  NAV-->>BT: succeeded
  BT->>PER: wait for box in /hl/objects
  PER-->>BT: Detection3D box pose in map
  BT->>LSK: ApproachObject(box, standoff 0.30 m)
  LSK-->>BT: succeeded, parking errors
  BT->>PER: box pose from the parked robot
  BT->>MAN: Pick(box, both arms)
  MAN-->>BT: succeeded, grasp mode physics or assisted
  BT->>LSK: Retreat(station_distance), box held above the deck
  BT->>NAV: NavigateToPose(truck_station_front)
  NAV-->>BT: succeeded
  BT->>LSK: ApproachObject(truck_slot, standoff 0.33 m)
  BT->>MAN: Place(truck_slot)
  MAN-->>BT: succeeded, box released
  BT->>LSK: Retreat(checking_distance)
  BT->>PER: IsPlaced: box within 5 cm of its slot
  BT->>MAN: SetPosture(home)
  BT->>LSK: Retreat(on to station_distance)
  BT->>NAV: NavigateToPose(start)
  BT-->>MM: success
  MM-->>OP: result and KPI record via /hl/events
```

### 9.2 Behaviour tree (shortened, BT.CPP v4)

```xml
<root BTCPP_format="4" main_tree_to_execute="DeliverBox">
  <BehaviorTree ID="DeliverBox">
    <Sequence>
      <SubTree ID="AcquireBox"/>
      <SubTree ID="DeliverToTruck"/>
      <SubTree ID="ReturnToStart"/>
    </Sequence>
  </BehaviorTree>

  <BehaviorTree ID="AcquireBox">
    <Sequence>
      <Recover name="go_to_table" retries="2">          <!-- child 2 prepares each retry -->
        <NavigateToPose name="walk_to_table"/>
        <SubTree ID="LookAgain"/>
      </Recover>
      <Recover name="find_box" retries="2">
        <DetectObject name="detect_object"/>
        <NavigateToPose name="change_viewpoint"/>
      </Recover>
      <Recover name="take_box" retries="2">
        <Sequence>
          <Fallback>                                    <!-- a held box is not approached again -->
            <HasBox name="check_grip"/>
            <Sequence>
              <ApproachObject name="approach_box" standoff="0.30" offsets="0.0;0.02;-0.01"/>
              <DetectObject name="detect_parked"/>
            </Sequence>
          </Fallback>
          <Pick name="pick"/>                           <!-- verifies is_holding -->
          <ReactiveSequence>                            <!-- watches the box on every tick -->
            <IsHolding name="check_hold"/>
            <Retreat name="leave_table"/>
          </ReactiveSequence>
        </Sequence>
        <Fallback>
          <HasBox name="keep_grip"/>
          <Sequence>
            <Retreat name="step_back_from_box"/>
            <DetectObject name="detect_again"/>
          </Sequence>
        </Fallback>
      </Recover>
    </Sequence>
  </BehaviorTree>

  <BehaviorTree ID="DeliverToTruck">
    <Sequence>
      <ReactiveSequence>                                <!-- watches the box on every tick -->
        <IsHolding name="watch_box"/>
        <Recover name="go_to_truck" retries="2">
          <NavigateToPose name="walk_to_truck"/>
          <SubTree ID="LookAgain"/>
        </Recover>
      </ReactiveSequence>
      <Recover name="put_box" retries="2">
        <Sequence>
          <ReactiveSequence>
            <IsHolding name="watch_approach"/>
            <ApproachObject name="approach_slot" standoff="0.33" offsets="0.0;0.02;-0.01"/>
          </ReactiveSequence>
          <LocateSlot name="locate_slot"/>
          <Place name="place"/>
        </Sequence>
        <Retreat name="step_back_from_slot"/>
      </Recover>
      <Retreat name="leave_truck"/>
      <SetPosture name="lower_arms"/>                    <!-- also turns the waist straight -->
      <LocateSlot name="relocate_slot"/>
      <IsPlaced name="check_delivery"/>
    </Sequence>
  </BehaviorTree>

  <BehaviorTree ID="SafeAbort">                         <!-- after a failed mission -->
    <IfThenElse>
      <IsHolding name="check_hands"/>
      <Sequence name="SafeSetDown">
        <NavigateToPose name="walk_back_to_table"/>
        <ApproachObject name="approach_table"/>
        <Place name="set_down"/>
        <Retreat name="leave_set_down"/>
        <SetPosture name="lower_arms_after_set_down"/>
      </Sequence>
      <SetPosture name="lower_arms_after_failure"/>
    </IfThenElse>
  </BehaviorTree>
</root>
```

`trees/deliver_box.xml` holds the complete tree with every port and limit. Its node names are the steps in `/hl/mission/status` and in the KPI table, and Groot2 shows the running tree.

- **`Recover`** is our own control node. It runs its first child again after a failure, up to `retries` times, and reports the first child's reason when it gives up. Each retry publishes a `RECOVERY` event.
- **`LookAgain`** waits 5 s, then turns the robot by 100° on the spot. The held box hides the floor in front of the robot, so only a turn shows whether an obstacle has left.
- **The safety check is not a tree node.** The mission manager reads the stop lock before every tick, cancels the running skill and pauses the mission. A skill that fails because of the stop does not use up an attempt.

### 9.3 Mission state machine (owned by the mission manager)

```mermaid
stateDiagram-v2
  [*] --> IDLE
  IDLE --> RUNNING: ExecuteMission goal, no stop lock
  RUNNING --> RECOVERING: a step failed, attempts left
  RECOVERING --> RUNNING: the step works again
  RUNNING --> PAUSED: operator pause or E-stop
  PAUSED --> RUNNING: operator resume, no stop lock
  RUNNING --> SUCCEEDED: box delivered, robot back
  RUNNING --> RECOVERING: no attempts left, safe abort
  RECOVERING --> FAILED: robot and box are in a safe place
  RUNNING --> CANCELED: cancel
  PAUSED --> CANCELED: cancel
  SUCCEEDED --> [*]
  FAILED --> [*]
  CANCELED --> [*]
```

A pause, a cancel and an E-stop also work while the mission recovers. A pause cancels the running skill; the resume starts the same step again. After an E-stop, the operator must first reset the stop lock. A new mission starts only without a stop lock.

A failed mission names its cause in `failure_code`, so campaigns can count causes without reading texts. `ExecuteMission.action` lists the codes.

### 9.4 Recovery matrix

Every recovery is bounded. When its attempts end, the mission first goes into a safe state: a held box returns to its place on the table, and empty arms go home. Only then does the mission end.

| Failure | Detected by | Recovery | When it gives up |
| --- | --- | --- | --- |
| Box not detected | no detection within 15 s | Second viewpoint 0.25 m aside (≤ 2 retries) | `NO_OBJECT` |
| Way blocked | Nav2 result code | Nav2 forgets far obstacles and plans again (≤ 3); then the robot turns, waits 5 s and starts over (≤ 2) | `NAV` |
| Approach failed | action result or timeout | Step back 0.2 m, then approach with another distance (≤ 2) | `APPROACH` |
| Obstacle in the last metre | LiDAR points in the zone around the robot, not on the furniture of the map | The skill stops the robot and waits 3 s; if the zone stays occupied, it fails, the mission retries the step (≤ 2) and then ends safely with the robot standing still | `APPROACH` |
| No IK or no plan | planner, before the arms move | Step back and approach with another distance (≤ 2) | `PLAN` |
| Grasp failed | `is_holding` after a 20 mm lift | Put the box down, step back, detect and pick again (≤ 2); a box that stays in the hands is only picked again | `GRASP` |
| Box dropped at the table | `IsHolding` on every tick of the retreat | Step back, detect and pick again (≤ 2); a box on the floor is not picked up | `DROP` |
| Box dropped on the way | `IsHolding` on every tick of the walk and the approach | None: the robot stops at once | `DROP` |
| Place failed | `is_placed`, or no plan | Raise the box, step back and approach with another distance (≤ 2) | `PLACE` or `PLAN` |
| Box beside its slot | `IsPlaced`, 5 cm | None | `MISPLACED` |
| Camera lost | detector heartbeat, 1.5 s | The supervisor reports it; the next detection follows the first row | `NO_OBJECT` |
| LiDAR lost | cloud heartbeat, 1.5 s | The collision monitor holds the robot until the cloud returns | `NAV` |
| Odometry lost | heartbeat, 1.5 s | Stop lock: the base brakes, the arms freeze and the mission pauses; it continues after a reset and a resume | Only when the operator cancels |
| Operator E-stop | `/hl/safety/set_estop` | As above | Only when the operator cancels |

`IsHolding` reads what the manipulation skill last reported. In a physics grasp, the skill reports the box lost when the palms close 10 mm below their gap at the grasp for 0.3 s. It reads that gap from the joint angles; the [Gate 4](gates/G4_report.md) run had no such check ([hazard H27](safety/hazard_log.md)).
| Mission manager lost | heartbeat, 1.5 s | Stop lock: the base brakes and the arms freeze | The mission is lost; the operator restarts the stack |
| Fall (walking) | pelvis height or tilt, in the test monitor `p3_monitor.py` | E-stop lock; the runner ends the trial and resets the simulation. A T1 freeze is planned for P4 | The trial ends |

`hl_gazebo/faults.py` injects these faults at seeded moments, and the fault campaign checks each end ([results](performance/p2_recovery.md)).

---

## 10. Observability, data and experiments

**Live monitoring (`hl_monitoring`).** `foxglove_bridge` (WebSocket) serves four versioned Foxglove layouts:

| Layout                | Audience               | Contents                                                                                                                                                              |
| --------------------- | ---------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| **Engineering** | Developers             | 3D view (robot model, TF, point cloud, costmaps, planned paths, MoveIt trajectories, `/hl/objects`), camera views, joint plots, controller states, `/diagnostics` |
| **Mission**     | Test operators         | Mission state, current BT node and phase, events log, safety state, E-stop and pause buttons (service calls)                                                          |
| **Stakeholder** | Project leads, industry partners | Camera and 3D view, a mission progress bar, live KPI table, locomotion and grasp mode badges                                                                          |
| **Walking**    | Project leads, industry partners | Replay of a walking mission: 3D view with LiDAR cloud, costmap and AMCL pose, head camera, IMU rotation rates, commanded and measured velocity, mission steps         |

**Recording.**

- Each trial is recorded to one MCAP bag (`rosbag2_storage_mcap`).
- The bag metadata holds the scenario seed, git SHA, locomotion mode, grasp mode and object source.
- Image topics are recorded at a reduced rate, or compressed.

**KPI pipeline.**

- `hl_kpi_logger` subscribes to `/hl/events`, which carries phase start and end, retries, grasp mode, safety events and the outcome.
- It writes one row per trial (CSV or Parquet) and an aggregate report with confidence intervals.
- Skill and mission deadlines run in simulation time, so the load on the host does not decide an outcome. Each row records the mission time in both clocks and the real-time factor.
- In simulation, perception pose error and localisation drift are measured against ground truth.
- The KPI definitions are in [roadmap.md §5](roadmap.md#5-kpi-definitions).

**Experiment runner (`hl_experiments`).** For N seeds it does the following, then aggregates the results:

1. Start headless Gazebo: `gz sim -s -r`, with headless rendering for the camera.
2. Spawn the scenario.
3. Wait for the stack to be ready.
4. Call `/hl/mission/execute`.
5. Record the trial.
6. Tear everything down.

The runner can execute locally or in containers, which is the path to cloud batch simulation in P5.

---

## 11. ROS 2 package layout

```
humanoid-logistics/
├── docs/
├── docker/                    # Dockerfile (Ubuntu 24.04, Jazzy, Harmonic), compose, devcontainer
└── src/
    ├── hl_bringup/            # top-level launch: locomotion_mode, grasp_mode, object_source, world, headless
    ├── hl_description/        # G1 29-DoF xacro (from unitree_ros), sensors, ros2_control tags, pinned/planar/floating variants
    ├── hl_gazebo/             # seeded worlds (P1 cell, P2 warehouse, P3 hall), scenario randomiser, fault injector, box models, grasp assist
    ├── hl_gz_plugins/         # hl_gz_lowcmd_system (PD HAL)
    ├── hl_common/             # start, stop and bounded teardown of the Python nodes
    ├── hl_control/            # controller configs; planar base, policy and freeze controllers; pinned policy download
    ├── hl_state_estimation/   # odom / TF: ground truth, virtual-joint odometry, leg odometry and EKF
    ├── hl_perception/         # ground-truth and ArUco+depth sources
    ├── hl_navigation/         # Nav2 (MPPI, omnidirectional), AMCL, floor map, LiDAR filter, collision monitor, cmd_vel gate
    ├── hl_moveit_config/      # SRDF, named postures, OMPL and Pilz planners
    ├── hl_manipulation/       # Pick / Place / SetPosture actions and holding/placement checks
    ├── hl_locomotion_skills/  # ApproachObject and Retreat, next to the furniture
    ├── hl_orchestration/      # mission manager, stationary and delivery trees, recovery, pause and resume
    ├── hl_safety/             # E-stop lock, reset rules and heartbeat watchdogs
    ├── hl_monitoring/         # Foxglove layouts, MCAP profiles and KPI logger
    ├── hl_experiments/        # seeded campaign runners and reporters for P1–P3, walking monitor
    └── hl_msgs/               # mission and skill actions, status and events, E-stop and object-check services
```

**Testing conventions**

- Unit tests in each package (gtest / pytest).
- `launch_testing` integration tests for the skills, against the pinned cell world.
- Simulation tests carry a `simulator` label and run headless, one package at a time.
- CI builds everything and runs the tests that need no simulator on every PR.

---

## 12. Evolution path

**To the real robot** (not MVP; readiness checklist in P5):

- Replace `hl_gz_lowcmd_system` with a `ros2_control` hardware interface that writes `rt/lowcmd` and reads `rt/lowstate` (`unitree_sdk2` / `unitree_ros2`).
- Replace the ground-truth sources with `livox_ros_driver2`, `realsense2_camera` and LiDAR odometry. On the real robot, `hl_object_pose_source` refuses `sim_ground_truth`.
- Validate the policy's ramp-in, a fall detector in the control loop and the T2 watchdogs on a gantry before the robot stands free.
- Everything above the HAL layer (L1) stays as it is.

**Enterprise extension** (P5):

- Remote Foxglove over WAN or 5G (authenticated bridge).
- `rmw_zenoh` for routing the ROS graph across sites.
- Network emulation (`tc netem` for latency, jitter and loss) to quantify the effect on monitoring and teleoperation.
- Containerised headless batch simulation in the cloud.
- A digital-twin feed of mission and warehouse state.

The layering above keeps all of these as additions, not rewrites.

---

## 13. Architecture decision records (ADR log)

| ID     | Decision                                                                                                                                                         | Rationale                                                                                                                                                                      | Status                 |
| ------ | ---------------------------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ | ---------------------- |
| ADR-1  | **ROS 2 Jazzy + Gazebo Harmonic**, Ubuntu 24.04, pinned in Docker                                                                                          | Supported binary pair (`ros-jazzy-gz-ros2-control`). Jazzy is supported to 2029. grove-g1, MoveIt 2 and Nav2 are proven on Jazzy. Re-evaluate Lyrical + Jetty after the MVP. | Accepted               |
| ADR-2  | **Gazebo is the only runtime simulator.** Policies are imported as ONNX.                                                                                   | Project requirement and user decision. Any training happens in an external tool and is not part of the demonstrator runtime.                                                   | Accepted               |
| ADR-3  | **G1 29-DoF (rev 1.0, rubber hands in the MVP), two-handed squeeze grasp, RL lower body plus MoveIt upper body, joint ownership through `ros2_control`** | Hand and payload limits; a decoupled design is established in the literature (2603.14308, grove-g1); modular.                                                                  | Accepted               |
| ADR-4  | **Custom Gazebo PD system plugin** that emulates `rt/lowcmd` (q, dq, kp, kd, τ)                                                                         | Imported policies and the real robot use motor PD. Makes controllers portable between simulation and robot.                                                                    | Accepted; verified in P0 ([Gate 0 report](gates/G0_report.md)) |
| ADR-5  | **Four locomotion modes behind `/cmd_vel`: pinned, planar base, walking, walking with payload.** The MVP runs on the planar base.                        | Dynamic walking in Gazebo is unproven. Keeps the end-to-end mission independent of the riskiest capability.                                                                    | Accepted               |
| ADR-6  | **Skills are actions; BT.CPP v4 orchestrates; the mission manager owns state**                                                                             | Cancellable, observable, and composable with recovery subtrees.                                                                                                                | Accepted               |
| ADR-7  | **foxglove_bridge + rosbag2 MCAP + diagnostics + `/hl/events`**                                                                                          | One toolchain for live and recorded data. MCAP keeps the custom message definitions.                                                                                           | Accepted               |
| ADR-8  | **Grasp modes *physics* and *assisted*, tagged in every KPI record**                                                                                   | Harmonic has no grasp plugin. Reporting both is honest and makes the gap visible.                                                                                              | Accepted               |
| ADR-9  | **Ground truth and real estimators on the same interfaces, tagged with their source**                                                                      | Skills are written once. Ground truth provides exact error metrics.                                                                                                            | Accepted               |
| ADR-10 | **The safety supervisor is independent of orchestration**                                                                                                  | Project constraint (safe stop). Failure isolation.                                                                                                                             | Accepted               |
| ADR-11 | **`controller_manager` at 500 Hz; the motor PD law at the 1 kHz physics rate inside the HAL** | `gz_ros2_control` 1.2.20 calls `write()` on every physics step but `read()` only at the controller rate, so the HAL reads the joint state itself in `write()`. 500 Hz divides every planned controller rate, and 1 kHz cost no real-time factor ([baseline](performance/p0_baseline.md)). | Accepted (P0) |
| ADR-12 | **Vendor the Unitree G1 description unmodified; derive every change with a deterministic generator** | Provenance and license compliance (BSD-3-Clause); upstream updates stay a diff; a test keeps the generated body in sync. | Accepted (P0) |
| ADR-13 | **Model rotor armature as extra link inertia (rotor disk)** | SDF 1.11 has no armature. Without it, kd·dt/M exceeds 0.3 on the wrists and the explicit PD loop goes unstable at 1 kHz; with it, the ratio stays below 0.1. | Accepted (P0); align with the policy's 0.02 kg·m² in WP3.3 |
| ADR-14 | **Start `gz sim` directly from the launch file, and bind gz-transport to loopback (`GZ_IP=127.0.0.1`)** | The `ros_gz_sim` shell wrapper orphans the Gazebo server on Ctrl-C. Multicast discovery fails behind a VPN and would expose the simulation to the network. | Accepted (P0) |
| ADR-15 | **Give the virtual yaw drive a rotor inertia of 1 kg·m²** | Within one 1 ms step the waist and the hips give way, so the drive pushes against the pelvis alone (0.11 kg·m²). Its damping then sits at 1.8 of the stability limit of 2, and the yaw rate alternates between steps. With the rotor every damped mode stays below 0.4. | Accepted (P2) |
| ADR-16 | **The approach and the retreat guard themselves with the LiDAR cloud, and the map explains away the furniture** | The collision monitor would stop the robot at the furniture that it must touch within 0.30 m. A fixed zone cannot tell the table from a pallet, and a zone that ignores the table would also ignore a pallet beside it. The skill compares each point with the occupied cells of `/map`. Points on the map are furniture, and four or more other points in the zone are an obstacle. The truck wheels belong to the map, because they reach 0.2 m beyond the deck. A lost cloud or a missing map stops the skill. | Accepted (P2) |
