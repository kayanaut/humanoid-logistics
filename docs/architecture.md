# System Architecture: How the Humanoid Logistics Simulation Works

**Status:** v0.1, 2026-12-07
**Companion documents:** [literature_review.md](literature_review.md) · [roadmap.md](roadmap.md) · [project_context.md](project_context.md)

This document reviews the project's initial concept diagram and then describes the target architecture in enough detail to build it. It covers layers, operating modes, interfaces, timing, safety, orchestration and data. The decision record is at the end (§13).

**Fixed decisions:**

- ROS 2 Jazzy with Gazebo Harmonic. **Gazebo is the only runtime simulator.**
- Unitree G1, 29-DoF.
- Foxglove for visualisation.
- The roadmap uses phases and gates, not calendar dates.

---

## 1. Reading guide

| If you want to know…                                          | Read     |
| -------------------------------------------------------------- | -------- |
| What is wrong or missing in the initial diagram                | §2      |
| The big picture                                                | §3–§4 |
| How we get a full mission working before dynamic walking works | §5      |
| What has to be built for the G1 in Gazebo                      | §6      |
| Exact topics, actions, frames and rates                        | §7      |
| Safe stop and recovery                                         | §8–§9 |
| How KPIs are measured                                          | §10     |
| Where code lives                                               | §11     |

---

## 2. Review of the initial architecture

The initial concept diagram is not part of this repository. It stacked five numbered layers under a logistics application: robot platform (1), simulation (2), monitoring (2), ROS 2 middleware (3), robot intelligence (4), and autonomy and task orchestration (5). It named reference repositories for each layer and listed the ROS 2 topics between subsystems.

### 2.1 What the initial diagram gets right

- **Clear layering.** Application, orchestration, intelligence, middleware, then simulation and platform. Each layer has named reference repositories.
- **The MVP is stationary manipulation.** Walking is treated as advanced. That matches both the project constraints and the literature (see [literature_review.md §4](literature_review.md#4-humanoid-locomotion-and-sim-to-sim-transfer)).
- **The tool choices are sound and current:** BehaviorTree.CPP, Nav2, MoveIt 2, OpenCV, Foxglove SDK.
- **The enterprise extension is labelled as non-MVP**, so it does not become a hidden dependency.
- **ROS 2 interfaces are listed explicitly** between the subsystems.

### 2.2 Gaps and required changes

| #   | Finding                                                                                                                                                                                                                                                                                                                    | Severity | Change in the target architecture                                                                                                                                                                                                    |
| --- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | -------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| A1  | **The reference repositories are not what the diagram implies.** `Robert2Robotics/warehouse-pick-place` returns 404. `maxwellrobotics/g1-ros2` and `Adyansh04/grove-g1` are the same project, and both run on unitree_mujoco, not Gazebo. `unitree_ros` is ROS 1. No G1 package exists for Jazzy + Harmonic. | High     | G1-in-Gazebo integration becomes an explicit work package (`hl_description`, `hl_gz_plugins`; see §6). grove-g1 stays as a *design* reference, not a drop-in.                                                                 |
| A2  | **There is no real-time control layer.** "Robot Intelligence" lumps together perception (10–30 Hz), planning, and joint control (50 Hz policy, 500–1000 Hz PD). Legs and arms share one floating base, and nothing decides which controller owns which joint.                                                      | High     | A new layer **L2, real-time control** (`ros2_control`). Each joint has exactly one owning controller at any instant. The arms and legs are coordinated through that ownership plus a chained safety controller (§4, §6.3). |
| A3  | **Safety is only "recovery and error handling" inside the Task Manager.** If the task manager hangs, nothing stops the robot.                                                                                                                                                                                        | High     | A **three-tier safety architecture**: controller, supervisor, mission. The supervisor does not depend on orchestration (§8).                                                                                                  |
| A4  | **Long-running skills are modelled as topics** (`/pick_place_action`, `/walking_goal`). Topics have no goal, feedback, result or cancel.                                                                                                                                                                         | Medium   | Skills become **ROS 2 actions**: `NavigateToPose`, `/hl/pick`, `/hl/place`, `/hl/approach_object`, and others (§7.1).                                                                                                 |
| A5  | **Nav2 is assumed to drive a humanoid directly.** Nav2 is designed for wheeled bases. It parks within about 0.5 m of a goal, while the arm's usable reach window is about 0.2 m wide (grove-g1 experience).                                                                                                          | Medium   | Nav2 produces `/cmd_vel`, which a velocity-tracking locomotion controller follows. A separate **`ApproachObject`** skill closes the last distance against the *measured* object (§9).                                   |
| A6  | **The box grasp does not fit the hardware.** The Dex3-1 and Inspire hands are made for small objects, and arm payload is about 2–3 kg per arm.                                                                                                                                                                      | Medium   | **Two-handed squeeze grasp** on a 29-DoF G1. The MVP uses the official `g1_29dof_rev_1_0` model with passive rubber hands, and the box weighs ≤ 2 kg (ADR-3).                                                               |
| A7  | **The diagram does not say how the robot gets into the truck.** Steps or ramps would make dynamic walking much harder.                                                                                                                                                                                               | Medium   | The world is modelled as a **dock-height warehouse with a dock leveler**: the floor is flat into the truck. Boxes go on a shelf or roll cage at 0.75–0.85 m (§6.1).                                                          |
| A8  | **Grasping in Gazebo Harmonic is not addressed.** There is no equivalent of Classic's grasp plugin.                                                                                                                                                                                                                  | Medium   | Two grasp modes, *physics* and *assisted* (DetachableJoint). Every KPI record says which was used (§5.2).                                                                                                                       |
| A9  | **Sensors and the TF tree are missing.** The diagram has no LiDAR, no camera model and no frame ownership.                                                                                                                                                                                                           | Medium   | Simulated D435i and MID-360, a TF tree with an owner for every transform, and ground truth exposed through the same interfaces as real estimators (§7.2).                                                                           |
| A10 | **Layer number "2" is used twice** (Simulation and Monitoring), and Robot Platform is "1" even though it sits beside Simulation.                                                                                                                                                                                     | Low      | Layers are renumbered L0–L5 plus cross-cutting concerns (§4).                                                                                                                                                                      |
| A11 | **There is no experiment harness.** KPIs are listed as a requirement, but nothing produces them repeatably.                                                                                                                                                                                                          | Medium   | A headless **experiment runner** with seeded scenario randomisation, per-trial MCAP recording and a KPI logger (§10).                                                                                                         |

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

```mermaid
flowchart TB
  subgraph L5["L5 Application"]
    APP["Mission API<br/>ExecuteMission action"]
  end
  subgraph L4["L4 Task orchestration"]
    MM["Mission manager<br/>state machine, events"]
    BT["BT executor<br/>BehaviorTree.CPP v4"]
  end
  subgraph L3["L3 Robot intelligence"]
    PER["Perception<br/>/hl/objects"]
    SE["State estimation<br/>/odom, TF"]
    NAV["Nav2<br/>NavigateToPose"]
    LSK["Locomotion skills<br/>ApproachObject, Retreat"]
    MAN["Manipulation server<br/>Pick, Place, SetPosture"]
    MG["MoveIt 2<br/>move_group"]
  end
  subgraph L2["L2 Real-time control: ros2_control"]
    GATE["cmd_vel gate<br/>priority mux and stop lock"]
    LOC["Locomotion controller<br/>planar base or RL policy"]
    SAF["Safety controller<br/>blend, clamp, divergence"]
    ARM["Arm controllers<br/>JTC or freeze"]
  end
  subgraph L1["L1 Platform and HAL"]
    HAL["hl_gz_lowcmd_system<br/>PD on q, dq, kp, kd, tau"]
    BR["ros_gz_bridge<br/>camera, LiDAR, clock, ground truth"]
  end
  subgraph L0["L0 Simulation: Gazebo Harmonic"]
    W["Warehouse world<br/>pick station, dock, truck, boxes"]
    G1["G1 29-DoF model<br/>D435i, MID-360, IMU"]
    GA["Grasp assist<br/>DetachableJoint"]
  end
  subgraph XC["Cross-cutting"]
    SUP["Safety supervisor"]
    OBS["Observability<br/>Foxglove, diagnostics, MCAP, KPI logger"]
    EXP["Experiment runner"]
  end

  APP --> MM --> BT
  BT --> NAV
  BT --> LSK
  BT --> MAN
  BT --> PER
  MAN --> MG --> ARM
  NAV --> GATE
  LSK --> GATE
  GATE --> LOC --> SAF --> HAL
  ARM --> HAL
  HAL <--> G1
  G1 --> BR
  BR --> PER
  BR --> SE
  SE --> NAV
  SE --> LSK
  PER --> LSK
  PER --> MAN
  MAN -.-> GA
  SUP -.->|stop lock| GATE
  SUP -.->|freeze request| SAF
  EXP -.->|seeded trials| APP
```

| Layer                           | Responsibility                                                                     | Main components                                                                                                                                                                   | Rates                                         |
| ------------------------------- | ---------------------------------------------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | --------------------------------------------- |
| **L0 Simulation**         | Physics, world, sensors                                                            | Gazebo Harmonic (DART), world SDF, G1 model, DetachableJoint, scenario randomiser                                                                                                 | Physics at 1 kHz                              |
| **L1 Platform / HAL**     | Turns joint commands into torques; exposes sensors as ROS 2                        | `hl_gz_lowcmd_system` (a custom `gz_ros2_control` system), `ros_gz_bridge`, `robot_state_publisher`                                                                       | 500–1000 Hz control, sensors at native rates |
| **L2 Real-time control**  | Balance or base motion, arm trajectories, joint ownership, controller-level safety | `controller_manager`, `hl_planar_base_controller` / `hl_policy_controller`, `hl_safety_controller`, `hl_freeze_controller`, `JointTrajectoryController`, broadcasters | 50 Hz policy inside a 500–1000 Hz loop       |
| **L3 Robot intelligence** | Perceive, localise, plan motion and paths, run skills                              | Perception and `hl_object_pose_source`, state estimation, Nav2, MoveIt 2, `hl_manipulation`, `hl_locomotion_skills`                                                         | 5–30 Hz                                      |
| **L4 Orchestration**      | Sequence skills into a mission, handle failures, report status                     | `hl_mission_manager`, BT executor (BT.CPP v4, BehaviorTree.ROS2), Groot2                                                                                                        | BT ticks at 10–20 Hz                         |
| **L5 Application**        | Mission requests from an operator or a test                                        | `/hl/execute_mission` action, Foxglove panels                                                                                                                                   | On demand                                     |
| **Cross-cutting**         | Safety supervisor, observability, experiments                                      | `hl_safety`, `hl_monitoring`, `hl_experiments`                                                                                                                              | 1–100 Hz                                     |
| **Future (P5)**           | Enterprise extension                                                               | Remote Foxglove, `rmw_zenoh`, cloud batch simulation, digital-twin feed                                                                                                         | —                                            |

---

## 5. Operating modes: how the mission runs before walking works

### 5.1 Locomotion modes

Every mode takes the same `/cmd_vel` input and publishes the same `/odom` and TF. Nav2, the skills and the behaviour tree **do not change** between modes. Only the controller set and the robot-description variant change, and both are selected by a launch argument: `locomotion_mode:=pinned|planar|dynamic`.

| Mode                               | Description variant                                                                                                                    | Controller on the legs                                                                                                                                                                                               | What it shows                                                        | Used in  |
| ---------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | -------------------------------------------------------------------- | -------- |
| **L0 Pinned**                | Pelvis welded to the world                                                                                                             | `hl_freeze_controller` holds a standing pose                                                                                                                                                                       | Stationary manipulation and perception                               | P1       |
| **L1 Kinematic planar base** | Three virtual joints (x, y, yaw) between the world and the pelvis at standing height. Legs are frozen and the feet are not in contact. | `hl_planar_base_controller` turns `/cmd_vel` into virtual-joint velocities, clamped to a walking-like envelope (for example \|vx\| ≤ 0.5 m/s, \|vy\| ≤ 0.2 m/s, \|wz\| ≤ 0.6 rad/s, with acceleration limits) | The **end-to-end mission**: navigation, approach, carry, place | P2 (MVP) |
| **L2 Dynamic walking**       | Floating base. The pelvis is welded only during the start-up ramp.                                                                     | `hl_policy_controller` (ONNX velocity policy at 50 Hz) chained into `hl_safety_controller`                                                                                                                       | The same mission, now with real balance                              | P3       |
| **L3 Walking with payload**  | Same as L2                                                                                                                             | A payload-aware policy, or L2 plus upper-body compensation                                                                                                                                                           | Carrying the box while walking                                       | P4       |

> **Honesty rule:** the active locomotion mode is shown in Foxglove and stored in every KPI record. An L1 run is reported as "kinematic locomotion", never as walking.

### 5.2 Grasp modes

- **physics**: the box is held only by the palms' contact forces, from the two-handed squeeze.
- **assisted**: once both palms are in contact and the squeeze offset has been reached, the manipulation server publishes `/hl/grasp_assist/attach`. A DetachableJoint then fixes the box to one palm. On place, it publishes `/hl/grasp_assist/detach`.
- Both modes run the same MoveIt plans. KPIs report the grasp success rate *per mode*. The gap between the two modes is a direct measure of contact-simulation fidelity.

### 5.3 Perception sources

`hl_object_pose_source` publishes `/hl/objects` (`vision_msgs/Detection3DArray`, poses in `odom`) from one configured source:

| `object_source`    | Input                                                                            | Use                                                          |
| -------------------- | -------------------------------------------------------------------------------- | ------------------------------------------------------------ |
| `sim_ground_truth` | Gazebo PosePublisher via the bridge                                              | P1 bring-up; the baseline for pose-error KPIs                |
| `fiducial`         | ArUco or AprilTag on the box faces (RGB) plus depth                              | P1 and P2. Robust, and comparable to labels on real parcels. |
| `learned`          | A 2D detector or segmenter on RGB, then a cuboid fitted to the depth point cloud | P2 and later, trained on synthetic Gazebo renders            |

---

## 6. Platform, simulation and HAL: what must be built

### 6.1 World (`hl_gazebo`)

- **Dock-height warehouse**, about 20 × 15 m. The floor is level with the truck bed, so there are no steps. It contains:
  - a **pick station**: a table or roller conveyor at 0.75–0.85 m with boxes on it;
  - a **dock door with a dock leveler**;
  - a **box truck** reversed onto the dock, doors open;
  - a **placement zone** inside the truck: a shelf or roll cage at 0.75–0.85 m. Placing on the floor is a stretch goal.
- **Boxes:** 0.30 × 0.20 × 0.20 m, 0.5–2.0 kg, friction μ ≈ 0.5, fiducial markers on the faces.
- **Scenario randomiser** (`hl_gz_plugins` or a spawn script). Using a seed, it varies:
  - box pose (±0.10 m, ±20° yaw), mass and friction;
  - which slot in the truck to use;
  - the robot's start pose;
  - lighting.
- **P1 cell world:** the robot is pinned between a pick table and a mock-up of the truck shelf. Both are inside its reach.

### 6.2 Robot description (`hl_description`)

- **Source:** the official `unitree_ros/robots/g1_description` (BSD-3). The MVP uses `g1_29dof_rev_1_0.urdf`: 29 actuated joints and passive `*_rubber_hand` links. The Dex3-1 variant `g1_29dof_with_hand_rev_1_0.urdf` (43 joints) is optional later.
- **xacro wrapper** with:
  - the `ros2_control` tags;
  - Gazebo sensors: an `rgbd_camera` on `d435_link`, a `gpu_lidar` on `mid360_link`, and an `imu` on `imu_in_pelvis`;
  - simplified collision geometry (boxes for the feet and palm pads);
  - three variants for the locomotion modes: `pinned`, `planar`, `floating`.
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
| `legs_freeze_controller`                                     | 12 legs + waist roll/pitch | L0 and L1 always; in L2 and L3, as the emergency fallback                                                          |
| `hl_planar_base_controller`                                  | virtual x, y, yaw          | L1                                                                                                                 |
| `hl_policy_controller` → `hl_safety_controller` (chained) | 12 legs + waist roll/pitch | L2 and L3                                                                                                          |
| `waist_yaw_freeze_controller`                                | waist yaw                  | always (P1 may hand it to MoveIt, which can rotate the torso within the joint's ±2.618 rad range to reach around) |
| `arms_freeze_controller`                                     | 14 arm joints              | until the arms are acquired                                                                                        |
| `arms_trajectory_controller` (JTC)                           | the same 14 joints         | while a manipulation skill holds the arms                                                                          |
| `joint_state_broadcaster`, `imu_sensor_broadcaster`        | —                         | always                                                                                                             |

- **Arms.** The arm freeze controller and the arm trajectory controller claim identical joint sets. They are swapped in **one** `switch_controller` call, so the arms are never left unclaimed.
- **Safety controller.** `hl_safety_controller` does three things:
  - it ramps the policy in from the held pose;
  - it clamps joint rates;
  - if it detects divergence (joint velocities above a threshold, or a fall), it performs a STRICT switch to `legs_freeze_controller`.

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
| `/lidar/points`                                                                      | `sensor_msgs/PointCloud2`                        | bridge → costmaps, MoveIt octomap                                         | 10 Hz, BE                               |
| `/hl/sim/ground_truth/objects`, `/hl/sim/ground_truth/odom`                        | `geometry_msgs/PoseArray`, `nav_msgs/Odometry` | bridge → object source, state estimation (**sim only**)             | 50 Hz                                   |
| `/hl/objects`                                                                        | `vision_msgs/Detection3DArray` (in `odom`)     | `hl_object_pose_source` → skills, BT, Foxglove                          | 5–15 Hz, R                             |
| `/odom`                                                                              | `nav_msgs/Odometry`                              | `hl_state_estimation` → Nav2, skills                                    | 50–100 Hz                              |
| `/tf`, `/tf_static`                                                                | `tf2_msgs/TFMessage`                             | see §7.2                                                                  | —                                      |
| `/navigate_to_pose`                                                                  | `nav2_msgs/action/NavigateToPose`                | BT → Nav2                                                                 | action                                  |
| `/cmd_vel_nav`, `/hl/cmd_vel_skill`, `/cmd_vel_teleop`                           | `geometry_msgs/TwistStamped`*                    | Nav2 (after collision monitor), approach skill, teleop → `cmd_vel` gate | 20–50 Hz                               |
| `/cmd_vel`                                                                           | `geometry_msgs/TwistStamped`*                    | `cmd_vel` gate → locomotion controller                                  | 20–50 Hz, with a 0.5 s timeout → zero |
| `/hl/approach_object`, `/hl/retreat`                                               | `hl_msgs/action/ApproachObject`, `Retreat`     | BT → `hl_locomotion_skills`                                             | action                                  |
| `/hl/pick`, `/hl/place`, `/hl/set_posture`                                       | `hl_msgs/action/Pick`, `Place`, `SetPosture` | BT → `hl_manipulation`                                                  | action                                  |
| `/move_action`                                                                       | `moveit_msgs/action/MoveGroup`                   | `hl_manipulation` → `move_group`                                      | action                                  |
| `/hl/grasp_assist/attach`, `/detach`                                               | `std_msgs/Empty` (bridged to Gazebo)             | `hl_manipulation` → DetachableJoint                                     | event                                   |
| `/hl/execute_mission`                                                                | `hl_msgs/action/ExecuteMission`                  | operator or experiment runner → mission manager                           | action                                  |
| `/hl/mission/pause`, `/hl/mission/resume`                                          | `std_srvs/Trigger`                               | operator → mission manager                                                | service                                 |
| `/hl/mission_status`                                                                 | `hl_msgs/MissionStatus`                          | mission manager → Foxglove                                                | 2 Hz + on change, R, TL                 |
| `/hl/events`                                                                         | `hl_msgs/MissionEvent`                           | mission manager, skills → KPI logger                                      | on event, R                             |
| `/hl/safety/stop`                                                                    | `std_msgs/Bool` (lock)                           | safety supervisor → `cmd_vel` gate, mission manager                     | on change, R, TL                        |
| `/hl/safety/trigger_stop`, `/hl/safety/reset`                                      | `std_srvs/Trigger`                               | operator (Foxglove) → safety supervisor                                   | service                                 |
| `/hl/safety/state`                                                                   | `hl_msgs/SafetyState`                            | safety supervisor → Foxglove, mission manager                             | 10 Hz                                   |
| `/diagnostics`                                                                       | `diagnostic_msgs/DiagnosticArray`                | all nodes → `diagnostic_aggregator` → Foxglove                         | 1 Hz                                    |

\*Nav2 on Jazzy publishes `TwistStamped` by default (`enable_stamped_cmd_vel`). Every component in the chain is configured to match.

**How the initial diagram's interfaces map to the new ones:**

| Initial diagram                                                      | Target                                                                                   |
| -------------------------------------------------------------------- | ---------------------------------------------------------------------------------------- |
| `/camera/image_raw`, `/camera/depth/image_raw`                   | `/head_camera/color/image_raw`, `/head_camera/depth/image_raw`, plus `camera_info` |
| `/detected_objects`, `/object_pose`                              | `/hl/objects` (one `Detection3DArray`, with pose and size)                           |
| `/pick_place_action`                                               | `/hl/pick`, `/hl/place`, `/hl/set_posture` actions                                 |
| `/walking_goal`, `/navigation_goal`                              | `/navigate_to_pose` action → `/cmd_vel`; `/hl/approach_object` action             |
| `/mission_status`, `/diagnostics`                                | `/hl/mission_status`, `/hl/events`, `/diagnostics`                                 |
| `/joint_states`, `/imu/data`, `/tf`, `/tf_static`, `/odom` | Unchanged, now with documented owners                                                    |

### 7.2 TF tree and ownership

```mermaid
flowchart TD
  map -->|"hl_state_estimation: ground truth or AMCL"| odom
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

- **`map → odom`.** In simulation this is identity, or comes from ground truth. In P2 it can come from AMCL on a `/scan` derived from `/lidar/points` (via `pointcloud_to_laserscan`), so localisation can be benchmarked against ground truth.
- **`odom → base_footprint → pelvis`.** Published only by `hl_state_estimation`. The source depends on the mode:
  - L0 and L1: ground truth, or the virtual-joint odometry;
  - L2 and later: an EKF over IMU and leg kinematics (`robot_localization`), reported against ground truth.
- **Object poses** are *not* TF frames. They travel on `/hl/objects` in `odom`, so they do not move when the robot does.
- **Arm chains.** In the URDF, both hands hang off `torso_link` through the 7-joint arm chains. The diagram abbreviates those chains.

### 7.3 Timing budget

| Loop                                    | Rate                | Notes                                                                               |
| --------------------------------------- | ------------------- | ----------------------------------------------------------------------------------- |
| Gazebo physics (DART)                   | 1000 Hz (1 ms step) | Real-time factor ≥ 0.8 is the target (gate G0)                                     |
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
| **T1 Controller** | `ros2_control` (L1/L2)            | One control cycle | Torque clamps in the HAL; joint-rate clamps; `/cmd_vel` timeout → zero velocity; divergence or fall detection in `hl_safety_controller` → STRICT switch to the freeze controllers; joint ownership, so no joint is double-commanded.                                                                                                                                                                                                                                  |
| **T2 Supervisor** | `hl_safety` node, its own process | ≤ 20 ms          | Operator E-stop (a Foxglove service call to `/hl/safety/trigger_stop`) → latched `/hl/safety/stop` lock on the `cmd_vel` gate, plus an arm freeze request. Heartbeat watchdogs on `controller_manager`, state estimation, mission manager and perception. Fall detection from pelvis height and tilt. Mode-dependent speed limits (reduced while carrying). Nav2 `collision_monitor` slowdown and stop polygons. Publishes `/hl/safety/state` and diagnostics. |
| **T3 Mission**    | BT and mission manager              | One BT tick       | `IsSafetyOk` condition at the root of a `ReactiveSequence`, so the tree halts on a stop lock. Per-skill timeouts. Bounded retries. A **safe abort** subtree: put the box down if it is held and the arms are free, retreat, stop, report.                                                                                                                                                                                                                         |

**Rules**

- T2 never depends on T3. Resetting the stop lock is an explicit operator action, `/hl/safety/reset`.
- After a T1 freeze, the mission becomes ABORTED. In L2 and later, a fall ends the trial and the simulation is reset.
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
  BT->>NAV: NavigateToPose(pick_station)
  NAV-->>BT: succeeded
  BT->>PER: wait for box in /hl/objects
  PER-->>BT: Detection3D box pose in odom
  BT->>LSK: ApproachObject(box, both arms)
  LSK-->>BT: succeeded, box inside reach window
  BT->>MAN: Pick(box, both arms)
  MAN-->>BT: succeeded, grasp mode physics or assisted
  BT->>MAN: SetPosture(carry)
  BT->>NAV: NavigateToPose(truck_slot_approach) with carry limits
  NAV-->>BT: succeeded
  BT->>LSK: ApproachObject(truck_slot)
  BT->>MAN: Place(truck_slot)
  MAN-->>BT: succeeded, box pose verified
  BT->>LSK: Retreat(0.5 m)
  BT->>NAV: NavigateToPose(home)
  BT-->>MM: success
  MM-->>OP: result and KPI record via /hl/events
```

### 9.2 Behaviour tree (sketch, BT.CPP v4)

```xml
<root BTCPP_format="4" main_tree_to_execute="DeliverBox">
  <BehaviorTree ID="DeliverBox">
    <ReactiveSequence>
      <IsSafetyOk/>                                   <!-- re-checked every tick -->
      <Sequence>
        <IsSystemReady/>
        <RetryUntilSuccessful num_attempts="3">
          <SubTree ID="AcquireBox" _autoremap="true"/>
        </RetryUntilSuccessful>
        <SetPosture posture="carry"/>
        <Fallback>
          <SubTree ID="DeliverToTruck" _autoremap="true"/>
          <Sequence>                                  <!-- safe abort -->
            <SubTree ID="SafeSetDown" _autoremap="true"/>
            <AlwaysFailure/>
          </Sequence>
        </Fallback>
        <Retreat distance_m="0.5"/>
        <NavigateToPose goal="{home}"/>
      </Sequence>
    </ReactiveSequence>
  </BehaviorTree>

  <BehaviorTree ID="AcquireBox">
    <Sequence>
      <NavigateToPose goal="{pick_station}"/>
      <Fallback>
        <WaitForObject object_id="{box_id}" timeout_s="5"/>
        <SubTree ID="ScanForObject" _autoremap="true"/>   <!-- head/waist scan, alternate viewpoint -->
      </Fallback>
      <ApproachObject object_id="{box_id}" arm="both"/>
      <Pick object_id="{box_id}" arm="both"/>
      <IsHolding object_id="{box_id}"/>
    </Sequence>
  </BehaviorTree>

  <BehaviorTree ID="DeliverToTruck">
    <Sequence>
      <NavigateToPose goal="{truck_slot_approach}"/>
      <ApproachObject object_id="{truck_slot}" arm="both"/>
      <Place surface_id="{truck_slot}" arm="both"/>
      <IsPlaced object_id="{box_id}" target="{truck_slot}"/>
    </Sequence>
  </BehaviorTree>
</root>
```

`AcquireBox`, `DeliverToTruck`, `SafeSetDown` and `ScanForObject` are separate tree files, which can be edited and monitored in Groot2. Action nodes use the `BehaviorTree.ROS2` `RosActionNode` wrappers.

### 9.3 Mission state machine (owned by `hl_mission_manager`)

```mermaid
stateDiagram-v2
  [*] --> IDLE
  IDLE --> PREFLIGHT: ExecuteMission goal
  PREFLIGHT --> RUNNING: checks pass
  PREFLIGHT --> FAILED: checks fail
  RUNNING --> RECOVERING: skill failure
  RECOVERING --> RUNNING: recovery succeeded
  RECOVERING --> FAILED: retries exhausted
  RUNNING --> PAUSED: operator pause or stop lock
  PAUSED --> RUNNING: resume
  PAUSED --> ABORTED: cancel
  RUNNING --> SUCCEEDED: box placed and verified
  RUNNING --> ABORTED: cancel, fall or safety fault
  SUCCEEDED --> IDLE
  FAILED --> IDLE: reset
  ABORTED --> IDLE: reset
```

### 9.4 Recovery matrix

| Failure                   | Detected by                                                           | Recovery (bounded)                                                                | Escalation                         |
| ------------------------- | --------------------------------------------------------------------- | --------------------------------------------------------------------------------- | ---------------------------------- |
| Box not detected          | `WaitForObject` timeout                                             | Head and waist scan, then a second viewpoint (≤ 2)                               | FAILED (`NO_OBJECT`)             |
| Navigation failed         | Nav2 result code                                                      | Nav2 recoveries (clear costmap, wait, back up), then retry (≤ 2)                 | FAILED (`NAV`); hold position    |
| Approach failed           | Action result or timeout                                              | `Retreat`, then approach again with an offset (≤ 2)                            | FAILED (`APPROACH`)              |
| No IK or plan             | MoveIt error code                                                     | Alternative grasp side or posture; re-approach with an offset                     | FAILED (`PLAN`)                  |
| Grasp lost or box dropped | `IsHolding`: hand–box distance, box pose against the palms, effort | If the box is on the floor or the table and visible: detect and pick again (≤ 1) | FAILED (`DROP`)                  |
| Unexpected contact        | Collision monitor; effort spike                                       | Stop lock → PAUSED                                                               | Operator resumes or cancels        |
| Fall (L2 and later)       | Pelvis height or tilt; divergence in the safety controller            | T1 freeze                                                                         | ABORTED; simulation reset          |
| Heartbeat lost            | Supervisor watchdog                                                   | Stop lock                                                                         | ABORTED if not restored within 5 s |
| Operator E-stop           | Foxglove service                                                      | Stop lock, arms frozen                                                            | Operator reset, then resume        |

---

## 10. Observability, data and experiments

**Live monitoring (`hl_monitoring`).** `foxglove_bridge` (WebSocket) serves three versioned Foxglove layouts:

| Layout                | Audience               | Contents                                                                                                                                                              |
| --------------------- | ---------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| **Engineering** | Developers             | 3D view (robot model, TF, point cloud, costmaps, planned paths, MoveIt trajectories, `/hl/objects`), camera views, joint plots, controller states, `/diagnostics` |
| **Mission**     | Test operators         | Mission state, current BT node and phase, events log, safety state, E-stop and pause buttons (service calls)                                                          |
| **Stakeholder** | Project leads, industry partners | Camera and 3D view, a mission progress bar, live KPI table, locomotion and grasp mode badges                                                                          |

**Recording.**

- Each trial is recorded to one MCAP bag (`rosbag2_storage_mcap`).
- The bag metadata holds the scenario seed, git SHA, locomotion mode, grasp mode and object source.
- Image topics are recorded at a reduced rate, or compressed.

**KPI pipeline.**

- `hl_kpi_logger` subscribes to `/hl/events`, which carries phase start and end, retries, grasp mode, safety events and the outcome.
- It writes one row per trial (CSV or Parquet) and an aggregate report with confidence intervals.
- In simulation, perception pose error and localisation drift are measured against ground truth.
- The KPI definitions are in [roadmap.md §5](roadmap.md#5-kpi-definitions).

**Experiment runner (`hl_experiments`).** For N seeds it does the following, then aggregates the results:

1. Start headless Gazebo: `gz sim -s -r`, with headless rendering for the camera.
2. Spawn the scenario.
3. Wait for the stack to be ready.
4. Call `/hl/execute_mission`.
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
    ├── hl_gazebo/             # worlds (cell, warehouse + dock + truck), models (boxes, truck, racks), bridge config
    ├── hl_gz_plugins/         # hl_gz_lowcmd_system (PD HAL), scenario randomiser
    ├── hl_control/            # controller configs; planar base, policy, safety and freeze controllers; policy ONNX files
    ├── hl_state_estimation/   # odom / TF: ground truth, virtual-joint odometry, EKF
    ├── hl_perception/         # fiducial and learned detectors; hl_object_pose_source → /hl/objects
    ├── hl_navigation/         # Nav2 params (MPPI, omnidirectional), maps, collision monitor, cmd_vel gate
    ├── hl_moveit_config/      # SRDF: left_arm, right_arm, both_arms, named postures (pre_grasp, carry, …)
    ├── hl_manipulation/       # Pick / Place / SetPosture action server; grasp assist; IsHolding / IsPlaced checks
    ├── hl_locomotion_skills/  # ApproachObject, Retreat
    ├── hl_orchestration/      # BT nodes, tree XMLs, hl_mission_manager
    ├── hl_safety/             # safety supervisor
    ├── hl_monitoring/         # Foxglove layouts, diagnostic aggregator config, hl_kpi_logger
    ├── hl_experiments/        # batch runner, scenario definitions, analysis scripts
    └── hl_msgs/               # actions, messages, services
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
- Validate the safety controller's blend ramp and the T2 watchdogs on a gantry before the robot stands free.
- Everything above L1 stays as it is.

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
| ADR-4  | **Custom Gazebo PD system plugin** that emulates `rt/lowcmd` (q, dq, kp, kd, τ)                                                                         | Imported policies and the real robot use motor PD. Makes controllers portable between simulation and robot.                                                                    | Accepted; verified in P0 ([G0 report](gates/G0_report.md)) |
| ADR-5  | **Locomotion modes L0–L3 behind `/cmd_vel`.** The MVP runs on L1.                                                                                       | Dynamic walking in Gazebo is unproven. Keeps the end-to-end mission independent of the riskiest capability.                                                                    | Accepted               |
| ADR-6  | **Skills are actions; BT.CPP v4 orchestrates; the mission manager owns state**                                                                             | Cancellable, observable, and composable with recovery subtrees.                                                                                                                | Accepted               |
| ADR-7  | **foxglove_bridge + rosbag2 MCAP + diagnostics + `/hl/events`**                                                                                          | One toolchain for live and recorded data. MCAP keeps the custom message definitions.                                                                                           | Accepted               |
| ADR-8  | **Grasp modes *physics* and *assisted*, tagged in every KPI record**                                                                                   | Harmonic has no grasp plugin. Reporting both is honest and makes the gap visible.                                                                                              | Accepted               |
| ADR-9  | **Ground truth and real estimators on the same interfaces, tagged with their source**                                                                      | Skills are written once. Ground truth provides exact error metrics.                                                                                                            | Accepted               |
| ADR-10 | **The safety supervisor is independent of orchestration**                                                                                                  | Project constraint (safe stop). Failure isolation.                                                                                                                             | Accepted               |
| ADR-11 | **`controller_manager` at 500 Hz; the motor PD law at the 1 kHz physics rate inside the HAL** | `gz_ros2_control` 1.2.20 calls `write()` on every physics step but `read()` only at the controller rate, so the HAL reads the joint state itself in `write()`. 500 Hz divides every planned controller rate, and 1 kHz cost no real-time factor ([baseline](performance/p0_baseline.md)). | Accepted (P0) |
| ADR-12 | **Vendor the Unitree G1 description unmodified; derive every change with a deterministic generator** | Provenance and license compliance (BSD-3-Clause); upstream updates stay a diff; a test keeps the generated body in sync. | Accepted (P0) |
| ADR-13 | **Model rotor armature as extra link inertia (rotor disk)** | SDF 1.11 has no armature. Without it, kd·dt/M exceeds 0.3 on the wrists and the explicit PD loop goes unstable at 1 kHz; with it, the ratio stays below 0.1. | Accepted (P0); align with the policy's 0.02 kg·m² in WP3.3 |
| ADR-14 | **Start `gz sim` directly from the launch file, and bind gz-transport to loopback (`GZ_IP=127.0.0.1`)** | The `ros_gz_sim` shell wrapper orphans the Gazebo server on Ctrl-C. Multicast discovery fails behind a VPN and would expose the simulation to the network. | Accepted (P0) |
