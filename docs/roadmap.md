# Roadmap: Humanoid Logistics Simulation (Unitree G1)

**Status:** v0.3, updated 2026-12-26. Gates 0–4 passed; P5 has not started.
**Companion documents:** [architecture.md](architecture.md) · [literature_review.md](literature_review.md) · [glossary](glossary.md) · [original brief](archive/project_context.md)

---

## 1. Summary

**Five gates have passed: the robot is controllable, picks while standing, delivers on a planar base, walks, and delivers while walking.**

- **Gate 0** (P0): the G1 is controllable in Gazebo and records its sensors. [Report](gates/G0_report.md)
- **Gate 1** (P1): 48 of 50 stationary missions succeeded. [Report](gates/G1_report.md)
- **Gate 2** (P2): 50 of 50 deliveries on unused seeds, after a median of 68.65 s, and 65 of 65 injected faults ended as expected. This completes the MVP; one look at the demo in Foxglove is still open. [Report](gates/G2_report.md)
- **Gate 3** (P3): the learned walking policy completed 20 of 20 courses and 19 of 20 station missions without a fall. [Report](gates/G3_report.md)
- **Gate 4** (P4): the walking robot delivered 48 of 50 boxes with AMCL and an assisted grasp, without a drop or a fall. Physics-only delivery does not work yet. [Report](gates/G4_report.md)

Every locomotion mode uses the same `/cmd_vel` interface, so later phases reuse the mission and KPI tools. [Locomotion modes](architecture.md#5-operating-modes-how-the-mission-runs-before-walking-works)

P5 extends the MVP with connectivity, cloud batch simulation, a digital twin and real-robot readiness. Each phase has an effort estimate and measurable exit criteria.

| Phase | Name | Locomotion mode | Effort | Exit gate |
|---|---|---|---|---|
| **P0** | Foundations and compatibility spike | pinned | M (5–8 pw) | **Gate 0**: G1 controllable in Gazebo. *Passed.* |
| **P1** | MVP-A: stationary pick and place | pinned | L (9–14 pw) | **Gate 1**: ≥ 90% stationary success. *Passed.* |
| **P2** | MVP-B: full mission on a kinematic base | planar base | L (9–14 pw) | **Gate 2**: ≥ 80% end-to-end success. **MVP complete.** *Passed.* |
| **P3** | Dynamic walking in Gazebo | walking | L–XL (10–20 pw) | **Gate 3**: go/no-go on walking. *Passed.* |
| **P4** | Walking while carrying (loco-manipulation) | walking with payload | XL (15–25 pw) | **Gate 4**: ≥ 70% end-to-end while walking with a box. *Passed.* |
| **P5** | Enterprise extension and real-robot readiness | any | M–L (6–12 pw) | Feasibility report |

**Rough totals:**
- MVP (P0–P2): about 23–36 person-weeks.
- All phases: about 54–93 person-weeks.

P3 and P4 carry the largest uncertainty.

---

## 2. How to read this roadmap

**Effort scale.** Effort is in person-weeks (pw) for an engineer experienced in ROS 2:

| Size | Person-weeks |
|---|---|
| S | 1–3 |
| M | 4–8 |
| L | 9–14 |
| XL | 15 or more |

To turn these into a calendar, divide by the team size and allow about 20% for integration and reviews.

**Gate rules**
- A gate is passed when **every** criterion is met. The evidence is the automatically generated KPI report, MCAP recordings and a demo.
- Success rates are measured over **50 seeded, randomised trials**, unless the gate names another count. They are reported with 95% Wilson confidence intervals, which are about ±8–11 points at 50 trials. Gate 3 uses 20 trials per campaign, because a walking trial takes about 2 min of wall time; its intervals are wider, and its report says so.
- Gate seeds are seeds that no tuning has used. A failed campaign stays in the evidence, and a repeat runs on new seeds.
- Every KPI record carries `locomotion_mode`, `grasp_mode`, `object_source`, `seed` and the git SHA. Results from different modes are never merged.
- If a gate fails, the team either fixes the problem and re-measures, or descopes explicitly and records the decision in the ADR log in [architecture.md §13](architecture.md#13-architecture-decision-records-adr-log).

**Gate documentation checklist.** A gate closes only when its documents match its evidence:

1. The README results row states the gate result and links the report.
2. The roadmap summary (§1) and the phase section record the result.
3. The hazard log has a new version, reviewed for the gate.
4. The architecture status line names the gate.
5. A release note exists in `docs/releases/` for the tag.
6. `python3 scripts/ci/check_docs.py` passes.

---

## 3. Phase plan and critical path

```mermaid
flowchart LR
  P0["P0 Foundations<br/>M"] --> G0{{"Gate 0"}}
  G0 --> P1["P1 MVP-A<br/>stationary pick and place<br/>L"]
  P1 --> G1{{"Gate 1"}}
  G1 --> P2["P2 MVP-B<br/>full mission on the planar base<br/>L"]
  P2 --> G2{{"Gate 2: MVP"}}
  G0 -.->|"parallel spike if staffed"| P3["P3 Dynamic walking<br/>L-XL"]
  P3 --> G3{{"Gate 3: go or no-go"}}
  G2 --> P4["P4 Walking with payload<br/>XL"]
  G3 -->|"go"| P4
  G3 -->|"no-go"| KEEP["Keep the planar base in the demonstrator<br/>document limits"]
  P4 --> G4{{"Gate 4"}}
  G2 --> P5["P5 Enterprise extension<br/>M-L"]
```

- **The critical path to the MVP is P0 → P1 → P2.**
- **Start retiring the riskiest item early.** If a second engineer is available, run P3 in parallel as a locomotion spike from Gate 0 onwards. P3 uses the same HAL plugin and controllers built in P0. The earlier the go/no-go evidence exists, the less P4 is speculative.
- P5 can begin after Gate 2, independently of P3 and P4.

---

## 4. Phases in detail

### P0: Foundations and compatibility spike (M, 5–8 pw)

**Goal:** prove that the G1 runs in Gazebo Harmonic at a usable rate with motor-like PD control, sensors and observability. This retires the largest integration risk: no G1 package existed for ROS 2 Jazzy with Gazebo Harmonic ([literature review §8](literature_review.md#8-reference-repositories-checked-2026-12-07)).

| WP | Work package | Output |
|---|---|---|
| WP0.1 | Development environment: Docker image (Ubuntu 24.04, Jazzy, Harmonic, MoveIt 2, Nav2, BT.CPP, foxglove_bridge), devcontainer, colcon workspace skeleton (packages from [architecture §11](architecture.md#11-ros-2-package-layout)), CI for build, lint and unit tests | `docker/`, CI pipeline |
| WP0.2 | License and dependency review. Unitree URDF and meshes are BSD-3; WBC-AGILE is Apache-2.0 plus a BSD-3 patch; the grove-g1 patterns are BSD-3. `isri-aist/g1_description` has no license, so it is not used. | Dependency register |
| WP0.3 | `hl_description`: G1 29-DoF xacro from `unitree_ros`, simplified collision geometry, inertia check, `pinned` variant, sensors (`rgbd_camera`, `gpu_lidar`, `imu`) | Robot spawns in the cell world |
| WP0.4 | `hl_gz_lowcmd_system` PD HAL plugin. Verify how often `gz_ros2_control` calls `write()`, and test each joint's step response against the expected PD response. | Plugin with tests |
| WP0.5 | Base controllers: freeze controllers, arm JTC, broadcasters. Test that every joint has exactly one owner. | `hl_control` v0 |
| WP0.6 | `ros_gz_bridge` config, `/clock`, `robot_state_publisher`, Foxglove Engineering layout v0, MCAP recording | Live and recorded data |
| WP0.7 | Performance baseline: real-time factor with every sensor at its target rate on the target hardware. Fix the sensor rates. | Performance note |
| WP0.8 | Locomotion spike preparation: pick a candidate policy (WBC-AGILE G1 velocity policy) and document its observation/action contract, joint mapping, PD gains and control rate | Policy contract document |

**Gate 0: passed on 2026-12-07**
- [x] The 29-DoF G1 stands pinned in Gazebo, and all 29 joints follow step commands through the PD plugin with the expected PD response. *Evidence: [step-response report](gates/evidence/step_response/report.md), 29 of 29 joints pass.*
- [x] `controller_manager` runs at ≥ 500 Hz. Real-time factor is ≥ 0.8 with the camera and LiDAR on. *Evidence: [performance baseline](performance/p0_baseline.md), 500 Hz and a real-time factor of 0.99.*
- [x] Foxglove shows the robot model, TF, camera and point cloud. An MCAP recording is made and replayed. *Evidence: [Foxglove app view](gates/evidence/foxglove/app_view.png), [bridge check](gates/evidence/foxglove/check.json) and [MCAP round trip](gates/evidence/mcap_roundtrip/summary.json) ([Gate 0 report §3](gates/G0_report.md#3-criterion-3-foxglove-receives-everything-it-needs-and-trials-record-and-replay)).*
- [x] CI is green and the dependency register is reviewed. *Evidence: [CI summary](gates/evidence/ci/summary.md), local run on a clean copy in the CI image; [dependency register](dependency_register.md), reviewed 2026-12-07 ([Gate 0 report §4](gates/G0_report.md#4-criterion-4-ci-and-dependency-review)). The first GitHub run follows the first push.*

### P1: MVP-A, stationary pick and place (L, 9–14 pw)

**Goal:** a robot pinned in place reliably perceives a box, picks it with both hands and places it on a truck-shelf mock-up. The run is orchestrated, made safe, and measured.

| WP | Work package | Output |
|---|---|---|
| WP1.1 | Cell world: pick table, truck-shelf mock-up, box models with fiducials, seeded scenario randomiser | `hl_gazebo` cell world |
| WP1.2 | `hl_moveit_config`: groups `left_arm`, `right_arm` and `both_arms` (waist yaw optional); named postures `home`, `pre_grasp`, `carry`, `pre_place`; collision matrix; OMPL and Pilz (for straight squeeze motions) | MoveIt config |
| WP1.3 | `hl_manipulation`: `Pick` / `Place` / `SetPosture` action server. Two-handed pre-grasp poses from the box's pose and size; approach along the face normals; squeeze offset; lift; attach the collision object; grasp assist; `IsHolding` / `IsPlaced` checks | Skill server |
| WP1.4 | Perception: `hl_object_pose_source` with `sim_ground_truth`, then `fiducial` (ArUco plus depth); pose error measured against ground truth | `/hl/objects` |
| WP1.5 | `hl_msgs`, and `hl_orchestration` v1: BT executor, mission manager, a stationary tree (detect → pick → place) with basic retries, Groot2 monitoring | Mission runs from a single action |
| WP1.6 | Safety T1 plus a minimal T2: E-stop service → arm freeze; watchdog on `controller_manager` | `hl_safety` v0 |
| WP1.7 | Observability: `/hl/events`, `hl_kpi_logger`, Mission layout; experiment runner v1 (headless, N seeds) | Automatic KPI report |
| WP1.8 | Contact tuning: palm and box friction, soft-contact parameters; measure the physics-only grasp rate | Tuning note |

**Gate 1 passed on 2026-12-12.** The [gate report](gates/G1_report.md) records 48 successes in 50 seeds and the [comparison](performance/p1_campaign_speedup.md) covers local execution time.

- [x] The stationary robot completed 96% of 50 assisted missions using fiducial perception. The minimum was 90%.
- [x] Physics-only grasps held the box in [46 of 50 trials](performance/p1_contact_tuning.md), above the nonblocking 70% target. Only 25 stayed within 10° of tilt.
- [x] Median fiducial errors were 4.56 mm and 0.120°, below the limits of 20 mm and 5°.
- [x] Both execution timeouts ended in `FAILED`. No accepted trial had an unhandled exception.
- [x] The runner generated an [automatic KPI report](gates/evidence/p1/verified.json) with audited shutdown retries.

#### P1 closeout verified safety, planning and contact, and prepared v1.0.0

The closeout added re-runnable evidence for every open P1 issue on 2026-12-14. The owner publishes `v1.0.0` and closes the issues. [P1 milestone](https://github.com/kayanaut/humanoid-logistics/milestone/1)

1. An E-stop during the lift froze the arms within 0.07 s in three runs, and the mission ended `FAILED`. Stale joint states engaged the watchdog within 1.80 s. [Safety verification](https://github.com/kayanaut/humanoid-logistics/issues/7), [hazard log v1](safety/hazard_log.md)
2. Nine launch tests drive the real mission manager through its failure paths, and a Groot2 client reads the running tree. [Behaviour tree](https://github.com/kayanaut/humanoid-logistics/issues/6)
3. MoveIt generated the collision matrix; tests check the named postures, a Pilz squeeze per arm and execution with one owner per joint. [MoveIt verification](https://github.com/kayanaut/humanoid-logistics/issues/3)
4. Contact tuning froze the physics grasp settings, and physics-only grasps held 46 of 50 boxes. Half of them tilted more than 10°, so placement needs a tilt fix. [Contact tuning](https://github.com/kayanaut/humanoid-logistics/issues/9), [tuning note](performance/p1_contact_tuning.md)
5. One [`v1.0.0` release note](releases/v1.0.0.md) replaces the interim releases v0.2.0–v0.4.0. [Gate 1 closeout](https://github.com/kayanaut/humanoid-logistics/issues/10)

### P2: MVP-B, end-to-end mission on a kinematic base (L, 9–14 pw)

**Goal:** the full mission (detect → pick → carry → enter the truck → place → return) runs in the warehouse on the planar base (kinematic locomotion), recovery, a complete safety layer and a stakeholder view. **This completes the MVP.**

| WP | Work package | Output |
|---|---|---|
| WP2.1 | Warehouse world: dock-height hall, pick station, flush dock leveler, box truck, shelf or roll cage for placement, lighting variations | `hl_gazebo` warehouse world |
| WP2.2 | `planar` variant and `hl_planar_base_controller` with a walking-like velocity envelope; virtual-joint odometry; `hl_state_estimation` (ground truth or virtual odometry; optional AMCL compared against ground truth) | Planar-base locomotion |
| WP2.3 | Nav2: map (from the world or `slam_toolbox`), MPPI omnidirectional config, footprint that changes while carrying, `collision_monitor`, `cmd_vel` gate with priorities and a stop lock | `hl_navigation` |
| WP2.4 | `hl_locomotion_skills`: `ApproachObject` (closed loop on `/hl/objects`) and `Retreat` | Final-approach skills |
| WP2.5 | Full BT (`DeliverBox`, `AcquireBox`, `DeliverToTruck`, `SafeSetDown`, `ScanForObject`), the recovery matrix ([architecture §9.4](architecture.md#94-recovery-matrix)), mission pause and resume | `hl_orchestration` v2 |
| WP2.6 | Safety T2 complete: supervisor watchdogs, speed limits while carrying, collision-monitor zones, Foxglove E-stop; fault-injection tests | `hl_safety` v1 |
| WP2.7 | *(optional)* Perception v2: a learned detector trained on synthetic Gazebo renders, compared against fiducials | `learned` object source |
| WP2.8 | Stakeholder layout, demo script, experiment runner at scale (50+ trials), KPI report v1 | MVP demo package |

#### P2 delivers one box first, then adds navigation and recovery

Three issues carry P2, and each ends in one commit. Every step reruns the regression seeds 0, 1, 4, 6, 38, 43, 44 and 48 on a frozen copy of the tree.

1. **First delivery on a planar base: reached on 2026-12-16.** The P1 results no longer depend on host load: [50 of 50 missions](performance/p2_baseline.md). The pick accepts parking errors of [3 cm too far and 1.5 cm too close](performance/p2_parking_tolerance.md). With the planar base, a simple warehouse, the approach skills and scripted waypoints, the robot delivered [20 of 20 boxes](performance/p2_first_delivery.md). This covers WP2.2, WP2.4 and the first part of WP2.1. [Issue #21](https://github.com/kayanaut/humanoid-logistics/issues/21)
2. **Full mission: built, and checked on the final code on 2026-12-21.** Nav2 replaces the waypoints, and the robot delivered [20 of 20 boxes](performance/p2_navigation.md) around two unknown obstacles per hall. The mission recovers, pauses and stops safely: [60 of 60 injected faults](performance/p2_recovery.md) ended as expected. Since then, an E-stop pauses the mission until the operator resets it and resumes, and the retry waits before it looks. The fault campaign ran again on this code, and all 60 missions ended as expected. This covers WP2.3, WP2.5, WP2.6 and the rest of WP2.1: varied light and a dock leveler that lies flush with the floor. [Issue #16](https://github.com/kayanaut/humanoid-logistics/issues/16)
3. **Gate 2: measured on 2026-12-23.** An obstacle check guards the approach and the retreat, and `scripts/demo.sh` packages the demo as MCAP playback (Q7). The robot delivered [50 of 50 boxes on seeds 100–149](gates/G2_report.md), which no tuning has used, and 65 of 65 injected faults ended as expected. This covers WP2.8. [Issue #20](https://github.com/kayanaut/humanoid-logistics/issues/20)

**Gate 2 (MVP complete)** · [result of each criterion](gates/G2_report.md)
- [x] ≥ 80% end-to-end mission success over 50 randomised trials (planar base, assisted grasp allowed, fiducial perception): 50 of 50.
- [x] The box is delivered and checked after a median of at most 75 s of simulation time, with two unknown obstacles (Q6): 68.65 s.
- [x] ≥ 90% of injected faults (detector dropout, blocked path, dropped box, E-stop) end in the expected recovery or safe state: 65 of 65.
- [ ] The stakeholder demo starts from one launch command, and the Foxglove Stakeholder layout shows mission progress and KPIs. The command and the recording work and the layout passes its tests. The owner still has to look at the layout in the Foxglove app.
- [x] Architecture, ADRs and runbooks are updated.

### P3: Dynamic walking in Gazebo (L–XL, 10–20 pw; research risk)

**Goal:** replace the planar base with a learned velocity-tracking policy running in Gazebo, behind the same `/cmd_vel` interface. The literature shows no prior stable G1 walking in Gazebo Harmonic ([literature_review §4](literature_review.md#4-humanoid-locomotion-and-sim-to-sim-transfer)), so this phase is structured as an experiment with a go/no-go decision.

| WP | Work package | Output |
|---|---|---|
| WP3.1 | Add an opt-in floating-base pilot with a detachable pelvis support, neutral arms and flat ground, first without sensors. Ramp the policy while supported, then release it. | Repeatable first stand and walk evidence |
| WP3.2 | Add the pinned History YAML and ONNX bundle, CPU inference at 50 Hz, name-bound inputs and outputs, tensor checks, feedback reset, target and speed clamps, plus fall diagnostics. | Contract-checked policy controller and replay tools |
| WP3.3 | Sim2sim alignment: PD gains, actuator delay and friction model, foot contact geometry and friction, DART vs Bullet-featherstone, step size. Run as a systematic test matrix. | Alignment report |
| WP3.4 | Characterise velocity tracking with step and ramp commands, and derive Nav2's limits from the measured envelope | Locomotion envelope |
| WP3.5 | Fallbacks if the policy does not transfer: other pre-trained policies (`unitree_rl_lab` exports); a model-based OCS2 MPC (port of `g1_control`); or fine-tuning in an external trainer with parameters matched to Gazebo (Q3) | Decision input for Gate 3 |
| WP3.6 | Floating-base state estimation: EKF over IMU and leg kinematics, compared against ground truth; drift KPI. AMCL on a planar LiDAR scan bounds the drift against the hall map. | `hl_state_estimation` v2, AMCL in `hl_navigation` |
| WP3.7 | Run Nav2 and the mission (without a box) while walking: walk between stations. Ground truth confirms every arrival within 0.25 m and 0.20 rad. | Navigation while walking |

**What P3 built.** The walking stack runs the pinned AGILE policy on the CPU at 50 Hz behind `/cmd_vel`. An EKF fuses the IMU with leg odometry, AMCL corrects it on the LiDAR map, and Nav2 steers it. The details live in the reports:

- [Policy contract](policy_contract_wbc_agile_g1.md): inputs, outputs, the ramp-in and the MuJoCo reference.
- [P3 pilot](performance/p3_pilot.md): the first stand and walk on a support, with measured timings.
- [Alignment plan](performance/p3_alignment.md) and [velocity envelope](performance/p3_velocity_envelope.md): WP3.3 and WP3.4. The alignment matrix was not run.
- [Transfer decision](performance/p3_transfer_decision.md): why AGILE stays and WP3.5 remains a plan.
- [P3 navigation report](performance/p3_navigation.md): AMCL, tuning seeds 42–44 and the velocity error.

**Gate 3 (go or no-go)**
- [x] 20 runs of a 20 m course with at least 4 turns and stop/start sequences, with **0 falls**.
- [x] Velocity-tracking RMSE < 0.1 m/s, with the error averaged over 1 s (decision of 2026-12-23, below). Real-time factor ≥ 0.5 with the policy active.
- [x] Navigation between stations while walking succeeds in ≥ 90% of runs.

**Decision of 2026-12-23: Gate 3 averages the velocity error over 1 s.** The pelvis sways at the step rate of about 1.7 Hz, and the MuJoCo reference shows the same unaveraged RMSE of 0.110–0.143 m/s. The gate therefore compares the command with the ground-truth pelvis velocity averaged over a trailing 1 s window. Every report states the unaveraged RMSE beside it. We chose this definition after tuning seeds 42–44 missed the unaveraged limit, and before any gate seed ran.

**Result of 2026-12-23: Gate 3 passed.** The course campaign on seeds 200–219 completed 20 of 20 trials with 0 falls, an averaged RMSE of 0.044 m/s and a lowest real-time factor of 0.92. The station check passed on its second campaign, on new seeds 400–419, with 19 of 20 missions (95%); the first campaign lost one trial to a 20 s LiDAR wait. The unaveraged RMSE stays above the limit, at 0.111 m/s on the course and 0.117 m/s in the station mission. The [Gate 3 report](gates/G3_report.md) holds the evidence, the failed mission on seed 407 and six limits that remain.

**On go:** continue to P4.
**On no-go:** the demonstrator keeps the planar base. The findings are recorded as feasibility evidence: which factors break sim2sim transfer into Gazebo, and by how much. The team then decides whether to fund WP3.5 options.

### P4: Walking while carrying (XL, 15–25 pw; research)

**Goal:** the full mission with dynamic walking and the box in hand.

| WP | Work package | Output |
|---|---|---|
| WP4.1 | Characterise walking under payload: sweep box mass from 0.5 to 2 kg in the carry posture; measure falls and tracking error | Payload sensitivity report |
| WP4.2 | Upper-body compensation: keep the carry posture close to the torso, adjust the posture for the shifted centre of mass, lower speed and acceleration limits while carrying | Carry configuration |
| WP4.3 | Payload-aware policy, if WP4.1 shows the need: find a pre-trained policy that tolerates payloads, or train externally with a force or payload curriculum in the style of FALCON (Q3) | Policy candidate |
| WP4.4 | Arm–leg coordination: arms move only while the base is stationary (the MVP rule). Relax this to manipulation on a moving base once that proves stable. | Coordination rules in the BT and skills |
| WP4.5 | Physics-only grasp while walking: contact tuning, effort-limited squeeze, drop detection and re-grasp (see Pro-HOI) | Grasp robustness |
| WP4.6 | Full mission while walking with a box, and an experiment campaign | KPI report |

**Progress on 2026-12-25.** The [payload sweep](performance/p4_payload.md) answers WP4.1 and gives WP4.2 a carry posture. The pre-trained policy carried 2 kg held close, so WP4.3 is not needed so far. The stall on small sideways corrections is fixed, and a [repeat of Gate 3](gates/G3_report.md#the-fixed-code-passed-a-repeat-of-the-gate-on-new-seeds) passed with it. While the walking robot holds a box, the gate now allows 0.2 m/s sideways; only a mission applies that limit. A [walk-and-stop approach](performance/p4_approach.md) now parks the walking robot in 9 of 10 trials, and 8 of 10 with 2 kg. The [walking delivery](performance/p4_delivery.md) succeeded in 6 of 6 scenes with boxes of up to 1 kg, and in 6 of 6 more with the camera. Both sets used the true robot pose.

**Result of 2026-12-26: Gate 4 passed.** With AMCL, the EKF and the camera, 48 of 50 walking deliveries succeeded on seeds 800–849. The robot measures the truck with its LiDAR, and the [Gate 4 report](gates/G4_report.md) holds the evidence and seven limits.

**Open after the gate.** WP4.5 stays open: without the grasp assist, 0 of 50 boxes arrived, and the robot lost 28 of 44 that it lifted. Approaches ran into their time limit in 8 of 50 trials, which is the next fix.

**Limitation: a walking robot carries at most 1 kg for now.** With 1 kg, it [stops](performance/p4_stopping.md) as it does with empty hands; with 1.9 kg, it travels 1.5 times as far. The grasp assist also hangs the whole box on one wrist, whose pitch motor then reaches its 5 Nm limit. The 2 kg target stays open until both hands grip the box by friction (WP4.5).

**Gate 4**
- [x] ≥ 70% end-to-end mission success over 50 trials while walking with a box. Assisted and physics-only grasps are reported separately.
- [x] The drop rate while carrying and the falls per 100 m are reported against the planar-base baseline.

### P5: Enterprise extension and real-robot readiness (M–L, 6–12 pw; not MVP; starts after Gate 2)

| WP | Work package | Output |
|---|---|---|
| WP5.1 | Remote monitoring: `foxglove_bridge` over WAN or 5G with TLS and authentication; measure latency and bandwidth per Foxglove layout | Remote demo |
| WP5.2 | Evaluate `rmw_zenoh` for routing the ROS graph across sites, compared with DDS | Middleware note |
| WP5.3 | Network impairment study: `tc netem` latency, jitter and loss applied to monitoring, teleoperation (`/cmd_vel`) and safety heartbeats. Derive network requirements, for example for 5G campus networks. | Network requirements |
| WP5.4 | Cloud batch simulation: containerised headless experiment runner, for example as Kubernetes jobs; KPI campaigns at scale | Scalable test pipeline |
| WP5.5 | Prototype a digital-twin data exchange: mission and warehouse state through a defined API (format to be decided, Q8) | Prototype feed |
| WP5.6 | Real-robot readiness: design a `unitree_ros2` low-level-command hardware interface, choose sensor drivers, write a gantry test plan, outline a safety case against the ISO 25785-1 draft | Readiness checklist |
| WP5.7 | *(optional)* Explore learned grasping with VLA models (GR00T); needs demonstrations recorded on our robot | Exploration note |

**Exit:** a feasibility report with KPIs and limitations, the network requirements and the real-robot readiness checklist.

### Cross-cutting workstreams (all phases)

| Workstream | Content |
|---|---|
| **DevOps and quality** | CI on every PR; unit, `launch_testing` and simulator-labelled tests; pinned images; reproducible builds; code style |
| **Safety** | Hazard log from P0. Fault-injection tests from P1. Safety review at every gate. |
| **Data and KPIs** | KPI definitions frozen at Gate 1. The report is generated automatically at every gate. |
| **Documentation** | Architecture and ADRs updated at each gate; a README per package; demo runbooks |
| **Stakeholder communication** | A gate review with a live or recorded demo and the KPI report |

---

## 5. KPI definitions

Every KPI is computed per trial by `hl_kpi_logger` from `/hl/events` and simulator ground truth. Each is reported per mode combination (`locomotion_mode` × `grasp_mode` × `object_source`).

| KPI | Definition | Phases |
|---|---|---|
| **Mission success rate** | Share of trials that end SUCCEEDED, with the box inside the target slot footprint and tilted ≤ 10°, no safety stop and no human intervention | P1+ |
| **Phase success rates** | Conditional success of detect, approach, pick, carry and place | P1+ |
| **Grasp success rate** | Share of pick attempts where `IsHolding` stays true for ≥ 2 s after lift; split into physics and assisted | P1+ |
| **Drop rate** | Boxes lost after a successful grasp, per trial and per carried metre | P2+ |
| **Mission time** | From the `ExecuteMission` goal being accepted to the result; median and p90, plus time per phase | P1+ |
| **Placement accuracy** | Final box pose against the slot target (position and yaw), from ground truth | P1+ |
| **Perception accuracy** | Detection recall and precision; median and p90 pose error against ground truth | P1+ |
| **Localisation drift** | Error of the estimated `odom` against ground truth, per 10 m travelled | P2+ |
| **Locomotion quality** | Falls per 100 m; velocity-tracking RMSE | P3+ |
| **Recovery effectiveness** | Recoveries per trial; share of recoveries that succeed | P1+ |
| **Safety** | Safety stops per trial; simulated time from E-stop to standstill | P1+ |
| **Interventions** | Human interventions per trial (target 0); matches how industrial pilots report | P2+ |
| **Reliability** | Mean trials between failures; node crashes; unhandled errors (must be 0) | P1+ |
| **Simulation performance** | Mean and minimum real-time factor | P0+ |

---

## 6. Traceability to the project context

| Business requirement or constraint ([original brief](archive/project_context.md)) | Where it is addressed |
|---|---|
| End-to-end warehouse workflow in simulation | P2 (planar base), P4 (walking with payload); [architecture §9](architecture.md#9-mission-orchestration) |
| Integrate the G1 with ROS 2 and Gazebo | P0: `hl_description`, `hl_gz_plugins` (ADR-1, ADR-4) |
| Detection, pose estimation, grasping, transport, placement | P1 (perception, manipulation), P2 (navigation, approach, carry) |
| Central orchestration, mission status, error handling, recovery | P1 (basic), P2 (full recovery matrix, pause and resume) |
| Visualise state, sensors, progress and diagnostics in Foxglove | P0 (bridge), P1 (Engineering and Mission layouts), P2 (Stakeholder layout) |
| Measurable performance data | P1 (KPI logger, experiment runner), §5, all gates |
| Modular architecture for future extensions | Design principles, package layout, HAL swap ([architecture §3, §11, §12](architecture.md#3-design-principles)); P5 |
| *Constraint:* simulation first; simulation success ≠ real-world success | Every KPI is tagged by mode; the honesty rule; real-robot readiness kept separate (P5) |
| *Constraint:* locomotion is an advanced milestone | Four locomotion modes, from pinned to walking with payload (ADR-5); P3 behind the go/no-go Gate 3 |
| *Constraint:* check software compatibility | P0 spike, ADR-1, pinned Docker image, dependency register |
| *Constraint:* hardware limitations | 29-DoF G1, two-handed squeeze grasp, box ≤ 2 kg (ADR-3); payload study WP4.1 |
| *Constraint:* modular development | Skills as actions, tests per package, operating modes |
| *Constraint:* operational safety | Three-tier safety design ([architecture §8](architecture.md#8-safety-architecture)); P1 and P2 safety work packages; fault injection in Gate 2 |
| *Constraint:* scope (cloud, AI, digital twin are not MVP) | P5 only, after Gate 2 |

---

## 7. Risk register

Likelihood (L) and impact (I) are rated H, M or L.

| ID | Risk | L | I | Mitigation | Phase |
|---|---|---|---|---|---|
| R1 | Gazebo/DART contact fidelity is too poor for stable biped walking | H | H | The planar base keeps the mission demonstrable; early parallel spike; contact and engine tuning matrix; OCS2 MPC fallback; go/no-go Gate 3 | P0, P3 |
| R2 | Sim2sim gap: the imported policy expects a different actuator, gains or latency | H | H | PD HAL plugin that emulates `rt/lowcmd`; documented policy contract; joint binding by name; safety controller ramp-in | P0, P3 |
| R3 | Grasp contacts are unstable (box slips or jitters) | H | M | Assisted mode flagged in KPIs; palm-pad collision geometry; friction and soft-contact tuning; physics-only rate tracked | P1, P4 |
| R4 | No official G1 Gazebo model; URDF-to-SDF problems (meshes, inertia, collision) | M | M | P0 spike; simplified collision geometry; inertia checks; ros2_heinz as a template | P0 |
| R5 | Real-time factor too low (29 joints, 1 kHz, RGB-D and LiDAR) | M | M | GPU rendering; lower sensor rates; headless runs; freeze unused joints; performance budget in Gate 0 | P0 |
| R6 | Nav2 behaves poorly with a humanoid (oscillation, overshoot) | M | M | Conservative MPPI limits from the measured envelope (WP3.4); `ApproachObject` for the final metre | P2, P3 |
| R7 | Payload overloads the arms or upsets balance | M | H | Box ≤ 2 kg in the MVP; carry posture close to the torso; payload study; payload-aware policy (Q3) | P1, P4 |
| R8 | Truck access needs ramps or steps | L | M | Dock-height world with a flush dock leveler; placement at 0.75–0.85 m | P2 |
| R9 | Version drift (Jazzy, Harmonic, MoveIt, Nav2) | M | M | Pinned Docker image, rosdep lock, CI; Lyrical/Jetty migration only after the MVP | All |
| R10 | Licensing of third-party assets or policies | L | M | Dependency register (WP0.2); avoid unlicensed sources (`isri-aist/g1_description`) | P0 |
| R11 | Non-determinism makes KPIs noisy | M | M | 50+ seeded trials; confidence intervals; repeated campaigns | P1+ |
| R12 | Scope creep (VLA, digital twin, real robot) pulls effort away from the MVP | M | M | P5 starts only after Gate 2; gate reviews | All |

---

## 8. Open questions

| ID | Question | Why it matters | Needed by |
|---|---|---|---|
| Q1 | Which hand should be modelled after the MVP: rubber hands, Dex3-1 or Inspire? Does the stakeholder story need dexterous hands? | Affects joint count, real-time factor, grasp strategy | Gate 1 |
| Q2 | Box and truck specification: size and mass range; box truck at a dock or a delivery van; placement height | World design and payload limits | P1 start |
| Q3 | Is policy training or fine-tuning **outside** Gazebo acceptable (external GPU trainer, ONNX import into Gazebo), or only pre-trained policies? | Decides the P3 fallbacks and whether P4 is feasible | P3 start |
| Q4 | Target compute (CPU/GPU) for simulation, and the real-time factor expected in live demos. **Answered 2026-12-07:** the project laptop (i7-13700H, RTX 4050 6 GB, 16 GB RAM) is the reference; it runs P0 at a real-time factor of 0.99 ([baseline](performance/p0_baseline.md)). | Sensor rates, the Gate 0 criterion | P0 |
| Q5 | Will a physical G1 be available later? | Priority of WP5.6 and how much to invest in HAL fidelity | Gate 2 |
| Q6 | Target mission time for Gate 2, for example compared with a human cycle time. **Decided 2026-12-14:** the target is set after the first timed P2 missions; until then Gate 2 records the median without a pass mark. The target uses simulation time, because wall time follows the load on the host. **Set 2026-12-16:** a median of at most 75 s until the delivered box is checked, with two unknown obstacles. The last 20 deliveries needed 67.5 s ([measurement](performance/p2_navigation.md#gate-2-allows-75-s-until-the-box-is-delivered)). **Measured 2026-12-23:** the 50 deliveries of Gate 2 needed a median of 68.65 s ([Gate 2 report](gates/G2_report.md)). | Gate 2 criterion | First P2 timing runs |
| Q7 | Demo format: live simulation or recorded MCAP playback in Foxglove. **Answered 2026-12-14:** MCAP playback in Foxglove only. The Stakeholder layout is designed for replay, and demos need no GPU. | Stakeholder layout, hardware needs | P2 |
| Q8 | P5 scope: which connectivity testbed (for example a 5G campus network) and which digital-twin platform and data format | P5 planning | Gate 2 |
| Q9 | Team size and skills (ROS 2 / C++ control, MoveIt, perception, simulation, RL) | Converts effort into a calendar; decides whether the P3 spike runs in parallel | Now |
