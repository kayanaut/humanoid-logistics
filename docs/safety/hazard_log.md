# Hazard log v1 (P1)

P1 controls eight of the twelve P0 hazards and three new ones that the stationary pick and place revealed. Each of the eleven controlled hazards has evidence that a reader can re-run; the four open hazards belong to walking (P3).

The log covers hazards to the simulated robot, to a future real robot that inherits our controllers, and to the validity of our evidence. Each hazard names its cause, its controls and the evidence that the controls work. The roadmap asks for a safety review at every gate; v0 was the input to the G0 review, and this version is the input to the G1 review (2026-12-14).

**Status values.** *Controlled*: a control exists and a test or measurement shows it working. *Open*: the hazard is known and assigned to a phase.

## 1. Six hazards are controlled and verified in P0

| ID | Hazard | Cause | Controls in place | Evidence | Status |
|---|---|---|---|---|---|
| H1 | Two controllers command one joint | Overlapping controller sets, or a non-strict switch | `ros2_control` exclusive claims; activation sets with one owner per joint; STRICT switches | `test_joint_ownership.py` checks every set statically. `test_controller_ownership_runtime.py` shows that a refused double activation changes nothing | Controlled |
| H2 | A joint jumps when its owner changes | The new controller starts from a stale or different target | Bumpless start of the freeze controller (within 0.1 rad of the previous command); the trajectory controller starts from its last command | The arm swaps moved the joints by at most 1.5 × 10⁻⁶ rad ([report](../gates/evidence/ownership/report.json)) | Controlled |
| H3 | Torque exceeds the actuator limit, or the PD loop goes unstable | High gains on links of low inertia, without rotor armature | The HAL clamps every torque to the URDF limit and counts saturation; armature as rotor inertia keeps kd · dt / M below 0.1 | All 29 joints pass the [step test](../gates/evidence/step_response/report.md) with peak torque below the limit. `test_description.py` checks the stability ratio | Controlled |
| H4 | The simulation runs slower than real time unnoticed | CPU or GPU overload from sensors | `/hl/hal/stats` reports the real-time factor and warns when `controller_manager` falls below 95 % of its rate | Real-time factor 0.99 with camera and LiDAR on ([performance baseline](../performance/p0_baseline.md)) | Controlled |
| H5 | Another machine reaches or commands the simulation | DDS, gz-transport or Foxglove listening on the network | ROS discovery limited to localhost on domain 42; `GZ_IP=127.0.0.1`; Foxglove bridge bound to 127.0.0.1 | Discovery and bridge settings in `docker/compose.yaml`, `docker/Dockerfile` and `foxglove.launch.py` | Controlled for development; review in P5 |
| H6 | Test evidence comes from the wrong simulation | Two simulations share a ROS domain or a Gazebo partition | Each simulator test and each performance run gets its own domain and partition; the launch stops Gazebo cleanly | `hl_bringup/CMakeLists.txt` assigns domains 61–65; the five simulator tests pass in sequence, each on a fresh simulation | Controlled |

## 2. P1 controls the E-stop, arm sag and three new hazards

| ID | Hazard | Cause | Controls in place | Evidence | Status |
|---|---|---|---|---|---|
| H7 | The operator cannot stop the robot | No E-stop and no supervisor existed in P0 | T2: `hl_safety` latches `/hl/safety/estop` on `/hl/safety/set_estop` and hands the upper body to the freeze controllers in one STRICT switch, retrying until `list_controllers` confirms it. Only `/hl/safety/reset` clears the lock, and only with fresh joint states. The mission manager halts the tree, cancels the running skill, ends `FAILED` ("E-stop engaged") and rejects new goals while the lock holds. A watchdog engages the stop when `/joint_states` stalls for 1.5 s or the controller set is unsafe | `test_estop_during_pick.py`, three runs ([run 1](../gates/evidence/safety/estop_during_pick_run1.json), [2](../gates/evidence/safety/estop_during_pick_run2.json), [3](../gates/evidence/safety/estop_during_pick_run3.json)): an E-stop while the box rises freezes the arms within 0.07 s of simulation time; the arms then drift at most 0.0027 rad over 2 s, and the box stays held. The stalled-joint-state watchdog engaged within 1.66–1.80 s. `test_watchdog.py` and `test_mission_manager.py` cover the decisions and the mission states | Controlled |
| H11 | Arm poses sag under load and miss their targets | Low default gains: the wrist sags 0.07 rad at kp = 4 N·m/rad | Stiff P1 arm gains (`p1_gains.yaml`) and gravity and load set-points from `pd_setpoint` in the skill server | G1: the worst of 48 placements was 6.38 mm off target ([G1 report](../gates/G1_report.md)). Plans executed without set-points still miss by 1.3–2.1 cm ([MoveIt execution](../gates/evidence/moveit/execution.json)), so every arm skill must use the set-points | Controlled |
| H13 | The simulated grasp assist hides a collision | Once DetachableJoint attaches, DART merges the box into the robot skeleton and ignores box–robot contacts | Attach only after the palms touch the box; MoveIt carries the box as an attached object, so plans keep clear of the body; every KPI record names the grasp mode | 48 of 50 assisted G1 missions placed the box within 6.38 mm with tilt below 0.001° ([G1 report](../gates/G1_report.md)) | Controlled |
| H14 | A forced Gazebo shutdown corrupts trial evidence | Gazebo sometimes ignores SIGINT at the end of a trial | The runner records lean MCAPs that close before shutdown, hashes them, and repeats a seed only after an audit shows the recorder had closed | Three forced shutdowns in the G1 campaign, each repeated with unchanged outcomes ([retry evidence](../gates/evidence/p1/retry.csv)) | Controlled |
| H15 | A controller timeout leaves the box in the air | The loaded trajectory controller does not settle within the deadline above the shelf | The skill server reports failure, and the mission ends `FAILED` with the reason; the box stays held, and no safety stop is needed | Seeds 38 and 43 of the G1 campaign ended `FAILED` ([G1 report](../gates/G1_report.md)); issue #21 tracks the cause | Controlled; cause open in P2 |

**Limit of the T2 watchdog.** In `gz_ros2_control`, the controller manager runs inside the Gazebo step. A stalled controller manager therefore also stops physics, and the HAL keeps holding the last command. The watchdog test simulates the stall by stopping `joint_state_broadcaster`; a real robot needs a hardware-side watchdog, which P5 reviews.

## 3. Four hazards stay open and have an owner

| ID | Hazard | Cause | Planned control | Owner |
|---|---|---|---|---|
| H8 | A leg joint loses its owner and the robot falls | The HAL unpowers an unclaimed joint, which is safe for an arm but not for a standing leg | In P0 and P1 the pelvis is welded, so nothing can fall. P3 adds `hl_safety_controller`, which switches to freeze controllers on divergence | P3, WP3.2 |
| H9 | A policy commands the wrong joint | The policy's joint order differs from ours | Bind every index by name and refuse to start on a mismatch ([policy contract](../policy_contract_wbc_agile_g1.md) §3) | P3, WP3.2 |
| H10 | A policy reacts violently to a misread input | Quaternion order, output scaling or gains differ from training | Offline checks V1–V4 of the policy contract; ramp-in by the safety controller | P3, WP3.2 |
| H12 | The feet slip or the robot tips when standing on the floor | Each foot touches the floor through four 5 mm spheres only | Box or multi-sphere soles; contact tuning (policy contract, gap A3) | P3, WP3.3 |

H6 occurred once during P0: a test option list put the domain setting after the labels, so a test joined a running simulation. Fixing the option order and re-running all simulator tests closed the incident.

## 4. How to update this log

Add a hazard when a design review, a test failure or an incident reveals one. Move it to *Controlled* only with evidence that a reader can re-run. Review the whole log at every gate.
