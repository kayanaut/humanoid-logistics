# Hazard log v0 (P0)

P0 controls the six hazards that the P0 stack can cause, and verifies each in simulation. Six further hazards stay open, because the features that remove them arrive in P1 or P3.

The log covers hazards to the simulated robot, to a future real robot that inherits our controllers, and to the validity of our evidence. Each hazard names its cause, its controls and the evidence that the controls work. The roadmap asks for a safety review at every gate; this version is the input to the G0 review.

**Status values.** *Controlled*: a control exists and a test or measurement shows it working. *Open*: the hazard is known and assigned to a phase.

## 1. Six hazards are controlled and verified in P0

| ID | Hazard | Cause | Controls in place | Evidence | Status |
|---|---|---|---|---|---|
| H1 | Two controllers command one joint | Overlapping controller sets, or a non-strict switch | `ros2_control` exclusive claims; activation sets with one owner per joint; STRICT switches | `test_joint_ownership.py` checks every set statically. `test_controller_ownership_runtime.py` shows that a refused double activation changes nothing | Controlled |
| H2 | A joint jumps when its owner changes | The new controller starts from a stale or different target | Bumpless start of the freeze controller (within 0.1 rad of the previous command); the trajectory controller starts from its last command | The arm swaps moved the joints by at most 1.5 × 10⁻⁶ rad ([report](../gates/evidence/ownership/report.json)) | Controlled |
| H3 | Torque exceeds the actuator limit, or the PD loop goes unstable | High gains on links of low inertia, without rotor armature | The HAL clamps every torque to the URDF limit and counts saturation; armature as rotor inertia keeps kd · dt / M below 0.1 | All 29 joints pass the [step test](../gates/evidence/step_response/report.md) with peak torque below the limit. `test_description.py` checks the stability ratio | Controlled |
| H4 | The simulation runs slower than real time unnoticed | CPU or GPU overload from sensors | `/hl/hal/stats` reports the real-time factor and warns when `controller_manager` falls below 95 % of its rate | Real-time factor 0.99 with camera and LiDAR on ([performance baseline](../performance/p0_baseline.md)) | Controlled |
| H5 | Another machine reaches or commands the simulation | DDS, gz-transport or Foxglove listening on the network | ROS discovery limited to localhost on domain 42; `GZ_IP=127.0.0.1`; Foxglove bridge bound to 127.0.0.1 | Discovery and bridge settings in `docker/compose.yaml`, `docker/Dockerfile` and `foxglove.launch.py` | Controlled for development; review in P5 |
| H6 | Test evidence comes from the wrong simulation | Two simulations share a ROS domain or a Gazebo partition | Each simulator test and each performance run gets its own domain and partition; the launch stops Gazebo cleanly | `hl_bringup/CMakeLists.txt` assigns domains 61–63; the three simulator tests pass in sequence, each on a fresh simulation | Controlled |

## 2. Six hazards stay open and have an owner

| ID | Hazard | Cause | Planned control | Owner |
|---|---|---|---|---|
| H7 | The operator cannot stop the robot | No E-stop and no supervisor exist in P0 | T1 arm freeze and a minimal T2 supervisor with E-stop (architecture §8) | P1, WP1.6 |
| H8 | A leg joint loses its owner and the robot falls | The HAL unpowers an unclaimed joint, which is safe for an arm but not for a standing leg | In P0 the pelvis is welded, so nothing can fall. P3 adds `hl_safety_controller`, which switches to freeze controllers on divergence | P3, WP3.2 |
| H9 | A policy commands the wrong joint | The policy's joint order differs from ours | Bind every index by name and refuse to start on a mismatch ([policy contract](../policy_contract_wbc_agile_g1.md) §3) | P3, WP3.2 |
| H10 | A policy reacts violently to a misread input | Quaternion order, output scaling or gains differ from training | Offline checks V1–V4 of the policy contract; ramp-in by the safety controller | P3, WP3.2 |
| H11 | Arm poses sag under load and miss their targets | Low default gains: the wrist sags 0.07 rad at kp = 4 N·m/rad | Review the arm gains with a payload; trajectory tolerances in MoveIt | P1, WP1.2 |
| H12 | The feet slip or the robot tips when standing on the floor | Each foot touches the floor through four 5 mm spheres only | Box or multi-sphere soles; contact tuning (policy contract, gap A3) | P3, WP3.3 |

H6 occurred once during P0: a test option list put the domain setting after the labels, so a test joined a running simulation. Fixing the option order and re-running all simulator tests closed the incident.

## 3. How to update this log

Add a hazard when a design review, a test failure or an incident reveals one. Move it to *Controlled* only with evidence that a reader can re-run. Review the whole log at every gate.
