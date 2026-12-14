# Errors and challenges along the way

Each problem below now has a fix in the repository. In P0, four problems kept the robot from showing or moving as expected; none was a fault in the simulation itself. In P1, collision checks found three geometry conflicts in the new cell before any of them reached the simulator. The P1 closeout found four more problems in its tests and contact sweeps. Each entry gives the symptom, the cause and the fix.

## Foxglove drew the legs sticking out, because it loads STL meshes Y-up

- **Symptom.** On 2026-12-07 the 3D panel showed the thighs and shins sticking out from the hips. The TF frames hung straight down, and RViz drew the same robot correctly.
- **Cause.** Foxglove 3.7 turns every STL mesh 90° about its X axis unless the scene sets `meshUpAxis` to `z_up`. ROS meshes are Z-up, so each mesh sat 90° off its link; the long, straight legs showed it most. Only COLLADA meshes keep their own up axis.
- **Fix.** `src/hl_monitoring/layouts/engineering_v0.json` sets `"meshUpAxis": "z_up"` in the 3D panel, and `test_3d_panels_load_meshes_z_up` guards it. A layout imported before the fix keeps the old setting, so import it again or set **Scene → Mesh up axis** to **Z-up**.

## The Foxglove snap got no WebGL, so the app now runs from the .deb package

- **Symptom.** The 3D panel reported "Error creating WebGL context", and the app warned that hardware acceleration was off.
- **Cause.** The snap is deprecated, and its sandbox found no usable GPU visual on this laptop ("Invalid visual ID requested").
- **Fix.** The [runbook](runbooks/dev_environment.md#4-foxglove-shows-the-live-simulation) installs the `.deb` package from get.foxglove.dev, which renders on the GPU.

## Empty panels meant that no simulation was running

- **Symptom.** Every panel stayed empty, and the app reported that its connection to `ws://127.0.0.1:8765` failed.
- **Cause.** The Foxglove bridge starts only with the simulation, and none was running.
- **Fix.** Start `scripts/dev.sh sim` before connecting. `check_foxglove_bridge.py` tests the bridge without the app.

## The robot stood still, because P0 controllers only hold a pose

- **Symptom.** The pinned robot never moved in the Gazebo window or in Foxglove.
- **Cause.** P0 activates only freeze controllers, which hold the stand posture; nothing commanded motion.
- **Fix.** `hl_experiments/scripts/arm_demo.py` swaps the arms to the trajectory controller and plays a spread and wave motion. It waits for the simulation and ends cleanly when the simulation stops.

## P1: the stand posture put the hands into the new table

- **Symptom.** A coal distance check of the seeded cell found the hands 6 cm inside the table top for a 0.75 m table.
- **Cause.** In `stand`, the hands rest in front of the hips at 0.70 m, and the P1 table starts 0.15 m in front of the pelvis.
- **Fix.** The P1 cell spawns the robot in a new posture `home`, with the hands raised beside the table (`robot_posture` in `config/p1_cell.yaml`). `test_cell_clearance.py` keeps the arms 5 cm or more from cell, box and body over 50 seeds.

## P1: the checked shelf envelope clears the arms during pick and place

- **Symptom.** The first shelf blocked a wrist approach and pushed an elbow into the deck.
- **Cause.** Its side wall crossed the wrist path, while the initial deck height reduced place reach.
- **Fix.** The table and shelf now meet at x = 0.34 m and share a 0.75 m deck. The shelf stays open at the table-facing edge. Boxes sample x = 0.30–0.325 m, y = ±0.05 m, and yaw = ±12°.

The palms contact 0.06 m above each box centre. The slot centre sits 0.04 m inside the shelf, and the box keeps its pickup yaw. The 20-seed assisted IK and cell-clearance checks pass.

## P1: fiducial missions lost the scenario or estimated a quarter-turn yaw

- **Symptom.** Some missions reported an unavailable slot pose; an early fiducial estimate was about 90° off in yaw, and other images were dropped because their timestamps were slightly ahead of bridged TF.
- **Cause.** The mission manager accepted any parsed YAML node as a ready scenario, the KPI logger used volatile QoS for a transient-local scenario record, and Gazebo's top-face marker texture is quarter-turned relative to OpenCV's marker frame. The camera images and bridged TF also have small timestamp skew in this stationary cell.
- **Fix.** The manager validates the map and four-element slot pose when it receives the record; scenario consumers request transient-local QoS. The top marker transform includes the measured −90° texture correction, and the stationary P1 source uses the latest camera transform. A complete assisted fiducial smoke measured 4.5 mm median position error and 0.15° median yaw error.

## P1: campaign shutdown interrupted every ROS node twice

- **Symptom.** Missions completed, but shutdown left Python executor traces and the recorder exited with an error.
- **Cause.** The campaign runner signalled the launch process group. `ros2 launch` then forwarded another SIGINT to each managed process while its cleanup handler was running.
- **Fix.** Campaign runners now signal only the `ros2 launch` parent and let it stop its children. The perception node also suppresses the known executor wake-up race after ROS shutdown; other runtime errors remain visible.

## P1: the arm demo's forward reach swept through the box

- **Symptom.** The P0 demo's reach pose and its return to `stand` crossed the box and the table in the P1 cell.
- **Cause.** The demo assumed the open P0 cell, with the table 0.75 m away.
- **Fix.** The demo now starts and ends at the current pose and drops the forward reach. `test_arm_demo.py` checks every pose and the joint paths between them.

## P1 closeout: a 4 cm physics squeeze pushed the elbows into the torso

- **Symptom.** Seven of eight physics-only picks on seeds 0–3 found no squeeze plan. Self-clearance reached at most 3 mm against the required 5 mm.
- **Cause.** The default squeeze of 0.04 m drove both palms 4 cm into the box. With the waist fixed, the elbows then reached the torso.
- **Fix.** `hl_manipulation/contact.py` freezes a 0.01 m squeeze and a free palm roll as the fallback plan. `test_contact_parameters.py` replays the planner on 20 seeds with 5 mm clearance.

## P1 closeout: an empty Pick goal sometimes found no ground-truth box pose

- **Symptom.** In parallel physics runs, one pick in eight ended with "ground truth unavailable for an empty Pick goal".
- **Cause.** The skill server waited for the scenario and the joint states, but not for the first box pose from Gazebo. Under load, the goal arrived first.
- **Fix.** `manipulation_server.py` now also waits for the box pose before it plans. The later sweeps showed no repeat.

## P1 closeout: the missing-detection test passed on a cached detection

- **Symptom.** The first run of `test_mission_manager.py` case 9 reached SUCCEEDED, although the mock had stopped publishing objects.
- **Cause.** The mission manager keeps a detection for 1 s, and the mock's last message was still fresh.
- **Fix.** The mock stops detections, and the test waits 0.5 s before it sends the goal. The case now ends FAILED with "no fresh object detection".

## P1 closeout: palm friction tags never reached the lumped palm pads

- **Symptom.** A `<gazebo reference="*_rubber_hand">` block with `mu1` and `mu2` left the generated SDF unchanged.
- **Cause.** The URDF-to-SDF step merges each rubber hand into its wrist link, together with the palm pad collision. The tags still name the removed link, so the converter drops them.
- **Fix.** None is needed for G1. DART combines friction with the minimum, and the pads keep the default μ = 1.0, above the box range of 0.4–0.6. The box μ therefore sets the grip, as `p1_contact_tuning.md` records.
