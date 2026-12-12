# Errors and challenges along the way

Each problem below now has a fix in the repository. In P0, four problems kept the robot from showing or moving as expected; none was a fault in the simulation itself. In P1, collision checks found three geometry conflicts in the new cell before any of them reached the simulator. Each entry gives the symptom, the cause and the fix.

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
