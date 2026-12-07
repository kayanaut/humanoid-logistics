# Errors and challenges along the way

Four problems kept the robot from showing or moving as expected during P0, and each now has a fix in the repository. None was a fault in the simulation itself: ROS TF, joint states and meshes were correct throughout. Each entry gives the symptom, the cause and the fix, so that a reader can match a symptom quickly.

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
- **Fix.** `hl_experiments/scripts/arm_demo.py` swaps the arms to the trajectory controller and plays a reach, spread and wave motion. It waits for the simulation and ends cleanly when the simulation stops.
