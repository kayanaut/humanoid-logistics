# hl_bringup

`launch/sim.launch.py` starts the seeded Gazebo cell, G1, controllers, bridge and optional Foxglove/recording. `launch/p1.launch.py` adds MoveIt, perception, manipulation, safety, mission orchestration and KPI logging for a complete P1 mission.

**Status:** P0 and P1 pinned bring-up implemented. The `planar` mode remains planned for P2.

## One launch file starts the whole simulation

```bash
ros2 launch hl_bringup sim.launch.py                    # Gazebo GUI, Foxglove bridge on ws://127.0.0.1:8765
ros2 launch hl_bringup sim.launch.py headless:=true     # server only, EGL rendering
ros2 launch hl_bringup sim.launch.py record:=true record_label:=demo  # also record an MCAP trial
```

The launch runs in this order: Gazebo, then the robot spawn, then the controller spawners. The joint-state and IMU broadcasters come first, then the initial controller set of the mode as one group, then the inactive controllers. `robot_state_publisher`, the bridge, the static TF and Foxglove start alongside.

The launch starts `gz sim` directly, not through `ros_gz_sim`'s shell wrapper. The wrapper's shell does not forward Ctrl-C, which left orphaned Gazebo servers behind.

| Argument | Default | Meaning |
|---|---|---|
| `locomotion_mode` | `pinned` | the only mode in P0 |
| `world` | `hl_gazebo/worlds/cell.sdf` | world file |
| `headless` | `false` | server only, with headless (EGL) rendering |
| `camera`, `lidar` | `true` | enable the head camera and the LiDAR |
| `camera_rate`, `lidar_rate` | 15, 10 Hz | sensor rates |
| `armature` | `true` | rotor armature in the link inertias |
| `pelvis_height` | empty | weld height [m]; empty uses `hl_description/config/postures.yaml` |
| `cm_rate` | 500 Hz | `controller_manager` update rate |
| `foxglove` | `true` | start `foxglove_bridge` (`hl_monitoring`) |
| `record`, `record_label` | `false`, `sim` | record an MCAP trial with `hl_monitoring/scripts/record_trial.py` |

The P1 entry point accepts `seed`, `grasp_mode` (`assisted` or `physics`), `object_source` (`sim_ground_truth` or `fiducial`), `record_profile` and `kpi_output`. See `launch/p1.launch.py` and `scripts/run_p1_campaign.py` for repeatable missions.

## Three simulator tests produce the G0 evidence

The tests carry the ctest label `simulator` and need the GPU container. Each runs in its own ROS domain and Gazebo partition, so they never see another simulation.

```bash
scripts/dev.sh sim-test hl_bringup
```

| Test | What it proves | Evidence in `build/hl_bringup/evidence/` |
|---|---|---|
| `test_pd_step_response.py` | each of the 29 joints follows a step through the HAL as the predicted second-order response, with gravity sag | `step_response/report.md`, `results.json`, one CSV per joint |
| `test_controller_ownership_runtime.py` | every joint has one owner; a refused double activation changes nothing; the arms swap bumplessly to the trajectory controller and back, and execute a trajectory | `ownership/report.json` |
| `test_mcap_roundtrip.py` | a 12 s trial with camera and LiDAR is recorded as MCAP, read back completely and replayed into another domain | `mcap_roundtrip/summary.json`, `bag_info.txt` |

The step test predicts each joint's response from the URDF: joint-space inertia, the PD gains and the gravity torque at the hold pose. A joint passes when its final value, rise time, overshoot, settling time and peak torque match the prediction within the tolerances in the test.

See [architecture.md §11](../../docs/architecture.md#11-ros-2-package-layout) and the [roadmap](../../docs/roadmap.md).
