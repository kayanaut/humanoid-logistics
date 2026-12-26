# hl_bringup

`launch/sim.launch.py` starts the seeded Gazebo cell, G1, controllers, bridge and optional Foxglove/recording. `launch/p1.launch.py` adds MoveIt, perception, manipulation, safety, mission orchestration and KPI logging for a complete P1 mission. `launch/p2.launch.py` runs the same stack in the warehouse, on the planar base, with the delivery mission.

**Status:** `pinned` and `planar` keep their launch defaults. `launch/p3.launch.py` adds `dynamic`,
the walking mode. Its defaults start a flat world without sensors; the Gate 3 runner turns on the
LiDAR, Nav2 and AMCL.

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
| `locomotion_mode` | `pinned` | `pinned` welds the robot to the world; `planar` puts it on the virtual base |
| `base_pose` | empty | `"x y yaw"` [m, rad], where the robot stands or starts; empty uses the start pose of the scenario |
| `world` | `hl_gazebo/worlds/cell.sdf` | world file |
| `headless` | `false` | server only, with headless (EGL) rendering |
| `camera`, `lidar` | `true` | enable the head camera and the LiDAR |
| `camera_rate`, `lidar_rate` | 15, 10 Hz | sensor rates |
| `armature` | `true` | rotor armature in the link inertias |
| `pelvis_height` | empty | weld height [m]; empty uses `hl_description/config/postures.yaml` |
| `cm_rate` | 500 Hz | `controller_manager` update rate |
| `payload_mass` | 0 kg | box fixed in the hands; needs `posture:=carry` or `carry_close`, which also loads the stiff arm gains |
| `payload_hands` | `both` | `right` puts this box on the right wrist only |
| `foxglove` | `true` | start `foxglove_bridge` (`hl_monitoring`) |
| `record`, `record_label` | `false`, `sim` | record an MCAP trial with `hl_monitoring/scripts/record_trial.py` |

The P1 entry point accepts `seed`, `grasp_mode` (`assisted` or `physics`), `object_source` (`sim_ground_truth` or `fiducial`), `record_profile` and `kpi_output`. See `launch/p1.launch.py` and `scripts/run_p1_campaign.py` for repeatable missions.

Two P1 arguments serve experiments. `arm_gains` (`p1` or `default`) selects the arm PD gains for both grasp modes; `p1` loads the stiff gains in `config/p1_gains.yaml`. `manipulation_params` names a parameter YAML that overrides the skill server's defaults, and the campaign runner passes it with `--launch-arg manipulation_params:=PATH`.

## One command delivers a box

```bash
ros2 launch hl_bringup p2.launch.py seed:=3 object_source:=fiducial          # terminal 1
ros2 action send_goal /hl/mission/execute hl_msgs/action/ExecuteMission \
  "{mission_id: demo, object_source: fiducial}"                              # terminal 2
```

`p2.launch.py` only sets other defaults for `p1.launch.py`: the scenario, the locomotion mode, the mission tree, the lift height and the recording profile. Every argument of the P1 stack works with both.

## The P3 pilot runs as a separate opt-in launch

```bash
ros2 run hl_experiments run_p3_pilot.py --trials 3 --output data/p3/pilot
```

The runner starts `p3.launch.py` in a fresh ROS domain and Gazebo partition for each trial. The
launch uses the floating model, neutral arms, flat ground, and `camera:=false lidar:=false`. It
holds the pelvis with a detachable support through the policy ramp. The command sequence releases
the support, stands unsupported for 30 s, walks 5 m at 0.25 m/s, and stops.

The MuJoCo reference sequence is reusable:

```bash
ros2 run hl_experiments p3_command_sequence.py --profile reference --direct-cmd-vel \
  --enable-nvidia-policy --output data/p3/reference/commands.csv \
  --ros-args -p use_sim_time:=true
```

Three arguments make the delivery harder: `obstacles:=2`, `lighting:=varied` (the default here) and `fault:=NAME`. The [hl_gazebo README](../hl_gazebo/README.md) explains them and lists the faults.

## Six simulator tests produce the evidence of the gates

The tests carry the ctest label `simulator` and need the GPU container. Each runs in its own ROS domain and Gazebo partition, so they never see another simulation.

```bash
scripts/dev.sh sim-test hl_bringup
```

| Test | What it proves | Evidence in `build/hl_bringup/evidence/` |
|---|---|---|
| `test_pd_step_response.py` | each of the 29 joints follows a step through the HAL as the predicted second-order response, with gravity sag | `step_response/report.md`, `results.json`, one CSV per joint |
| `test_controller_ownership_runtime.py` | every joint has one owner; a refused double activation changes nothing; the arms swap bumplessly to the trajectory controller and back, and execute a trajectory | `ownership/report.json` |
| `test_mcap_roundtrip.py` | a 12 s trial with camera and LiDAR is recorded as MCAP, read back completely and replayed into another domain | `mcap_roundtrip/summary.json`, `bag_info.txt` |
| `test_estop_during_pick.py` | an E-stop during the lift freezes the arms within 0.1 s, holds them within 0.02 rad and pauses the mission; after a reset nothing moves, and after a resume the Pick finishes; stale joint states engage the watchdog | `safety/estop_during_pick.json` |
| `test_planar_base.py` | the base keeps its speed limits, brakes when commands end, and stops on an E-stop with and without the box; after a reset and a resume the robot delivers the box; every one of the 32 joints has one owner | `safety/planar_base.json` |
| `test_moveit_execution.py` | OMPL moves to each named state and one Pilz LIN per arm execute through the trajectory controller, with one owner per joint throughout | `moveit/execution.json` |

The step test predicts each joint's response from the URDF: joint-space inertia, the PD gains and the gravity torque at the hold pose. A joint passes when its final value, rise time, overshoot, settling time and peak torque match the prediction within the tolerances in the test.

See [architecture.md §11](../../docs/architecture.md#11-ros-2-package-layout) and the [roadmap](../../docs/roadmap.md).
