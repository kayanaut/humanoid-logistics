# hl_experiments

Experiment runners that measure the simulation. P0 provides the performance baseline and an arm demo; P1 adds the grasp spike and seeded mission campaign; P2 adds delivery campaigns and the parking sweep.

Use [the P1 comparison procedure](../../docs/performance/p1_campaign_speedup.md) for frozen runs, CPU-only replays, and Slurm arrays. See [the Gate 1 report](../../docs/gates/G1_report.md) for the measured results.

`scripts/run_p1_campaign.py` launches one isolated seeded mission at a time, records the lean MCAP profile, and saves campaign CSV/JSON plus the KPI logger's automatic Markdown/JSON report. `scripts/squeeze_spike.py` measures physics-only and assisted lift trials, including lift, slip, tilt and joint effort.

## The same tools run stationary missions and deliveries

`--mission stationary` (the default) runs the P1 cell; `--mission delivery` runs the warehouse on the planar base. The option exists in `freeze_p1_snapshot.py`, `run_p1_local_array.py` and `run_p1_campaign.py`. A delivery also records the parking errors and the duration of every step.

```bash
python3 scripts/freeze_p1_snapshot.py --mission delivery --output-dir build/snap --seeds 0-19
python3 scripts/run_p1_local_array.py --mission delivery --seeds 0-19 --workers 2 \
  --output build/runs/delivery --snapshot-manifest build/snap/baseline_snapshot.json
```

`scripts/navigation_report.py` reads the recordings of a delivery campaign. It writes one row per walk with the path, the speed and the smallest clearance, and it can draw all tracks on a floor plan.

## A fault campaign breaks one thing per delivery

```bash
cd "$(scripts/campaign_tree.sh my_faults)"
python3 scripts/run_fault_campaign.py            # 60 deliveries; results in build/runs/faults
```

The faults and the expected ends stand in [`hl_gazebo/faults.py`](../hl_gazebo/hl_gazebo/faults.py). A trial counts as expected only if the fault really happened and the mission ended with the expected code. The trial rows carry the columns `fault`, `as_expected`, `failure_code` and `recoveries`.

`scripts/parking_sweep.py` places the robot beside its ideal parking position and plans picks or placements there, without Gazebo. The [parking tolerance](../../docs/performance/p2_parking_tolerance.md) reports the results.

## Campaign reports keep one result per seed

`scripts/p1_report.py` combines the verified trials and reports the median of the per-seed fiducial medians. The success denominator includes every requested seed. The throughput numerator includes only complete records.

`scripts/audit_p1.py` independently reads each MCAP, hashes it and checks the recorded outcome. `scripts/reconcile_p1.py` accepts audited retries only after a forced Gazebo shutdown. Any change in mission or safety outcome invalidates that retry.

Each row records the mission time in simulation time (`mission_sim_s`) and wall time (`mission_cycle_s`), plus the real-time factor. A forced Gazebo shutdown has its own column and does not change the mission result. The [P2 baseline](../../docs/performance/p2_baseline.md) uses these columns.

## Campaigns run from a copied tree

`scripts/campaign_tree.sh NAME` copies the working tree to `build/campaigns/NAME` and builds it there. The original tree stays free for edits while a campaign runs.

## The network study impairs the link between two containers

`scripts/p5_network_study.py run` starts an operator container and a robot container on a private network, and impairs that link with `tc netem`. The robot side runs the real velocity gate, safety supervisor and Foxglove bridge, with a stub for the controllers. It needs no GPU and no simulator, and the [network report](../../docs/performance/p5_network.md) gives the results.

```bash
python3 src/hl_experiments/scripts/p5_network_study.py run --output build/netstudy
```

## The arm demo moves the pinned robot

The pelvis is welded and freeze controllers hold every joint, so the robot does not move by itself. `arm_demo.py` gives the upper body to `upper_body_trajectory_controller` in one STRICT switch. The controller then plays a 9.5 s motion: spread the arms, wave with the right hand, and return to the start pose.

```bash
scripts/dev.sh sim headless:=false                                     # terminal 1: Gazebo window
scripts/dev.sh run "ros2 run hl_experiments arm_demo.py --cycles 0"    # terminal 2: until Ctrl-C
```

At the end, or on Ctrl-C, the script hands the upper body back to the freeze controllers. The two commands can start in either order: the demo waits for the simulation and ends when the simulation stops. In the P1 cell, the motion keeps the arms 4 cm or more from table, shelf, box and body (`test/test_arm_demo.py`, 20 seeds).

## The performance baseline measures one configuration per run

```bash
ros2 run hl_experiments perf_baseline.py --duration 60 --warmup 10 \
  --json build/perf/p0_baseline.json --table build/perf/p0_baseline_table.md
```

The script starts `hl_bringup/sim.launch.py` once per configuration, each in its own ROS domain and Gazebo partition. After `--warmup` simulated seconds, it measures for `--duration` simulated seconds:

- the real-time factor, as simulated time per wall-clock second, and its 1 s minimum;
- the HAL `write()` and `read()` rates;
- the rates of the camera, depth, LiDAR, joint-state and IMU topics, counted with reliable raw subscriptions;
- the CPU load and memory of the Gazebo server and of the whole run, and the GPU load and memory.

The configurations cover the sensors (none, camera, LiDAR, both), the `controller_manager` rate (500 or 1000 Hz), the Gazebo GUI, and Foxglove with MCAP recording. `--configs` selects some of them, and `--update` replaces only those runs in an existing `--json` file.

The results and their interpretation are in [docs/performance/p0_baseline.md](../../docs/performance/p0_baseline.md).

## P3 runs walking, alignment, and station navigation campaigns

`run_p3_pilot.py` records the supported-ramp, unsupported-stand, walk, and stop trial. The
`velocity_step` and `velocity_ramp` profiles measure command tracking, and `sideways_step` finds the smallest sideways command that moves the robot. `run_p3_sweep.py` runs the
one-factor alignment matrix, while `run_p3_navigation.py --mission` sends the no-box station BT.
Run separate course and station campaigns, then combine their evidence with `summarize_p3_g3.py`.

`run_p3_payload_sweep.py` walks the `envelope` profile with a box of growing mass, for the
[P4 payload measurement](../../docs/performance/p4_payload.md). Pass launch arguments as
`NAME=VALUE`: `ros2 launch` silently ignores a name it does not know.

`p4_approach_trials.py` parks the walking robot from 10 start poses against the ground-truth pose, for the
[approach report](../../docs/performance/p4_approach.md). It needs a running `p3.launch.py` with
`state_estimator:=ground_truth`, and `locomotion_server.py` with `walking:=true`. The `pulse_step` profile measures how far one short command moves the robot.

`p4_stop_trials.py` measures how far the robot travels after its command goes to zero, for the
[stopping report](../../docs/performance/p4_stopping.md). It needs only `p3.launch.py` with
`state_estimator:=ground_truth`; `payload_mass` and `payload_hands` set the load.

`run_p4_delivery.py` runs the Gate 4 campaign: one delivery per seed, two at a time, with AMCL, the EKF and the camera. It runs no seed twice and writes `summary.json`; `--grasp-mode physics` switches the grasp assist off.

```bash
cd "$(scripts/campaign_tree.sh g4)"
P1_CPU_QUOTA=16 scripts/dev.sh sim-run \
  "source install/setup.bash && ros2 run hl_experiments run_p4_delivery.py --output build/g4"
```

`summarize_p4_g4.py` turns that output into one CSV row per seed, with the hash of each recording, beside the planar baseline. The [Gate 4 report](../../docs/gates/G4_report.md) holds the results.

```bash
python3 src/hl_experiments/scripts/summarize_p4_g4.py build/campaigns/g4/build/g4 \
  --output docs/gates/evidence/p4
```

`p4_delivery_trial.py` releases the start support, sends one delivery mission and writes a JSON report, for the
[walking delivery](../../docs/performance/p4_delivery.md). Run it next to this launch:

```bash
ros2 launch hl_bringup sim.launch.py headless:=true locomotion_mode:=dynamic \
  state_estimator:=ground_truth scenario:=p4_warehouse seed:=0 mission_stack:=true \
  mission:=deliver_box navigation:=true navigation_shaping:=true localization:=none \
  navigation_params:=$(ros2 pkg prefix hl_navigation)/share/hl_navigation/config/nav2_p3.yaml \
  camera:=false lift_m:=0.14 object_source:=sim_ground_truth
ros2 run hl_experiments p4_delivery_trial.py --output data/p4/delivery.json \
  --ros-args -p use_sim_time:=true
```

```bash
ros2 run hl_experiments run_p3_pilot.py --trials 3 --output data/p3/pilot
# Add --slurm-queue-s SECONDS when a measured Slurm queue delay is available.
ros2 run hl_experiments run_p3_sweep.py \
  --matrix $(ros2 pkg prefix hl_experiments)/share/hl_experiments/config/p3_alignment.yaml
ros2 run hl_experiments run_p3_navigation.py --trials 20 --output data/p3/g3/course
ros2 run hl_experiments run_p3_navigation.py --mission --trials 20 \
  --output data/p3/g3/stations
ros2 run hl_experiments summarize_p3_g3.py \
  --course-campaign data/p3/g3/course/campaign.json \
  --station-campaign data/p3/g3/stations/campaign.json \
  --output data/p3/g3/g3.json
```

The host cannot currently build or run the P3 policy stack. The runners save evidence when a
compatible Gazebo Harmonic host and policy dependencies are available.

See [architecture.md §10](../../docs/architecture.md#10-observability-data-and-experiments) and the [roadmap](../../docs/roadmap.md).
