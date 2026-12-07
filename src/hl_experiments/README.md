# hl_experiments

Experiment runners that measure the simulation. P0 provides the performance baseline and an arm demo; later phases add the KPI campaigns.

**Status:** P0: `scripts/perf_baseline.py`, `scripts/arm_demo.py`. **Later:** P1–P2: seeded mission campaigns and KPI reports.

## The arm demo moves the pinned robot

In P0 the pelvis is welded and freeze controllers hold every joint, so the robot does not move by itself. `arm_demo.py` gives the arms to `arms_trajectory_controller` in one STRICT switch. The controller then plays an 11 s motion: reach, spread, wave with the right hand, and back to stand.

```bash
scripts/dev.sh sim headless:=false                                     # terminal 1: Gazebo window
scripts/dev.sh run "ros2 run hl_experiments arm_demo.py --cycles 0"    # terminal 2: until Ctrl-C
```

At the end, or on Ctrl-C, the script hands the arms back to `arms_freeze_controller`. The two commands can start in either order: the demo waits for the simulation and ends when the simulation stops. Forward kinematics keeps the hands at least 0.3 m above the table and 0.15 m from the head.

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

See [architecture.md §10](../../docs/architecture.md#10-observability-data-and-experiments) and the [roadmap](../../docs/roadmap.md).
