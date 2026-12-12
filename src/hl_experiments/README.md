# hl_experiments

Experiment runners that measure the simulation. P0 provides the performance baseline and an arm demo; P1 adds the grasp spike and seeded mission campaign.

Use [the P1 comparison procedure](../../docs/performance/p1_campaign_speedup.md) for frozen runs, CPU-only replays, and Slurm arrays. See [the G1 report](../../docs/gates/G1_report.md) for the measured results.

`scripts/run_p1_campaign.py` launches one isolated seeded mission at a time, records the lean MCAP profile, and saves campaign CSV/JSON plus the KPI logger's automatic Markdown/JSON report. `scripts/squeeze_spike.py` measures physics-only and assisted lift trials, including lift, slip, tilt and joint effort.

## Campaign reports keep one result per seed

`scripts/p1_report.py` combines the verified trials and reports the median of the per-seed fiducial medians. The success denominator includes every requested seed. The throughput numerator includes only complete records.

`scripts/audit_p1.py` independently reads each MCAP, hashes it and checks the recorded outcome. `scripts/reconcile_p1.py` accepts audited retries only after a forced Gazebo shutdown. Any change in mission or safety outcome invalidates that retry.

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

See [architecture.md §10](../../docs/architecture.md#10-observability-data-and-experiments) and the [roadmap](../../docs/roadmap.md).
