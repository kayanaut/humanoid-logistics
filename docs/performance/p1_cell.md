# P1 cell: the laptop still runs the simulation in real time

The seeded P1 cell runs at a real-time factor of 0.99 with the camera and the LiDAR on, the same as the P0 cell. With the Foxglove bridge and MCAP recording added, it runs at 0.94. Both clear the Gate 0 threshold of 0.8, so the sensor rates of the P0 baseline stay: 15 Hz camera, 10 Hz LiDAR.

**Why this note exists.** WP1.1 replaces the P0 cell with a seeded cell: a larger table, a truck shelf with walls, and a box with five textured faces. The issue asks for a fresh real-time-factor check on the reference laptop ([p0_baseline.md](p0_baseline.md) §1 describes the machine).

## The measurement repeats the P0 method on seed 7

`hl_experiments/scripts/perf_baseline.py` ran each configuration in its own ROS domain and Gazebo partition. It measured 60 simulated seconds after a 10 s warm-up, on 2026-12-11.

| Configuration | Real-time factor | Slowest 1 s | HAL write / read [Hz] | Camera / depth / LiDAR [Hz] | CPU all / Gazebo [% core] | RAM all / Gazebo [GB] |
|---|---:|---:|---|---|---|---|
| camera + LiDAR, headless (`p1_camera_lidar_500`) | **0.99** | 0.97 | 1000 / 500 | 15 / 15 / 10 | 290 / 189 | 1.23 / 0.94 |
| the same with Foxglove bridge and MCAP recording (`p1_camera_lidar_500_observed`) | **0.94** | 0.83 | 1000 / 500 | 15 / 15 / 10 | 475 / 239 | 1.48 / 0.94 |
| P0 cell, camera + LiDAR, headless (2026-12-07, for comparison) | 0.99 | 0.97 | 1000 / 500 | 15 / 15 / 10 | 243 / 199 | 1.21 / 0.98 |

The first P1 run overlapped with a CPU-heavy analysis script and gave 0.96. The table shows the repeat without that load. The raw results are in [p1_cell.json](p1_cell.json).

## Recording costs 22 MB per simulated second

The full MCAP profile grew by 22 MB per simulated second, against 20 MB in P0. A 50-trial campaign of 60 s trials would therefore need about 66 GB. Campaign trials must record a lean profile without raw images and point clouds (WP1.7).

## Reproduce

```bash
scripts/dev.sh run "ros2 run hl_experiments perf_baseline.py \
  --configs p1_camera_lidar_500 p1_camera_lidar_500_observed --json build/perf/p1_cell.json"
```
