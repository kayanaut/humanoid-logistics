# P0 performance baseline: the laptop runs the full simulation in real time

The reference laptop runs the P0 simulation at a real-time factor of 0.99 with the camera and the LiDAR on. That clears the Gate 0 threshold of 0.8 with a wide margin. The sensor rates therefore stay at 15 Hz for the camera and 10 Hz for the LiDAR.

Every headless configuration kept the PD loop at 1000 Hz and `controller_manager` at its set rate of 500 or 1000 Hz. Only the Gazebo GUI caused stalls: its slowest second ran at half of real time. Experiments therefore run headless, and people watch them in Foxglove.

**Why this note exists.** Gate 0 requires a real-time factor of at least 0.8 with all sensors on, on the target hardware (WP0.7). The maintainers chose a laptop with an i7-13700H, an RTX 4050 and 16 GB as the reference hardware on 2026-12-07 (roadmap Q4). This note records the measurement, fixes the sensor rates, and gives later phases a budget.

## 1. The measurement covers eight configurations of 60 simulated seconds each

`hl_experiments/scripts/perf_baseline.py` started the full simulation once per configuration, each in its own ROS domain and Gazebo partition. After a warm-up of 10 simulated seconds, it measured for 60 simulated seconds.

| Item | Value |
|---|---|
| Machine | Intel Core i7-13700H (20 threads), 15.3 GB RAM, NVIDIA RTX 4050 Laptop GPU with 6 GB, driver 580.178.04 |
| Operating conditions | mains power, CPU governor `powersave`, platform profile `balanced`, kernel 7.0.0 |
| Software | `humanoid-logistics/dev:jazzy` image of 2026-12-07 (`docker/versions.lock`): Gazebo Sim 8.15.0 with DART, `gz_ros2_control` 1.2.20, Docker 29.10.1 |
| World and robot | `hl_gazebo/worlds/cell.sdf`; G1 pinned, all 29 joints held by the freeze controllers |
| Physics | DART, 1 ms step; real-time factor target 1.0 |
| Date | 2026-12-07, 15:51–16:07 UTC; the Foxglove-and-MCAP run was repeated at the end, after a launch-argument fix |

The real-time factor is simulated time divided by wall-clock time over the 60 s window. Its 1 s minimum comes from the HAL statistics. Topic rates count messages per simulated second; CPU is in percent of one core, summed over every process of the run.

## 2. Results

| Configuration | Camera | LiDAR | CM [Hz] | Real-time factor | Slowest 1 s | HAL write / read [Hz] | Camera / depth / LiDAR [Hz] | CPU all / Gazebo [% core] | RAM all / Gazebo [GB] |
|---|---|---|---:|---:|---:|---|---|---|---|
| no sensors | off | off | 500 | **1.00** | 0.99 | 1000 / 500 | – | 159 / 135 | 0.51 / 0.29 |
| camera | on | off | 500 | **0.99** | 0.95 | 1000 / 500 | 15 / 15 / – | 207 / 175 | 1.19 / 0.96 |
| LiDAR | off | on | 500 | **1.00** | 0.99 | 1000 / 500 | – / – / 10 | 197 / 167 | 1.18 / 0.96 |
| camera + LiDAR | on | on | 500 | **0.99** | 0.97 | 1000 / 500 | 15 / 15 / 10 | 243 / 199 | 1.21 / 0.98 |
| no sensors, CM 1 kHz | off | off | 1000 | **1.00** | 0.99 | 1000 / 1000 | – | 186 / 156 | 0.51 / 0.29 |
| camera + LiDAR, CM 1 kHz | on | on | 1000 | **0.99** | 0.97 | 1000 / 1000 | 15 / 15 / 10 | 233 / 196 | 1.22 / 0.98 |
| camera + LiDAR, Foxglove bridge and MCAP recording | on | on | 500 | **0.97** | 0.92 | 1000 / 500 | 15 / 15 / 10 | 358 / 213 | 1.48 / 0.98 |
| camera + LiDAR, Gazebo GUI | on | on | 500 | **0.96** | 0.49 | 1008 / 500 | 15 / 15 / 10 | 302 / 254 | 2.37 / 1.10 |

Joint states and IMU messages arrived at 242–258 Hz against a set rate of 250 Hz. The spread comes from counting whole messages per window.

GPU load stayed between 22 % and 39 %, and GPU memory at or below 759 MB. The raw results are in [p0_baseline.json](p0_baseline.json).

## 3. What the results mean

### 3.1 Sensors cost CPU time, not real-time factor

The camera adds about 0.5 of a CPU core and the LiDAR about 0.4; together they add 0.8. Neither lowers the real-time factor below 0.99. The rendering itself runs on the GPU, which never exceeded 39 % load.

### 3.2 A 1 kHz controller manager is affordable, but 500 Hz stays

Raising `controller_manager` to 1 kHz left the real-time factor at 0.99. We keep 500 Hz, because the PD loop already runs at 1 kHz inside the HAL and every planned controller rate divides 500 Hz. The 1 kHz option remains available without a performance penalty.

### 3.3 Observability costs one CPU core and 20 MB per simulated second

The Foxglove bridge and the MCAP recorder together added 1.15 CPU cores and lowered the real-time factor to 0.97. The recording grew by 20 MB per simulated second, so a 60 s trial fills about 1.2 GB. P1 should define a lighter profile for KPI campaigns, for example without the depth stream.

No Foxglove client was connected during this run. A connected client adds serialisation work in the bridge, which this baseline does not cover.

### 3.4 Only the Gazebo GUI causes stalls

With the GUI, the average real-time factor stayed at 0.96, but the slowest second ran at 0.49. The HAL also counted 1008 `write()` calls per simulated second, so some steps did not advance simulated time, which points to GUI stalls. Headless runs showed neither effect, so experiments and demos run headless and use Foxglove for viewing.

### 3.5 Headroom remains for P1

The heaviest headless configuration used about 3.6 of 20 CPU threads, 1.5 GB of RAM and less than 0.4 GB of GPU memory. P1 adds MoveIt, perception and the behaviour tree; these mainly need CPU and fit within the remaining 16 threads.

## 4. Decisions

| Decision | Value | Reason |
|---|---|---|
| Camera rate | 15 Hz, 640 × 480 | real-time factor 0.99 with the LiDAR on; enough for static pick scenes |
| LiDAR rate | 10 Hz, 360 × 32 rays | the MID-360's native rate |
| `controller_manager` rate | 500 Hz | section 3.2 |
| Experiment mode | headless, viewed in Foxglove | section 3.4 |
| Re-measure | at every gate, and after any change to sensors, world or image | the budget shifts with each phase |

## 5. Limits of this baseline

- Each configuration ran once. The spread between runs is unknown; differences below 0.02 in real-time factor are within noise.
- GPU load and memory come from `nvidia-smi` and cover the whole GPU, including the desktop.
- The world holds three objects. The P1 cell, with more objects and a truck mock-up, needs a new measurement.

## 6. Reproduce

```bash
scripts/dev.sh run "ros2 run hl_experiments perf_baseline.py --duration 60 --warmup 10 \
  --json build/perf/p0_baseline.json --table build/perf/p0_baseline_table.md"
```

`--configs <names>` measures selected configurations, and `--update` merges them into an existing JSON file. The GUI configuration opens a Gazebo window on the host display.
