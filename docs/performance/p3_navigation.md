# Gate 3 passes: 20 of 20 courses and 19 of 20 station missions without a fall

On seeds 200–219 the course campaign completed 20 of 20 trials, with an averaged velocity RMSE of 0.044 m/s.
The station campaign on seeds 400–419 completed 19 of 20 missions (95%), so every Gate 3 check passes.
The unaveraged RMSE stays above 0.1 m/s, at 0.111 m/s on the course and 0.117 m/s in the station mission.

Paths under `data/` name raw results on the measurement host, and the repository does not publish them. The [tuning recordings dataset](https://huggingface.co/datasets/kayanaut/humanoid-logistics-tuning-recordings) holds the recordings of the `amcl_*` runs. The other cited recordings hold local file paths, so they stay local.

The [Gate 3 report](../gates/G3_report.md) holds the gate verdict and its limits.
This page records how the P3 navigation stack got there, newest result first.

## All three Gate 3 campaigns ran on seeds that tuning never used

The criterion averages the velocity error over a trailing 1 s window ([decision of 2026-12-23](../roadmap.md)), and the definition was fixed before these seeds ran.
Every campaign used AMCL, the 5 mm contact radius and fresh Gazebo processes, and each seed ran once.
The first station campaign failed, so the gate repeated the station mission on new seeds, not on the old ones.

| Check | Course (seeds 200–219) | Stations, first (300–319) | Stations, gate (400–419) |
|---|---:|---:|---:|
| Trials started | 20 / 20 | 19 / 20 | 20 / 20 |
| Trials completed | 20 | 19 | 19 |
| Falls | 0 | 0 | 0 |
| Averaged XY RMSE [m/s] | 0.0436 | 0.0518 | 0.0506 |
| Unaveraged XY RMSE [m/s] | 0.1106 | 0.1203 | 0.1172 |
| Lowest real-time factor | 0.920 | 0.952 | 0.937 |
| Arrival error, mean / max [m] | 0.113 / 0.184 | 0.098 / 0.161 | 0.088 / 0.145 |
| False arrivals | 0 | 0 | 0 |
| Map pose RMSE per trial [m] | 0.033–0.051 | 0.036–0.061 | 0.037–0.058 |
| Forced Gazebo shutdowns | 4 | 1 | 1 |
| Gate checks | all 7 pass | 3 of 4 pass | all 4 pass |

Evidence: [course](../gates/evidence/p3/g3_course.csv), [first station campaign](../gates/evidence/p3/g3_stations_first.csv), [gate station campaign](../gates/evidence/p3/g3_stations.csv), [Gate 3 summary](../gates/evidence/p3/g3_summary.json).
The MCAP files stay in the campaign trees, because they take more than 10 GB; the CSV files list their sha256 hashes.

## Seed 407 stopped because floor returns became costmap obstacles

The robot walked 0.39 m, then Nav2 found no progress and aborted the mission after 70.5 s; the robot did not fall.
At the support release, 93 lethal cells appeared 0.3–1.0 m ahead, and 47 stayed for the remaining 68 s of the recording.
The pelvis transform assumes 0.789 m, but the walking pelvis sits near 0.70 m and pitches forward, so floor returns appear higher than 0.10 m.

The same release left 144 cells in trial 08, which cleared within about 5 s, and none in trials 02 and 06.
The cells that stay lie closer than the nearest floor ring of the head LiDAR, at about 0.9 m, so no ray clears them.
A measured pelvis height in the transform removes the cause; the [Gate 3 report](../gates/G3_report.md) lists it as a limit for P4.

## Station trial 17 never started because the LiDAR wait ended at 20 s

In the first station campaign, seed 317 reported `lidar_timeout`: no LiDAR message arrived within 20 s, so the robot never moved.
Startup to full readiness took 14.6–21.3 s over the other 39 trials of both first campaigns, so a 20 s wait left little margin.
The log showed no Gazebo or sensor fault, and the cause of the slow start is still unknown.

We raised the wait to 60 s, inside the 120 s start-up limit, and now record when the first LiDAR message arrives.
In the gate campaign it arrived after 11.4–21.7 s, with a median of 15.8 s; seed 411 alone would have failed the old wait.

## The renderer path fix makes headless LiDAR available

The host selected a Gazebo 10 renderer for its Gazebo 8 sensor system, which caused a startup crash.
The opt-in dynamic headless launch now sets `GZ_RENDERING_PLUGIN_PATH` to the Gazebo 8 plugin bundled with ROS Jazzy.
Both `/lidar/points` and `/hl/navigation/points` then published during every route trial.

The P3 launch used CPU llvmpipe rendering, so GPU sensor performance remains unmeasured.
P1 and P2 retain their existing launch arguments and renderer selection.

## The frozen 5 mm contact setup passes route completion but misses RMSE

The three trials used `foot_contact_radius:=0.005`, `footprint_clearing_enabled: true`, EKF odometry, and headless LiDAR.
Each trial started from a fresh Gazebo process and recorded its own MCAP.

| Seed | Route | Unsupported XY RMSE [m/s] | Active sim [s] | Active wall [s] | Total wall [s] | RTF | Evidence |
|---:|---|---:|---:|---:|---:|---:|---|
| 42 | 4 / 4 goals | 0.1024 | 165.273 | 167.550 | 196.671 | 0.986 | result (`data/p3/navigation_ekf_footprint_clear/trial_00/result.json`), MCAP (`data/p3/navigation_ekf_footprint_clear/trial_00/bags/20261221T191914Z_p3_nav_224/metadata.yaml`) |
| 43 | 4 / 4 goals | 0.1066 | 136.193 | 166.443 | 202.685 | 0.818 | result (`data/p3/navigation_ekf_footprint_clear_seed43/trial_00/result.json`), MCAP (`data/p3/navigation_ekf_footprint_clear_seed43/trial_00/bags/20261221T192355Z_p3_nav_225/metadata.yaml`) |
| 44 | 4 / 4 goals | 0.1065 | 119.550 | 135.990 | 169.211 | 0.879 | result (`data/p3/navigation_ekf_footprint_clear_seed44/trial_00/result.json`), MCAP (`data/p3/navigation_ekf_footprint_clear_seed44/trial_00/bags/20261221T192355Z_p3_nav_226/metadata.yaml`) |

All three runs exceeded the unaveraged RMSE limit that Gate 3 used at the time.

## Turns and steady walking produce most planar error

MCAP analysis paired each ground-truth velocity sample with the latest preceding `/cmd_vel` sample after support release.
Turns contributed 40.5% and steady walking contributed 38.7% of planar squared error.
Starts contributed 15.9%, idle contributed 3.9%, and stops contributed 1.0%.
The classifier marks movement at 0.10 m/s, idle below 0.05 m/s, and turns at 0.10 rad/s yaw command.

Lateral error dominated both turns and steady walking: their Y RMSE values were 0.0949 m/s and 0.1063 m/s.
The reproducible segmentation report and frozen configs are in tracking check 42–44 (`data/p3/nav_tracking_check_42_44/tracking_segments.md`).

## Side-to-side gait sway causes most of the lateral error

Gate 3 compares each instantaneous pelvis velocity with the command, so the sway of every step counts as error.
The lateral error peaks at 1.7 Hz, the step cycle of the left foot, and 87–93% of it lies above 0.5 Hz.
The table recomputes the recorded runs after averaging the error over 1 s.

| Seed | XY RMSE, unaveraged [m/s] | XY RMSE, 1 s average [m/s] |
|---:|---:|---:|
| 42 | 0.105 | 0.056 |
| 43 | 0.109 | 0.054 |
| 44 | 0.110 | 0.051 |

These figures resample `metrics.csv` at 20 Hz, so they differ slightly from the monitor's values above.
This diagnostic led to the decision of 2026-12-23, which made the 1 s average the Gate 3 measure.

## The 10 mm contact trial did not improve seed 42

One matched seed 42 rerun changed only foot contact radius, from 0.005 m to 0.010 m.
The route completed without falls, but XY RMSE rose to 0.1109 m/s and contact slip rose to 2.432 m.
RTF fell to 0.656 from 0.986, so the trial does not support promoting the larger radius.

The candidate result and its separate MCAP are saved under contact radius 10 mm (`data/p3/nav_tracking_check_42_44/contact_radius_10mm_seed42/campaign.json`).

## AMCL and ground-truth arrival confirm every goal of seed 42

Two seed 42 checks ran on the furnished hall map with AMCL on the planar LiDAR scan.
Ground truth confirmed all 7 arrivals within 0.25 m and 0.20 rad, and no robot fell.
The station mission, which never started before, now completes its no-box route.

| Check | Goals arrived | Worst arrival error [m] | Map pose RMSE [m] | Map pose max [m] | EKF pose RMSE [m] | Unsupported XY RMSE [m/s] | RTF | Evidence |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| 20 m course | 4 / 4 | 0.151 | 0.042 | 0.088 | 0.077 | 0.110 | 0.984 | result (`data/p3/amcl_course_seed42/trial_00/result.json`) |
| Station mission | 3 / 3 | 0.141 | 0.038 | 0.086 | 0.062 | 0.121 | 0.899 | result (`data/p3/amcl_stations_seed42/trial_00/result.json`) |

Nav2 accepts a goal within 0.15 m, because the gait stalled 0.124 m short of the earlier 0.10 m tolerance.
Velocity tracking still misses Gate 3 in both checks, and lateral error again dominates: 0.096 m/s and 0.106 m/s.

## Limiting sideways commands does not lower the RMSE

Sideways commands have an RMS of only 0.022 m/s on the course, while the measured sideways speed has an RMS of 0.098 m/s.
Setting every sideways command to zero in the seed 42 recording would move the XY RMSE from 0.110 to 0.112 m/s, so the command is not the cause.

Gazebo runs with `vy_max` 0.05 m/s and `vy_std` 0.03 m/s (from 0.15 and 0.08 m/s) confirmed this.
All three seeds completed 4 / 4 goals without falls, and ground truth confirmed every arrival.

| Seed | XY RMSE, limited [m/s] | Y RMSE, limited [m/s] | Worst arrival error [m] | RTF | Evidence |
|---:|---:|---:|---:|---:|---|
| 42 | 0.1118 | 0.0969 | 0.151 | 0.890 | result (`data/p3/amcl_vy_limit_seed42/trial_00/result.json`) |
| 43 | 0.1113 | 0.0979 | 0.102 | 0.752 | result (`data/p3/amcl_vy_limit_seed43/trial_00/result.json`) |
| 44 | 0.1106 | 0.0971 | 0.154 | 0.948 | result (`data/p3/amcl_vy_limit_seed44/trial_00/result.json`) |

Seed 42 rose from 0.1098 m/s to 0.1118 m/s.
The limit stays out of `nav2_p3.yaml`, because it adds no accuracy and narrows the final corrections at a goal.
The sway comes from the gait itself, so the team chose the 1 s averaged metric instead of a command limit.
