# One command replays a recorded run in Foxglove

`scripts/demo.sh` records one run and opens it in Foxglove. Without an argument it shows a delivery on the simulated moving base (P2) with the Stakeholder layout. With `p3` it shows a walking station mission (P3), and with `p4` a walking delivery (P4), both with the Walking layout.

The replay needs no GPU, because Foxglove plays an MCAP file. We chose this format on 2026-12-14 (question Q7).

## 1. Run the demo

```bash
scripts/demo.sh            # records seed 3 (about 3 minutes), then opens Foxglove
scripts/demo.sh 7          # records seed 7 instead
scripts/demo.sh data/demo/seed_3/.../recording.mcap    # replays an existing recording
scripts/demo.sh p3         # records the walking mission of seed 400 (about 5 minutes), then opens Foxglove
scripts/demo.sh p3 7       # records seed 7 instead
scripts/demo.sh p4         # records the walking delivery of seed 839 (8 to 11 minutes), then opens Foxglove
scripts/demo.sh p4 7       # records seed 7 instead
```

The recording lands in `data/demo/seed_<N>/` (`p3_seed_<N>/` and `p4_seed_<N>/` for P3 and P4), which git ignores. A delivery of 90 s of simulated time takes about 100 MB, a walking mission of 77 s about 280 MB, and a walking delivery of 198 s about 500 MB. Install Foxglove first ([development environment, §4](dev_environment.md)).

Foxglove opens the recording. Import the layout once: **Layouts**, then **Import from file**, then `stakeholder_v1.json` (P2) or `walking_v1.json` (P3 and P4) from `src/hl_monitoring/layouts/`. Press play, and set the speed to 4× for the delivery or 2× for the walk.

## 2. The Stakeholder layout answers four questions

| Panel | Question it answers | Source |
|---|---|---|
| 3D view | Where is the robot, and what does it avoid? | robot model, `/map`, `/plan`, LiDAR cloud without the robot |
| Camera image | What does the robot see? | `/head_camera/color/image_raw` |
| Mission progress and steps | Which step runs, and how far is the mission? | `/hl/mission/status` |
| Mission KPIs and events | How many boxes arrived, how fast, and what failed? | `/diagnostics` (status "Mission KPIs"), `/hl/events` |

The KPI table shows the locomotion mode (the label `planar base (L1)`), the grasp mode, the number of delivered boxes, the median and the 90th percentile of the mission time, the last mission and the failure codes. `kpi_logger.py` publishes it once per second, so a recording holds the table at every moment.

## 3. The Walking layout answers five questions

The P3 walking mission runs with the head camera on and in a lit copy of the hall (`worlds/p3_demo.sdf`). The gate world `p3_flat.sdf` has no light and a plain floor, so its camera image is flat grey. The demo world adds a light and a 1 m checker floor. The LiDAR sees geometry only, and a test checks that the two worlds differ by nothing else.

The 3D view draws the robot model, because `demo.sh` sets `ROS_PACKAGE_PATH` for Foxglove. If Foxglove already runs without it, close Foxglove first.

The G1's head camera looks down at the floor ahead of the robot. The image therefore shows the checker floor, the hands and, at times, the foot of a wall or pillar. The floor pattern turns and slides as the robot walks and turns.

| Panel | Question it answers | Source |
|---|---|---|
| 3D view | Where does the robot think it is, and what does it see? | robot model, `/map`, `/lidar/points`, `/hl/navigation/scan`, `/local_costmap/costmap`, `/amcl_pose` with its covariance, `/plan` |
| Camera image | What does the head camera see? | `/head_camera/color/image_raw` |
| IMU plot | How much does the body sway? | `/imu/data` angular velocity about x and y |
| Velocity plot | Does the robot follow its commands? | `/cmd_vel` and `/odom` linear velocity |
| Mission progress, steps and events | Which step runs, and how far is the mission? | `/hl/mission/status`, `/hl/events` |

The recording is a filming run, not gate evidence: the gate campaigns ran without the camera. The seed-400 demo ran at a real-time factor of 0.94, against 0.94–0.98 in the gate runs. The profile is `config/record_p3_demo.yaml`.

For P4, the replay shows a delivery in the Gate 4 scene, and the head camera sees the box and the truck deck. The script runs the Gate 4 runner with `config/record_p4_demo.yaml`. A delivery can fail or need a retry, and the script prints the result.

## 4. The layouts have no buttons on purpose

The Engineering layouts hold E-stop, reset, pause and resume buttons. They call services of a live simulation, so a replay cannot use them. The Stakeholder and Walking layouts therefore show results only. To operate a live simulation, use the Mission layout `mission_v1.json`.

## 5. Check the layout after a change

`test_monitoring.py` checks that every topic of each layout lies in its recording profile (`record_demo.yaml`, `record_p3_demo.yaml` or `record_p4_demo.yaml`), and that the KPI table lists the missions as expected. Foxglove itself runs only on a desktop, so open the recording once after each layout change.
