# hl_monitoring

Live and recorded observability (ADR-7): the Foxglove bridge, the Engineering and Stakeholder layouts, MCAP recording of trials, and a check that Foxglove receives what it needs.

**Status:** implemented for P0 to P4, including the Stakeholder and Walking demos.

## Foxglove connects to a local bridge

```bash
ros2 launch hl_monitoring foxglove.launch.py        # started by hl_bringup when foxglove:=true
```

The bridge listens on `ws://127.0.0.1:8765` only (IPv4), so the simulation stays off the network. It serves the robot meshes to Foxglove through `package://` URIs. The asset allowlist also accepts the upper-case `.STL` extension of the Unitree meshes, which the default allowlist rejects.

Open Foxglove, connect to `ws://127.0.0.1:8765`, and import `layouts/engineering_v0.json`. The layout shows:

- a 3D panel with the robot model from `/robot_description`, TF and the LiDAR point cloud, following the pelvis;
- the colour image and the depth image (turbo colour map, 0.2–4 m);
- position and effort plots of six representative joints;
- the diagnostics summary and the HAL statistics (`/hl/hal/stats`).

`scripts/check_foxglove_bridge.py` tests the bridge the way Foxglove uses it. It checks that the 8 required channels carry the right schemas and deliver messages. It also downloads a mesh through `package://`.

```bash
ros2 run hl_monitoring check_foxglove_bridge.py --url ws://127.0.0.1:8765 --timeout 30
```

## A trial is one MCAP file with its provenance

```bash
ros2 run hl_monitoring record_trial.py --label pick_test --duration 60
```

`record_trial.py` records the topics of `config/record_p0.yaml` as MCAP, with zstd compression and simulated time. The bag goes to `$HL_WS/data/bags/<UTC time>_<label>/`, and its metadata records the git commit or `uncommitted`, and whether the tree was dirty. It also records the locomotion mode, the seed, the profile and the label.

The P0 profile records the robot state, the sensors, the diagnostics and the log: everything the layout shows. It leaves out `/clock`, because every message carries its own time. With camera and LiDAR on, a trial needs about 20 MB per simulated second (`docs/performance/p0_baseline.md`).

The lean P1 profile records robot state, scenario, detections, pose-error samples, mission status/events, grasp-assist state, safety stop state, controller activity and ROS logs. `scripts/kpi_logger.py` writes one row per mission and updates JSON and Markdown summaries with success rate and confidence interval, cycle-time percentiles, failure reasons and fiducial error. The Mission layout, `layouts/mission_v1.json`, belongs to P1 and P2.

Four buttons in that layout let an operator act: **E-STOP**, **Reset E-stop**, **Pause mission** and **Resume mission**. They call services, so they work only on a live simulation. An E-stop pauses the mission; to go on, press **Reset E-stop** and then **Resume mission**.

The P2 profile (`config/record_p2.yaml`) adds `/odom`, `/cmd_vel` and the states of the virtual joints to the P1 profile.

The P4 profile (`config/record_p4.yaml`) adds the filtered LiDAR cloud and the true robot pose to the P2 profile. The fit of the truck is tested on such recordings.

The demo profile (`config/record_demo.yaml`) adds the colour image, `/map` and the LiDAR cloud to the P2 profile. `scripts/demo.sh` records with it. The Stakeholder layout `layouts/stakeholder_v1.json` replays that recording: a 3D view, the camera image, the mission progress and steps, the KPI table and the events. It has no buttons, because a recording has no live services. `kpi_logger.py` publishes the KPI table once per second as the diagnostic status `Mission KPIs` on `/diagnostics`. The [demo runbook](../../docs/runbooks/demo.md) describes the replay.

The P3 demo profile (`config/record_p3_demo.yaml`) adds the colour image, the plan and the footprint to the P3 profile. `scripts/demo.sh p3` records a walking station mission with it and the camera on. The Walking layout `layouts/walking_v1.json` replays that recording: a 3D view with the LiDAR cloud, the local costmap, the AMCL pose with its covariance and the plan, the head camera, the IMU rotation rates, the commanded and measured velocity, and the mission progress, steps and events. It has no buttons. The gate campaigns ran without the camera and use `record_p3.yaml`.

The P4 demo profile (`config/record_p4_demo.yaml`) adds what the Walking layout shows to the P4 profile, and the measured truck slot. `scripts/demo.sh p4` records a walking delivery with it.

The P3 profile records the policy inputs, targets, gains, timing, floating-base ground truth, IMU,
joint states and HAL diagnostics. `hl_experiments/p3_monitor.py` writes per-sample velocity,
ankle-link clearance, slip proxy, torque and saturation metrics alongside each MCAP.

The KPI logger checks for nonempty RGB, depth and LiDAR messages once per launch. The recorder requests earlier messages on every topic that sends once, as listed in `config/record_qos.yaml`. Each KPI row gives the cycle time in wall time and in simulation time (`cycle_sim_s`). The column `steps_sim_s` gives the duration of every mission step, for example `pick=10.37;place=8.43`. For a delivery, `failure_code` names the cause of a failure, `recoveries` counts the repeated attempts, and the step `paused` holds the time of a pause. The [campaign audit](../hl_experiments/scripts/audit_p1.py) checks terminal events, hold duration and placement directly from MCAP.

## Tests

`test/test_monitoring.py` covers the recording profile, the git fallbacks, the Foxglove protocol checks, the asset allowlist and the layout. Every topic the layout shows must also be recorded, so a recorded trial replays the full layout.

The record-and-replay round trip runs as a simulator test in `hl_bringup`.

See [architecture.md §10](../../docs/architecture.md#10-observability-data-and-experiments) and the [roadmap](../../docs/roadmap.md).
