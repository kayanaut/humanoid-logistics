# hl_monitoring

Live and recorded observability (ADR-7): the Foxglove bridge, the Engineering layout, MCAP recording of trials, and a check that Foxglove receives what it needs.

**Status:** P0 observability plus P1 mission events, KPI reports, campaign recording and the Mission layout implemented.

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

The lean P1 profile records robot state, scenario, detections, pose-error samples, mission status/events, grasp-assist state, safety stop state, controller activity and ROS logs. `scripts/kpi_logger.py` writes one row per mission and updates JSON and Markdown summaries with success rate and confidence interval, cycle-time percentiles, failure reasons and fiducial error. The P1 launch adds the Mission layout in `layouts/mission_v1.json`.

The KPI logger checks for nonempty RGB, depth and LiDAR messages once per launch. The recorder requests latched safety, scenario and attachment states. The [campaign audit](../hl_experiments/scripts/audit_p1.py) checks terminal events, hold duration and placement directly from MCAP.

## Tests

`test/test_monitoring.py` covers the recording profile, the git fallbacks, the Foxglove protocol checks, the asset allowlist and the layout. Every topic the layout shows must also be recorded, so a recorded trial replays the full layout.

The record-and-replay round trip runs as a simulator test in `hl_bringup`.

See [architecture.md §10](../../docs/architecture.md#10-observability-data-and-experiments) and the [roadmap](../../docs/roadmap.md).
