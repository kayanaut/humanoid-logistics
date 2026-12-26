# hl_navigation

Nav2 for the G1 on its planar base, and the velocity gate, which alone moves the base.

**Status:** P2. Nav2 walks between the stations and around obstacles that are not on its map. **P3:** the walking robot, localized by AMCL on the LiDAR.

```bash
ros2 launch hl_bringup p2.launch.py obstacles:=2                       # a delivery around two obstacles
ros2 launch hl_bringup sim.launch.py locomotion_mode:=planar \
    scenario:=p2_warehouse navigation:=true                            # Nav2 alone
```

## Only the velocity gate publishes `/cmd_vel`

`cmd_vel_gate` passes one source at a time. A command passes only while every source above it has been silent for 0.3 s.

| Priority | Topic | Source |
|---|---|---|
| 1 | `/cmd_vel_teleop` | the operator |
| 2 | `/hl/cmd_vel_skill` | `ApproachObject` and `Retreat` |
| 3 | `/cmd_vel_nav` | Nav2, after its collision monitor |

- **E-stop.** The gate closes. After the reset, a source that never stopped sending must first fall silent, so a reset cannot restart an old motion.
- **Box in the hands.** The limits drop from 0.5 m/s, 0.2 m/s and 0.6 rad/s to 0.3 m/s, 0.1 m/s and 0.4 rad/s. The walking robot keeps 0.2 m/s sideways ([`gate_walking.yaml`](config/gate_walking.yaml)), because from a standstill its policy did not step at 0.15 m/s or less. The gate also sends the lower limit to Nav2 on `/speed_limit`.
- **Silence.** The gate stops the base when the moving source stops sending. `/hl/cmd_vel_source` names the source.
- **Walking on.** The walking policy sometimes keeps its gait under a zero command. If the robot still moves faster than 0.12 m/s after 1.0 s of zero command, the gate commands 0.2 m/s against the motion until the robot stands. A push lasts 1.5 s at most; the planar base has no brake.

The skills bypass the collision monitor on purpose: the robot parks 0.30 m from the box, where a monitor would always stop it. They move at 0.25 m/s at most.

## Nav2 knows the furniture and sees the rest

| Part | Choice | Reason |
|---|---|---|
| Map | `floor_map.py` draws the table and the truck from the scenario; the dock leveler is a light shade that counts as free floor | anything else is unknown, as in a real hall |
| Planner | NavFn, for a circle of 0.52 m | never picks a gap that the 0.92 m wide robot cannot pass |
| Controller | MPPI, omnidirectional, 20 Hz | checks the true footprint; faces its way, because sidesteps are slow |
| Costmaps | a 3D voxel layer on `/hl/navigation/points` | keeps a low obstacle that the box hides |
| Collision monitor | slows down so that contact stays 1 s away | independent of the plan |
| Behaviour tree | `config/navigate.xml`: plans at 1 Hz and tries four times | never spins or reverses blindly; the mission decides on a turn |

Nav2 stops within 0.10 m and 0.10 rad of its goal. The approach skill corrects the rest.

In P3 Nav2 stops within 0.15 m. At 0.10 m the walking robot stalled 0.124 m from a goal, because the last corrections of 0.04–0.05 m/s fall into the dead zone of its policy. The trials still check every arrival against ground truth, within 0.25 m and 0.20 rad.

`cmd_vel_shaper.py` raises P3 commands that the policy would ignore, before the collision monitor. Forward and turn commands of 0.05 or more become at least 0.2 m/s or rad/s. A lone sideways command of 0.02 m/s or more becomes 0.2 m/s: from a standstill, the policy did not step at 0.15 m/s or less. Sideways commands stay unchanged while the robot walks or turns.

## In P3, AMCL places the walking robot on the hall map

Leg odometry drifts without bound, so P3 corrects it against a map. With `localization:=amcl`, AMCL owns `map → odom`, and the fixed identity transform of `hl_state_estimation` stays off.

| Part | Choice | Reason |
|---|---|---|
| Scan | `lidar_filter.py` publishes `/hl/navigation/scan`: the nearest return per degree, 0.30–2.40 m above the floor | AMCL needs a planar scan; the band leaves out the floor and keeps the walls |
| Map | `maps/p3_hall.yaml`, drawn by `floor_map.world_furniture` from the walls, pillars and racks of `p3_flat.sdf` | map and world cannot drift apart; a test compares them pixel by pixel |
| Furniture | in a scene drawn from a scenario: occupied outlines around unknown cells | a scan point inside solid furniture fits as well as one on its edge, which let the pose slide towards it; the outlines alone still left 5–14 cm of error ([deliveries](../../docs/performance/p4_delivery.md)) |
| Filter | omnidirectional motion model, likelihood field, 500–2000 particles, an update every 0.10 m or 0.10 rad | the robot steps sideways as well |
| Start | the spawn pose (0, 0, 0), set by AMCL itself | no operator has to set a pose |

The trial monitor composes `map → odom` with the odometry and reports the error against ground truth as `localization_*` metrics.

## Near the truck, the LiDAR measures the slot

AMCL places the robot a few centimetres wrong, and `Place` accepts 3 cm. With `localization:=amcl`, `station_fit.py` therefore measures the slot on the truck walls and publishes it on `/hl/stations` (`vision_msgs/Detection3DArray`, id `truck_slot`, in the `map` frame).

| Part | Choice |
|---|---|
| Points | the filtered cloud between 0.90 and 1.50 m above the floor, where only the truck walls stand |
| Fit | a 2D point-to-line fit to the wall faces of the scene (`hl_navigation/outline_fit.py`, free of ROS) |
| Result | the slot of the scenario as the robot believes it, so the error of the localization drops out |
| Trust | at least 40 points and 60% of them on a wall, 12 mm RMS or less, a correction within 0.3 m and 8° |

The fit runs only within 2 m of the place station.

On clouds of two recorded deliveries, we added pose errors of up to 15 cm and 5°. The fit recovered them within 0.2 cm. The simulated LiDAR has no noise, so a real sensor will do worse.

## The LiDAR sees the robot itself

The LiDAR hangs upside down in the head. It sees the arms, and a held box hides the floor up to 3 m ahead. `lidar_filter.py` therefore removes the robot and its box from the cloud.

Far returns stay in the cloud. A ray that ends 8 m away proves that the way there is free, so the costmap can forget a person or a pallet that has left.

The filter places each cloud with the transform at its acquisition time. In P3 the pelvis transform follows each 4 ms IMU sample and often arrives just after the cloud. The filter then uses the newest transform if it trails the cloud by at most `max_transform_lag_s` (0.02 s). Exact lookups alone dropped 68 % of the clouds, and the collision monitor stopped the robot 26 times on one route.

`/hl/manipulation/arms` says which volume to remove. It also sets the footprint: wide at the elbows with empty hands, longer with a box. Both shapes live in `hl_navigation/robot_body.py`. The launch argument `arms` sets the state at the start, for runs without `hl_manipulation`.

A walking robot tucks a held box in, so `walking:=true` shortens its holding footprint from 54 cm to 45 cm ahead. With the longer shape, Nav2 found no way off the table in a walking delivery.

## All Nav2 servers share one process

As separate processes, Nav2 sometimes never started, because the first answer to its lifecycle manager got lost. A standard component container lost such an answer once as well. `nav2_servers` therefore loads all servers itself, without a service call.

One process needs two precautions at shutdown: the order of the servers (`src/nav2_servers.cpp`) and three libraries that stay loaded (`launch/navigation.launch.py`).

`nav2_servers --localization amcl` loads AMCL after the map server. The lifecycle manager takes its node list from the servers that the process loaded, so no parameter file repeats it.

## Tests

- `test/test_velocity_gate.cpp`: priorities, scaling, stop lock and restart.
- `test/test_stop_brake.cpp`: when the brake pushes, against which direction, for how long, and what ends a push.
- `test/test_navigation.py`: the map against the scenario, the filter, both footprints against the robot and every box, and limits that several files share.
- `test/test_localization.py`: the planar scan, the P3 map against its world, clearance of the routes, and AMCL topics and frames.
- `hl_gazebo/test/test_warehouse.py`: obstacles leave a way and never touch a waypoint.

See [architecture.md §7](../../docs/architecture.md#7-interfaces-frames-and-timing), [§8](../../docs/architecture.md#8-safety-architecture) and the [roadmap](../../docs/roadmap.md).
