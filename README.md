# Humanoid Logistics Simulation

[![CI](https://github.com/kayanaut/humanoid-logistics/actions/workflows/ci.yml/badge.svg)](https://github.com/kayanaut/humanoid-logistics/actions/workflows/ci.yml)
[![Release](https://img.shields.io/github/v/release/kayanaut/humanoid-logistics)](https://github.com/kayanaut/humanoid-logistics/releases)
[![License: Apache-2.0](https://img.shields.io/badge/license-Apache--2.0-blue)](LICENSE)
[![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-22314E)](https://docs.ros.org/en/jazzy/)
[![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-F58113)](https://gazebosim.org/docs/harmonic/)

**A simulated Unitree G1 walks a warehouse hall with a learned policy and, on a virtual base, delivers boxes to a truck.** Every result below links to a gate report and its raw evidence.

<table>
  <tr>
    <td width="50%"><a href="docs/media/p3/seed-400-station-mission.mp4"><img width="100%" src="docs/media/p3/seed-400-station-mission.gif" alt="A camera follows the G1 as it walks from its start to two stations in the hall"></a></td>
    <td width="50%"><a href="docs/media/p2/seed-3-delivery.mp4"><img width="100%" src="docs/media/p2/seed-3-delivery.gif" alt="The G1 lifts a box at the table, carries it across the hall and places it in the truck"></a></td>
  </tr>
  <tr>
    <td>P3: the policy walks the station route.</td>
    <td>P2: the robot delivers a box on a virtual base.</td>
  </tr>
</table>

*Both clips show Gazebo at four times real speed. We filmed the walk in a separate run of seed 400; the gate evidence is in the [Gate 3 report](docs/gates/G3_report.md).*

[![Foxglove replay of seed 400 in the Walking layout: LiDAR returns, local costmap and planned path in 3D, the head camera above a checker floor, IMU rotation rates, commanded and measured velocity, and the mission steps](docs/media/p3/walking_layout_seed_400.png)](docs/media/p3/walking_layout_seed_400.png)

*The Walking layout replays seed 400. The 3D view shows LiDAR returns (orange), the local costmap (purple) and the planned path (blue). Below it run the IMU rotation rates and the commanded against the measured velocity. It is a filming run, not gate evidence; `scripts/demo.sh p3` records and opens it.*

## Four of six phases passed

Gates 1 to 3 ran on seeds that no tuning had used. Two campaigns needed a repeat, and both reports disclose it:

- **Gate 1** repeated seeds 8, 14 and 18, because Gazebo hung on shutdown after three successful missions. The repeats gave the same outcomes.
- **Gate 3** passed its station check on a second campaign, with new seeds 400–419. The first campaign lost one trial to a 20 s start-up wait.

| Phase | Goal                                                           | Result                                               | Evidence                            |
| ----- | -------------------------------------------------------------- | ---------------------------------------------------- | ----------------------------------- |
| P0    | Control the G1 and record its sensors                          | 4 of 4 criteria met                                  | [Gate 0 report](docs/gates/G0_report.md) |
| P1    | Pick and place a box while standing                            | 48 of 50 missions (96%), limit 90%                   | [Gate 1 report](docs/gates/G1_report.md) |
| P2    | Deliver a box around unknown obstacles and recover from faults | 50 of 50 deliveries, 65 of 65 faults as expected     | [Gate 2 report](docs/gates/G2_report.md) |
| P3    | Walk the hall with a learned policy                            | 20 of 20 courses, 19 of 20 station missions, 0 falls; velocity error 0.044 m/s averaged over 1 s (0.11 m/s unaveraged), limit 0.1 m/s | [Gate 3 report](docs/gates/G3_report.md) |
| P4    | Walk while carrying a box                                      | In progress; Gate 4 needs 70% mission success        | [Roadmap](docs/roadmap.md)           |
| P5    | Prepare remote monitoring, cloud simulation and a real robot   | Planned; ends in a feasibility report                | [Roadmap](docs/roadmap.md)           |

## We integrate and verify; we train nothing

- **Six layers with their own safety path.** The mission API, behaviour tree, navigation and motion control run as separate ROS 2 layers. A Gazebo plugin applies the motor PD law at every 1 ms physics step, and `controller_manager` runs at 500 Hz of simulated time. The E-stop acts without the mission logic; on the planar base in P2, it stopped the robot within 42 mm.
- **Seeded campaigns with hashed evidence.** Each trial runs on a fixed seed and records an MCAP file, whose SHA-256 the evidence table keeps. Gates run from a copied tree, so edits cannot change a running campaign.
- **Missions that recover from faults.** A BehaviorTree.CPP mission retries, pauses on an E-stop and resumes after a reset. All 65 injected faults, such as a blocked way or a dropped box, ended as expected.
- **A pre-trained walking policy behind `/cmd_vel`.** NVIDIA's AGILE policy walks the G1 at 50 Hz, and the build checks its pinned SHA-256. We trained nothing; EKF odometry, AMCL on a LiDAR map and Nav2 steer it.

## Six commands run and replay a mission

The host needs four things; everything else runs in a pinned container of about 6 GB.

- Linux with an X11 session, Docker, and an NVIDIA GPU with the NVIDIA container toolkit.
- 16 GB of RAM, as on the reference laptop; each container stops at 5 GB.
- About 10 GB of free disk for the image and the build, plus 0.1–0.3 GB per recording.
- Internet access during the build, which downloads the walking policy and checks its SHA-256.

The simulator needs the GPU; a Foxglove replay does not. The P3 gate trials rendered the LiDAR on the CPU (llvmpipe), with the camera off.

```bash
scripts/dev.sh image   # build the development image
scripts/dev.sh build   # build the workspace and fetch the walking policy
scripts/dev.sh run "ros2 launch hl_bringup p3.launch.py navigation:=true lidar:=true localization:=amcl station_mission:=true"
scripts/dev.sh run "ros2 action send_goal /hl/mission/execute hl_msgs/action/ExecuteMission '{mission_id: demo}'"
```

Run the last command in a second terminal. For the standing pick, start `p1.launch.py seed:=49 headless:=true`; for a delivery, start `p2.launch.py`. `scripts/dev.sh test` runs the unit tests and linters as CI does, and the [runbook](docs/runbooks/dev_environment.md) covers campaigns and recording.

```bash
scripts/demo.sh        # P2: record one delivery (about 3 minutes) and open it in Foxglove
scripts/demo.sh p3     # P3: record one walking mission with the head camera on (about 5 minutes)
```

## Five parts are not real yet

- **The delivering robot does not walk.** In P2 it glides on a virtual base and knows its position exactly.
- **A simulated wrist attachment holds the box.** Physics-only grasps held 46 of 50 boxes, but half tilted more than 10°.
- **The walking robot delivers only with its true position.** It carries at most 1 kg, and with AMCL none of [12 deliveries](docs/performance/p4_delivery.md) succeeded yet.
- **The sensors are perfect, and so is the map.** No camera, LiDAR or IMU has a noise model, and the navigation map is drawn from the world file.
- **Everything ran in Gazebo on one laptop.** Nothing has run on a real G1.

The gate reports list the remaining limits: [Gate 2 limits](docs/gates/G2_report.md#six-limits-remain) · [Gate 3 limits](docs/gates/G3_report.md#six-limits-remain)

## The evidence files are in git; the recordings are not

Each gate report links CSV and JSON files with one row per trial, and each row carries the SHA-256 of its MCAP recording. The recordings themselves, several GB per gate, stay on the measurement host. Run a report's "Reproduce" commands to record the same seeds again; outcomes repeat, but the bytes differ.

## The documentation index guides each reader

[docs/README.md](docs/README.md) sorts every document by what you want to do: run the simulation, understand the design, check the results, or contribute. The [glossary](docs/glossary.md) explains the codes, such as P2, Gate 3, WP3.6 or H8.

## Contributing

Open an issue before larger work starts. [CONTRIBUTING.md](CONTRIBUTING.md) lists the tests a pull request must pass and the commit style. Report security problems privately, as [SECURITY.md](SECURITY.md) describes.

## License

- The project is licensed under [Apache-2.0](LICENSE).
- The bundled Unitree G1 robot description and meshes keep their [BSD-3-Clause license](src/hl_description/third_party/unitree_g1/LICENSE).

[Other dependency licenses](docs/dependency_register.md) · [Project sources and credits](docs/literature_review.md)
