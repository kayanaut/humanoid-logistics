# Humanoid Logistics Simulation

[![CI](https://github.com/kayanaut/humanoid-logistics/actions/workflows/ci.yml/badge.svg)](https://github.com/kayanaut/humanoid-logistics/actions/workflows/ci.yml)
[![Release](https://img.shields.io/github/v/release/kayanaut/humanoid-logistics)](https://github.com/kayanaut/humanoid-logistics/releases)
[![License: Apache-2.0](https://img.shields.io/badge/license-Apache--2.0-blue)](LICENSE)
[![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-22314E)](https://docs.ros.org/en/jazzy/)
[![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-F58113)](https://gazebosim.org/docs/harmonic/)

**A simulated Unitree G1 moved boxes from a pick table to a mock truck shelf in 48 of 50 seeded trials (96%).** The robot stood in place, located boxes using visual markers and lifted them with both arms and a simulated wrist attachment.

[![Looping replay of the Unitree G1 lifting a marked box with both hands and placing it on the shelf](docs/media/p1/seed-49-success.gif)](docs/media/p1/seed-49-success.mp4)

*The video is from the trial 49.*

## Stationary handling passed its reliability gate

- All 48 successful placements finished within **6.38 mm** of the target. Median box-position detection error was **4.56 mm**. [Trial report](docs/gates/G1_report.md) · [Per-trial results](docs/gates/evidence/p1/verified.csv)
- The other two trials timed out while the controller aligned the box above the shelf. [Watch a timeout (seed 38)](docs/media/p1/seed-38-controller-timeout.mp4)
- Without the wrist attachment, physics-only grasps held 46 of 50 boxes, but half tilted more than 10°. [Contact tuning](docs/performance/p1_contact_tuning.md)
- An E-stop during a lift froze the arms within 0.07 s in three test runs, and the mission ended `FAILED`. [Hazard log](docs/safety/hazard_log.md)
- Four local workers cut elapsed time from **150.3 s to 62.9 s** on the same four trials, with matching outcomes. [Benchmark](docs/performance/p1_campaign_speedup.md)

## The roadmap moves from stationary handling to warehouse delivery

| Phase | Goal                                                                             | Exit criterion                                 | Status                                                                                                         |
| ----- | -------------------------------------------------------------------------------- | ---------------------------------------------- | -------------------------------------------------------------------------------------------------------------- |
| P0    | Control the G1 and record its sensors in Gazebo                                  | [G0 report](docs/gates/G0_report.md)            | Passed                                                                                                         |
| P1    | Stationary two-handed pick and place                                             | [G1](docs/gates/G1_report.md) · ≥ 90% success | Passed at 96% · [Closeout](docs/roadmap.md#p1-closeout-verified-safety-planning-and-contact-and-prepared-v100) |
| P2    | Deliver a box, recover from interruptions, and return on a simulated mobile base | G2 · ≥ 80% mission success                   | Next · [P2 milestone](https://github.com/kayanaut/humanoid-logistics/milestone/2)                              |
| P3    | Dynamic walking in Gazebo                                                        | G3 · Walking feasibility                      | Planned                                                                                                        |
| P4    | Walk while carrying a box                                                        | G4 · ≥ 70% mission success                   | Planned                                                                                                        |
| P5    | Remote monitoring, cloud simulation, and real-robot readiness                    | Feasibility report                             | Planned                                                                                                        |

Each phase ends at a gate with measurable criteria and published evidence. [Full project roadmap](docs/roadmap.md)

## Six layers separate the mission from the motors

Commands flow from the mission API down to a motor-level PD loop in Gazebo, and sensor data flows back up. A separate safety supervisor can stop the robot without the mission logic. The stack combines ROS 2 Jazzy, Gazebo Harmonic, `ros2_control`, MoveIt 2, BehaviorTree.CPP and Foxglove.

[![System architecture: six runtime layers from the Gazebo world to the mission API, with the safety supervisor, observability and the experiment runner beside them](docs/system_architecture.svg)](docs/architecture.md)

## Four commands run a seeded mission on your machine

You need Linux with Docker, an NVIDIA GPU with the container toolkit, and an X11 session. Everything else runs in a pinned container of about 6 GB.

```bash
scripts/dev.sh image   # build the development image
scripts/dev.sh build   # build the workspace
scripts/dev.sh run "ros2 launch hl_bringup p1.launch.py seed:=49 headless:=true"
scripts/dev.sh run "ros2 action send_goal /hl/mission/execute hl_msgs/action/ExecuteMission '{mission_id: demo}'"
```

Run the last command in a second terminal. Then connect Foxglove to `ws://127.0.0.1:8765` and import `src/hl_monitoring/layouts/mission_v1.json`. `scripts/dev.sh test` runs the unit tests and linters as CI does; the [runbook](docs/runbooks/dev_environment.md) covers simulator tests, campaigns and recording.

## Documents

**Technical**

| Document                                                        | Content                                                         |
| --------------------------------------------------------------- | --------------------------------------------------------------- |
| [Architecture](docs/architecture.md)                             | layers, interfaces, timing, safety and decision records         |
| [Runbook](docs/runbooks/dev_environment.md)                      | build, test, record and run campaigns in the container          |
| [Performance notes](docs/performance/)                           | real-time factor, campaign speed-up and the squeeze-grasp spike |
| [Contact tuning](docs/performance/p1_contact_tuning.md)          | physics-only grasp settings and their measured hold rate        |
| [Policy contract](docs/policy_contract_wbc_agile_g1.md)          | what the candidate walking policy expects, and the gaps         |
| [Errors and challenges](docs/errors_challenges_along_the_way.md) | problems met on the way, with causes and fixes                  |

**Management**

| Document                                                                   | Content                                             |
| -------------------------------------------------------------------------- | --------------------------------------------------- |
| [Roadmap](docs/roadmap.md)                                                  | phases, effort, gates, risks and open questions     |
| [G0 report](docs/gates/G0_report.md) · [G1 report](docs/gates/G1_report.md) | results against each gate's criteria, with evidence |
| [Release notes](docs/releases/)                                             | what each release delivers and its limits           |
| [Dependency register](docs/dependency_register.md)                          | every dependency with its version and license       |
| [Hazard log](docs/safety/hazard_log.md)                                     | hazards, controls and evidence                      |

**Industry**

| Document                                      | Content                                                       |
| --------------------------------------------- | ------------------------------------------------------------- |
| [Project context](docs/project_context.md)     | purpose, target users, requirements and constraints           |
| [Literature review](docs/literature_review.md) | research and industrial deployments of humanoids in logistics |

## Contributing

Open an issue before larger work starts. [CONTRIBUTING.md](CONTRIBUTING.md) lists the tests a pull request must pass and the commit style. Report security problems privately, as [SECURITY.md](SECURITY.md) describes.

## License

- The project is licensed under [Apache-2.0](LICENSE).
- The bundled Unitree G1 robot description and meshes keep their [BSD-3-Clause license](src/hl_description/third_party/unitree_g1/LICENSE).

[Other dependency licenses](docs/dependency_register.md) · [Project sources and credits](docs/literature_review.md)
