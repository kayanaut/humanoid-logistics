# Humanoid Logistics Simulation

[![CI](https://github.com/kayanaut/humanoid-logistics/actions/workflows/ci.yml/badge.svg)](https://github.com/kayanaut/humanoid-logistics/actions/workflows/ci.yml)
[![Release](https://img.shields.io/github/v/release/kayanaut/humanoid-logistics)](https://github.com/kayanaut/humanoid-logistics/releases)
[![License: Apache-2.0](https://img.shields.io/badge/license-Apache--2.0-blue)](LICENSE)
[![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-22314E)](https://docs.ros.org/en/jazzy/)
[![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-F58113)](https://gazebosim.org/docs/harmonic/)

**A simulated Unitree G1 carries boxes from a table to a truck, around obstacles it has never seen.** In gate G2 it delivered 50 of 50 boxes on a simulated moving base. The first release covers the stationary task: 48 of 50 boxes (96%) moved from a table to a shelf.

[![Looping replay of one delivery: the robot lifts the box at the table, carries it across the hall and places it in the truck](docs/media/p2/seed-3-delivery.gif)](docs/media/p2/seed-3-delivery.mp4)

*Trial 3 at four times real speed. The robot glides on a virtual base and does not walk yet.*

## The robot finds its way to a truck and recovers from faults

[![Floor plan of three deliveries: the robot walks from the start to the table, around two obstacles to the truck, and back to the start](docs/media/p2/navigation_tracks.png)](docs/media/p2/navigation_tracks.png)

*Three deliveries from above. The robot learns about the grey obstacles only from its LiDAR.*

- The robot delivered **50 of 50** boxes on seeds that no tuning had used, around two unknown obstacles per hall, and returned to its start. [G2 report](docs/gates/G2_report.md) · [Navigation report](docs/performance/p2_navigation.md)
- It delivered a box after a median of **68.65 s** of simulation time, against a limit of 75 s, and placed each one within **4.0 mm** of its slot.
- It parked within 5 mm of its goal, while the pick accepts errors of 1.5 cm or more. [Parking tolerance](docs/performance/p2_parking_tolerance.md)
- All **65 of 65** missions with an injected fault ended as expected, such as a blocked way, a dropped box or a pallet behind the robot. [Recovery report](docs/performance/p2_recovery.md)
- An E-stop stopped the moving robot within 42 mm, with and without the box. It pauses the mission, which continues only after a reset and a resume. [Hazard log](docs/safety/hazard_log.md)
- The approach and the retreat read the LiDAR cloud and stop for anything that the map does not explain. [Recovery report](docs/performance/p2_recovery.md#a-pallet-behind-the-robot-stops-the-retreat)

The robot glides on a virtual base, knows its position exactly and holds the box with a simulated attachment. Each delivery ran once, and we reran no seed. [Limits](docs/gates/G2_report.md#six-limits-remain)

## A learned policy walks the robot, and gate G3 has not run yet

The pre-trained AGILE velocity policy from NVIDIA walks the G1 in Gazebo behind the same `/cmd_vel` interface. We trained nothing ourselves. [Pilot report](docs/performance/p3_pilot.md)

- The pilot ran 3 of 3 times without a fall. On a 20 m Nav2 course, 3 of 3 runs reached all 12 goals without a fall. [Navigation report](docs/performance/p3_navigation.md)
- The velocity error was 0.102–0.107 m/s, just above the 0.1 m/s limit of G3. Gait sway causes most of it.
- The estimated position drifted by 0.6–0.8 m from the true position. This is the largest open risk. [Transfer decision](docs/performance/p3_transfer_decision.md)

## Stationary handling passed its reliability gate

[![Looping replay of the Unitree G1 lifting a marked box with both hands and placing it on the shelf](docs/media/p1/seed-49-success.gif)](docs/media/p1/seed-49-success.mp4)

*Trial 49. The robot stands in place and locates the box by its visual markers.*

- The robot moved 48 of 50 boxes, all within **6.38 mm** of the target. The median error of the measured box position was **4.56 mm**. [Trial report](docs/gates/G1_report.md) · [Per-trial results](docs/gates/evidence/p1/verified.csv)
- The other two trials timed out above the shelf. [Watch a timeout (seed 38)](docs/media/p1/seed-38-controller-timeout.mp4) The cause is fixed, and a later run completed 50 of 50. [Baseline](docs/performance/p2_baseline.md)
- A simulated wrist attachment holds the box. Without it, physics-only grasps held 46 of 50 boxes, but half tilted more than 10°. [Contact tuning](docs/performance/p1_contact_tuning.md)
- Four local workers cut elapsed time from **150.3 s to 62.9 s** on the same four trials, with matching outcomes. [Benchmark](docs/performance/p1_campaign_speedup.md)

## The roadmap moves from stationary handling to warehouse delivery

| Phase | Goal                                                                             | Exit criterion                                 | Status                                                                                                         |
| ----- | -------------------------------------------------------------------------------- | ---------------------------------------------- | -------------------------------------------------------------------------------------------------------------- |
| P0    | Control the G1 and record its sensors in Gazebo                                  | [G0 report](docs/gates/G0_report.md)            | Passed                                                                                                         |
| P1    | Stationary two-handed pick and place                                             | [G1](docs/gates/G1_report.md) · ≥ 90% success | Passed at 96% · [Closeout](docs/roadmap.md#p1-closeout-verified-safety-planning-and-contact-and-prepared-v100) |
| P2    | Deliver a box, recover from interruptions, and return on a simulated mobile base | G2 · ≥ 80% mission success                   | Passed at 100% on 50 unused seeds · [G2 report](docs/gates/G2_report.md) · [P2 milestone](https://github.com/kayanaut/humanoid-logistics/milestone/2) |
| P3    | Dynamic walking in Gazebo                                                        | G3 · 20 course runs without a fall            | Pilot done · [Pilot report](docs/performance/p3_pilot.md) · G3 not run yet                                     |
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

Run the last command in a second terminal. For a delivery to the truck, start `p2.launch.py` instead of `p1.launch.py`. Then connect Foxglove to `ws://127.0.0.1:8765` and import `src/hl_monitoring/layouts/mission_v1.json`. `scripts/dev.sh test` runs the unit tests and linters as CI does; the [runbook](docs/runbooks/dev_environment.md) covers simulator tests, campaigns and recording.

To see a finished delivery, run `scripts/demo.sh`. It records one delivery in about 3 minutes and opens it in Foxglove with the Stakeholder layout. [Demo runbook](docs/runbooks/demo.md)

## Documents

**Technical: how the system works**

| Document | Content |
| --- | --- |
| [Architecture](docs/architecture.md) | layers, interfaces, timing, safety and decision records |
| [Runbook](docs/runbooks/dev_environment.md) | build, test, record and run campaigns in the container |
| [Demo runbook](docs/runbooks/demo.md) | record one delivery and replay it in Foxglove with the Stakeholder layout |
| [Policy contract](docs/policy_contract_wbc_agile_g1.md) | what the candidate walking policy expects, and the gaps |
| [Errors and challenges](docs/errors_challenges_along_the_way.md) | 41 problems, grouped by cause, with their fixes |

**Technical: what we measured**

| Document | Content |
| --- | --- |
| [Navigation](docs/performance/p2_navigation.md) | deliveries around obstacles: success, time and clearance |
| [Recovery](docs/performance/p2_recovery.md) | missions with injected faults, and how each one ended |
| [First delivery](docs/performance/p2_first_delivery.md) | deliveries in an empty hall: success, time, stops, limits |
| [Parking tolerance](docs/performance/p2_parking_tolerance.md) | how precisely the robot must park for a pick and a place |
| [Baseline](docs/performance/p2_baseline.md) | 50 stationary missions that no longer depend on the laptop's load |
| [Contact tuning](docs/performance/p1_contact_tuning.md) | physics-only grasp settings and their measured hold rate |
| [Earlier performance notes](docs/performance/) | real-time factor, campaign speed-up and the squeeze-grasp spike |

**Management**

| Document | Content |
| --- | --- |
| [Roadmap](docs/roadmap.md) | phases, effort, gates, risks and open questions |
| [G0 report](docs/gates/G0_report.md) · [G1 report](docs/gates/G1_report.md) · [G2 report](docs/gates/G2_report.md) | results against each gate's criteria, with evidence |
| [Release notes](docs/releases/) | what each release delivers and its limits |
| [Hazard log](docs/safety/hazard_log.md) | hazards, controls and evidence |
| [Dependency register](docs/dependency_register.md) | every dependency with its version and license |

**Industry**

| Document | Content |
| --- | --- |
| [Project context](docs/project_context.md) | purpose, target users, requirements and constraints |
| [Literature review](docs/literature_review.md) | research and industrial deployments of humanoids in logistics |

## Contributing

Open an issue before larger work starts. [CONTRIBUTING.md](CONTRIBUTING.md) lists the tests a pull request must pass and the commit style. Report security problems privately, as [SECURITY.md](SECURITY.md) describes.

## License

- The project is licensed under [Apache-2.0](LICENSE).
- The bundled Unitree G1 robot description and meshes keep their [BSD-3-Clause license](src/hl_description/third_party/unitree_g1/LICENSE).

[Other dependency licenses](docs/dependency_register.md) · [Project sources and credits](docs/literature_review.md)
