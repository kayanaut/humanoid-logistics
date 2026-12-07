# Humanoid Logistics Simulation

This project tests whether a humanoid robot can do a warehouse job in simulation: a Unitree G1 detects a box, picks it up with both hands and loads it into a truck. It builds on ROS 2 Jazzy, Gazebo Harmonic and Foxglove, and it measures every result so that others can reproduce it.

**Status: phase P0 is complete.** The 29-DoF G1 holds its pose in Gazebo under a motor-level PD loop, at a real-time factor of 0.99 with camera and LiDAR on. Pick and place (P1) comes next, and walking follows in P3.

![Foxglove shows the pinned G1 during the arm demo, beside the LiDAR point cloud, the colour and depth images of the box, joint plots and diagnostics](docs/screenshots/P0_foxglove_07.12.png)

*Foxglove on 2026-12-07: the pinned G1 moves its arms during the arm demo. The panels show the LiDAR point cloud, the colour and depth images of the box, joint plots and diagnostics.*

## Start with the document that matches your question

| You are… | You want to know… | Start with |
|---|---|---|
| a robotics engineer | how to run, test and extend the stack | [Quick start](#four-commands-take-a-fresh-checkout-to-a-running-simulation), then the [runbook](docs/runbooks/dev_environment.md) and the [architecture](docs/architecture.md) |
| a project lead or technical decision-maker | what works, what it costs and what is risky | the [roadmap](docs/roadmap.md) and the [G0 report](docs/gates/G0_report.md) |
| a logistics or industry practitioner | how humanoids compare with today's warehouse robots | the [project context](docs/project_context.md) and the [literature review](docs/literature_review.md) |

## The project grows in gated phases, and P0 has passed its gate

Each phase ends at a gate with measurable criteria, so a reader can check progress without trusting a demo video. The full plan, with effort estimates and risks, is in the [roadmap](docs/roadmap.md).

| Phase | Goal | Gate | Status |
|---|---|---|---|
| P0 | The G1 is controllable in Gazebo, with sensors, Foxglove and recording | G0 | **Passed** ([report](docs/gates/G0_report.md)) |
| P1 | Stationary two-handed pick and place | G1: ≥ 90% success | Next |
| P2 | Full mission on a kinematic base, with recovery (MVP) | G2: ≥ 80% end to end | Planned |
| P3 | Dynamic walking in Gazebo | G3: go/no-go | Planned |
| P4 | Walking while carrying the box | G4: ≥ 70% end to end | Planned |
| P5 | Remote monitoring, cloud batch runs, digital twin, real-robot readiness | Feasibility report | Planned |

**Limits.** All results come from simulation, which does not guarantee real-world performance. In P0 the robot is pinned at the pelvis, and it does not yet walk or grasp. Later grasp results will state whether a simulated grasp assist was used.

## Four commands take a fresh checkout to a running simulation

You need a Linux host with Docker, an NVIDIA GPU with the NVIDIA container toolkit, and an X11 session. Everything else runs in a pinned container of about 6 GB.

```bash
scripts/dev.sh image     # build the development image
scripts/dev.sh build     # build the workspace
scripts/dev.sh sim       # start the headless simulation with the Foxglove bridge
scripts/dev.sh test      # run the unit tests and linters, as CI does
```

Connect the Foxglove app to `ws://127.0.0.1:8765` and import `src/hl_monitoring/layouts/engineering_v0.json`. To see the arms move, run `scripts/dev.sh run "ros2 run hl_experiments arm_demo.py --cycles 0"` in a second terminal. The [runbook](docs/runbooks/dev_environment.md) covers simulator tests, recording, isolation and known problems.

**Reference hardware.** A laptop with an Intel i7-13700H, an RTX 4050 with 6 GB and 16 GB of RAM runs the full P0 simulation in real time. The [performance baseline](docs/performance/p0_baseline.md) gives CPU, memory and GPU use.

## The workspace has 16 packages; P0 implements 8

| Package | Role | State |
|---|---|---|
| [hl_description](src/hl_description/) | G1 model: vendored Unitree URDF, simplified collisions, armature, sensors | P0 |
| [hl_gz_plugins](src/hl_gz_plugins/) | `hl_gz_lowcmd_system`, the motor-level PD hardware abstraction | P0 |
| [hl_control](src/hl_control/) | freeze controller, controller sets, one owner per joint | P0 |
| [hl_gazebo](src/hl_gazebo/) | cell world and bridge configuration | P0 |
| [hl_state_estimation](src/hl_state_estimation/) | TF from `map` to `pelvis` | P0 (static, pinned) |
| [hl_bringup](src/hl_bringup/) | the simulation launch and the simulator tests | P0 |
| [hl_monitoring](src/hl_monitoring/) | Foxglove bridge and layout, MCAP recording | P0 |
| [hl_experiments](src/hl_experiments/) | performance baseline, arm demo, later KPI campaigns | P0 |
| `hl_msgs`, `hl_perception`, `hl_manipulation`, `hl_moveit_config`, `hl_orchestration`, `hl_safety`, `hl_navigation`, `hl_locomotion_skills` | mission, perception, manipulation, safety and navigation | skeletons for P1–P3 |

## Documents

| Document | Content |
|---|---|
| [Project context](docs/project_context.md) | purpose, target users, requirements and constraints |
| [Architecture](docs/architecture.md) | layers, interfaces, timing, safety, decision records |
| [Roadmap](docs/roadmap.md) | phases, work packages, gates, risks, open questions |
| [Literature review](docs/literature_review.md) | the research and industry sources behind the design |
| [Gate G0 report](docs/gates/G0_report.md) | P0 results against the gate criteria, with evidence |
| [Performance baseline](docs/performance/p0_baseline.md) | real-time factor and resource use on the reference laptop |
| [Policy contract](docs/policy_contract_wbc_agile_g1.md) | what the candidate walking policy expects, and the gaps |
| [Dependency register](docs/dependency_register.md) | every dependency with version and license |
| [Hazard log](docs/safety/hazard_log.md) | hazards, controls and evidence |
| [Runbook](docs/runbooks/dev_environment.md) | daily work in the container |
| [Errors and challenges](docs/errors_challenges_along_the_way.md) | problems met in P0, with causes and fixes |

## Contributions are welcome through issues and pull requests

Open an issue for a bug, a question or a proposal before larger work starts. [CONTRIBUTING.md](CONTRIBUTING.md) explains the workflow, the tests a pull request must pass and the commit style. Report security problems privately, as [SECURITY.md](SECURITY.md) describes.

## License

The project is licensed under Apache-2.0 ([LICENSE](LICENSE)). The vendored Unitree G1 description in `src/hl_description/third_party/unitree_g1/` keeps its BSD-3-Clause license. The [dependency register](docs/dependency_register.md) lists the license of every other dependency.

The design draws on open-source work, above all Unitree's robot description, the grove-g1 stack and the ROS 2, Gazebo and Foxglove projects. The [literature review](docs/literature_review.md) credits each source.
