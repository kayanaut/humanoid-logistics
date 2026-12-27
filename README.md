# Humanoid Logistics Simulation

[![CI](https://github.com/kayanaut/humanoid-logistics/actions/workflows/ci.yml/badge.svg)](https://github.com/kayanaut/humanoid-logistics/actions/workflows/ci.yml)
[![Release](https://img.shields.io/github/v/release/kayanaut/humanoid-logistics)](https://github.com/kayanaut/humanoid-logistics/releases)
[![License: Apache-2.0](https://img.shields.io/badge/license-Apache--2.0-blue)](LICENSE)
[![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-22314E)](https://docs.ros.org/en/jazzy/)
[![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-F58113)](https://gazebosim.org/docs/harmonic/)

**A simulated Unitree G1 walks to a table, picks up a box and delivers it to a truck.** NVIDIA's pre-trained AGILE policy moves the legs; we trained nothing.

<table>
  <tr>
    <td width="50%"><a href="docs/media/p4/seed-839-walking-delivery.mp4"><img width="100%" src="docs/media/p4/seed-839-walking-delivery.gif" alt="A camera follows the G1 as it walks to a table, lifts a box, carries it to a truck and places it there"></a></td>
    <td width="50%"><a href="docs/media/p3/seed-400-station-mission.mp4"><img width="100%" src="docs/media/p3/seed-400-station-mission.gif" alt="A camera follows the G1 as it walks from its start to two stations in the hall"></a></td>
  </tr>
  <tr>
    <td width="50%"><a href="docs/media/p4/walking_layout_seed_808.png"><img width="100%" src="docs/media/p4/walking_layout_seed_808.png" alt="Foxglove replay of a walking delivery: the G1 at the truck with LiDAR returns and local costmap in 3D, the box in the head camera, IMU rotation rates, commanded and measured velocity, and the mission steps"></a></td>
    <td width="50%"><a href="docs/media/p3/walking_layout_seed_400.png"><img width="100%" src="docs/media/p3/walking_layout_seed_400.png" alt="Foxglove replay of a station mission: LiDAR returns, local costmap and planned path in 3D, the head camera above a checker floor, IMU rotation rates, commanded and measured velocity, and the mission steps"></a></td>
  </tr>
  <tr>
    <td>P4: the robot delivers a box while it walks.</td>
    <td>P3: the robot walks between two stations.</td>
  </tr>
</table>

*Filming runs, not gate evidence. The P4 clip shows a run without a retry; the P4 screenshot shows an approach that timed out.*

## Gates

| Gate                          | Task                                  |          Passed | 95% interval | Criterion |
| ----------------------------- | ------------------------------------- | --------------: | -----------: | --------: |
| [G0](docs/gates/G0_report.md) | Control the G1 and record its sensors | 4 of 4 criteria |            – |       all |
| [G1](docs/gates/G1_report.md) | Pick and place while standing         |        48 of 50 |   86.5–98.9% |     ≥ 90% |
| [G2](docs/gates/G2_report.md) | Deliver on a moving base              |        50 of 50 |    92.9–100% |     ≥ 80% |
|                               | Handle injected faults                |        65 of 65 |    94.4–100% |     ≥ 90% |
| [G3](docs/gates/G3_report.md) | Walk a 20 m course without a fall     |        20 of 20 |    83.9–100% |       all |
|                               | Walk between stations                 |        19 of 20 |   76.4–99.1% |     ≥ 90% |
| [G4](docs/gates/G4_report.md) | Deliver while walking, assisted grasp |        48 of 50 |   86.5–98.9% |     ≥ 70% |
|                               | The same, box held by friction only   |         0 of 50 |       0–7.1% |      none |

## Moving Base vs Walking

| Median per delivery             | Moving base (G2) | Walking (G4) |
| ------------------------------- | ---------------: | -----------: |
| Mission time                    |           88.8 s |      129.8 s |
| Two final approaches            |            7.8 s |       45.9 s |
| Three walks                     |           53.2 s |       39.1 s |
| Pick and place                  |           18.4 s |       17.6 s |
| Box position error              |           1.5 mm |       3.6 mm |
| Trials with an approach timeout |          0 of 50 |      8 of 50 |
| Falls                           |     not possible | 0 in 751.5 m |

The moving base knew its exact pose, avoided two unknown obstacles per hall and carried up to 2 kg. The walking robot estimated its pose, met no unknown obstacles and carried up to 1 kg.

Evidence per trial: [moving base](docs/gates/evidence/p2/g2_delivery.csv) · [walking](docs/gates/evidence/p4/g4_delivery.csv)

Recordings for Foxglove on Hugging Face: [Gates 2 to 4](https://huggingface.co/datasets/kayanaut/humanoid-logistics-gate-recordings) · [development runs and Gate 1](https://huggingface.co/datasets/kayanaut/humanoid-logistics-tuning-recordings)

## Limitations

| Limit   | Measured or known                                                                      |
| ------- | -------------------------------------------------------------------------------------- |
| Grip    | A simulated attachment holds the box. By friction, the box slid out in 28 of 44 lifts. |
| Payload | 1 kg while walking                                                                     |
| Sensors | No noise model yet; the map comes from the world file.                                 |

## Running Commands

The host needs Linux with X11, Docker, an NVIDIA GPU, 16 GB of RAM, 10 GB of free disk and the Foxglove app ([setup](docs/runbooks/dev_environment.md)).

Build once:

```bash
git clone https://github.com/kayanaut/humanoid-logistics.git
cd humanoid-logistics
scripts/dev.sh image   # container image
scripts/dev.sh build   # workspace and walking policy
```

Then record one run and replay it in Foxglove:

```bash
scripts/demo.sh p4     # walking delivery, 8 to 11 minutes
scripts/demo.sh p3     # walk between stations, about 5 minutes
scripts/demo.sh        # delivery on the moving base, about 3 minutes
```

## License

The project uses [Apache-2.0](LICENSE). The Unitree G1 model keeps its [BSD-3-Clause license](src/hl_description/third_party/unitree_g1/LICENSE). [Dependencies](docs/dependency_register.md) · [Credits](docs/literature_review.md)
