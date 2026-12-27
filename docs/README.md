# Documentation index: start from what you want to do

Every document in this folder appears below once, sorted by the reader's goal. New readers start with the [project README](../README.md), then the [architecture](architecture.md); the [glossary](glossary.md) explains codes such as P3, Gate 3 or H8.

## Run it: three documents take a checkout to a replayed mission

| Document | It answers |
|---|---|
| [Project README](../README.md) | The gate results, what walking costs against the moving base, and the commands to a first delivery |
| [Development environment runbook](runbooks/dev_environment.md) | How to build, test, record and replay, and how to fix known problems |
| [Demo runbook](runbooks/demo.md) | How one command records a mission and opens it in Foxglove |

## Understand it: four documents explain the design

| Document | It answers |
|---|---|
| [Architecture](architecture.md) | Which layers, modes, interfaces and safety tiers the system has, and why (ADR log in §13) |
| [Policy contract](policy_contract_wbc_agile_g1.md) | Which inputs, outputs, rates and gains the walking policy expects |
| [Glossary](glossary.md) | What each code means |
| [Package READMEs](../src/) | What each ROS 2 package `src/hl_*` provides, in its own `README.md` |

## Check the results: gate reports hold the verdicts, and the rest supports them

| Document | It answers |
|---|---|
| [Gate 0 report](gates/G0_report.md) | Is the G1 controllable in Gazebo? |
| [Gate 1 report](gates/G1_report.md) | Does the standing robot pick and place a box in at least 90% of 50 trials? |
| [Gate 2 report](gates/G2_report.md) | Does the robot deliver boxes around unknown obstacles and recover from faults? |
| [Gate 3 report](gates/G3_report.md) | Does the learned policy walk the hall and reach its stations without falling? |
| [Gate 4 report](gates/G4_report.md) | Does the walking robot deliver boxes with its own localization? |
| [Gate evidence](gates/evidence/) | The CSV and JSON files behind each report, with SHA-256 hashes of the recordings |
| [Gate recordings](https://huggingface.co/datasets/kayanaut/humanoid-logistics-gate-recordings) | The 323 MCAP recordings behind Gates 2 to 4, for replay in Foxglove |
| [Tuning recordings](https://huggingface.co/datasets/kayanaut/humanoid-logistics-tuning-recordings) | 524 MCAP recordings from development runs, failures included, and those behind Gate 1 |
| [Feasibility report](feasibility_report.md) | What would a real G1 need, and which limits stay? |
| [Hazard log](safety/hazard_log.md) | Which hazards are controlled, with which evidence, and which stay open |
| [Release notes](releases/) | What each tag, from v0.1.0 to v4.0.0, delivered |
| [Faults along the way](errors_challenges_along_the_way.md) | Which faults we met, what caused them and how we fixed them |

The performance reports record the measurements between gates, in phase order:

| Phase | Reports |
|---|---|
| P0 | [Baseline](performance/p0_baseline.md): the laptop runs the full simulation in real time |
| P1 | [Cell](performance/p1_cell.md) · [Campaign speed-up](performance/p1_campaign_speedup.md) · [Contact tuning](performance/p1_contact_tuning.md) · [Squeeze spike](performance/p1_squeeze_spike.md) |
| P2 | [First delivery](performance/p2_first_delivery.md) · [Baseline](performance/p2_baseline.md) · [Navigation](performance/p2_navigation.md) · [Parking tolerance](performance/p2_parking_tolerance.md) · [Recovery](performance/p2_recovery.md) |
| P3 | [Pilot](performance/p3_pilot.md) · [Velocity envelope](performance/p3_velocity_envelope.md) · [Contact alignment](performance/p3_alignment.md) · [Transfer decision](performance/p3_transfer_decision.md) · [Navigation](performance/p3_navigation.md) |
| P4 | [Payload](performance/p4_payload.md) · [Approach](performance/p4_approach.md) · [Stopping](performance/p4_stopping.md) · [Delivery](performance/p4_delivery.md) |
| P5 | [Network](performance/p5_network.md) |

## Contribute: four documents set the rules

| Document | It answers |
|---|---|
| [CONTRIBUTING](../CONTRIBUTING.md) | Which checks a pull request must pass, and how to write commits |
| [Roadmap](roadmap.md) | Which phases remain, which gate rules apply, and what a gate must update (§2) |
| [Dependency register](dependency_register.md) | Which dependencies the project uses, at which version and under which license |
| [Literature review](literature_review.md) | Which projects and papers shaped the design, as of 2026-12-07 |

## Keep it current: CI checks the documents on every run

`python3 scripts/ci/check_docs.py` runs in CI before the build. It fails on a broken link or anchor, on an unreferenced image, on a tag without a release note, and on a dependency missing from the register. It warns when a dated status line is more than 30 days older than the newest gate report.

The [archive](archive/README.md) keeps documents for their history only, such as the original project brief.
