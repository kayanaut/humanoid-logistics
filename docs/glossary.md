# Glossary: every code in these documents names a phase, a gate, a plan item or a layer

The documents use short codes, such as P3, Gate 3, WP3.6 or H8. This page explains each code in one line and links its definition. G1 alone always means the Unitree G1 robot; a gate is always written "Gate 1".

## Phases and gates mark the project's progress

| Term | Meaning | Defined in |
|---|---|---|
| P0–P5 | The six project phases: foundations, standing pick, delivery on a planar base, walking, walking with a box, real-robot readiness | [Roadmap §4](roadmap.md#4-phases-in-detail) |
| Gate 0–4 | The check at the end of P0–P4; a gate passes when every criterion is met | [Roadmap §2](roadmap.md#2-how-to-read-this-roadmap) |
| G0–G4 | Older spelling of Gate 0–4; it survives in file names such as `G3_report.md` | [Gate reports](gates/) |
| G1 | The Unitree G1 29-DoF humanoid robot that the simulation models | [hl_description](../src/hl_description/README.md) |
| MVP | The minimum viable demonstrator: the P2 delivery on the planar base | [Roadmap §3](roadmap.md#3-phase-plan-and-critical-path) |
| v0.1.0, v1.0.0, v2.0.0, v3.0.0, v4.0.0 | The release tags after Gate 0, Gate 1, Gate 2, Gate 3 and Gate 4 | [Release notes](releases/) |

## Plan items carry a letter and a number

| Term | Meaning | Defined in |
|---|---|---|
| WP*p*.*n* | Work package *n* of phase *p*; WP3.6 is the sixth work package of P3 | [Roadmap §4](roadmap.md#4-phases-in-detail) |
| Q*n* | An open question for the maintainers, such as Q6 on the mission-time target | [Roadmap §8](roadmap.md#8-open-questions) |
| R*n* | A project risk with its mitigation | [Roadmap §7](roadmap.md#7-risk-register) |
| H*n* | A hazard in the hazard log, such as H8 for a fall while walking | [Hazard log](safety/hazard_log.md) |
| ADR-*n* | An architecture decision record, such as ADR-5 for the locomotion modes | [Architecture §13](architecture.md#13-architecture-decision-records-adr-log) |
| T1–T3 | The three safety tiers: controller, supervisor and mission | [Architecture §8](architecture.md#8-safety-architecture) |

## L0–L5 are layers; the locomotion modes have names

The layer codes L0–L5 number the runtime layers, from the Gazebo world (L0) to the mission API (L5). Older records also numbered the locomotion modes L0–L3, which clashed with the layers. The documents now name the modes instead.

| Term | Meaning | Defined in |
|---|---|---|
| L0–L5 | Layers: simulation, platform and HAL, real-time control, robot intelligence, orchestration, application | [Architecture §4](architecture.md#4-layered-architecture) |
| Pinned | Mode with the pelvis welded to the world; `locomotion_mode:=pinned`; old code L0; used in P1 | [Architecture §5.1](architecture.md#51-locomotion-modes) |
| Planar base | Mode with three virtual joints that glide the pelvis; `locomotion_mode:=planar`; old code L1; used in P2 | [Architecture §5.1](architecture.md#51-locomotion-modes) |
| Walking | Mode with a floating base and the learned policy; `locomotion_mode:=dynamic`; old code L2; used in P3 | [Architecture §5.1](architecture.md#51-locomotion-modes) |
| Walking with payload | Planned mode for P4; old code L3 | [Architecture §5.1](architecture.md#51-locomotion-modes) |
| Kinematic locomotion | How reports name a planar-base run, so it is never mistaken for walking | [Architecture §5.1](architecture.md#51-locomotion-modes) |
| `planar base (L1)`, `walking (L3)` | Labels in the KPI table of `kpi_logger.py`; they keep the old mode codes, and `walking (L3)` means the walking mode | [Demo runbook](runbooks/demo.md) |

## Mission settings tag every result

| Term | Meaning | Defined in |
|---|---|---|
| `physics` grasp | The palms hold the box by contact forces alone | [Architecture §5.2](architecture.md#52-grasp-modes) |
| `assisted` grasp | A simulated joint fixes the box to one palm after both palms touch it | [Architecture §5.2](architecture.md#52-grasp-modes) |
| `object_source` | Where box poses come from: `sim_ground_truth`, `fiducial`, or the planned `learned` detector | [Architecture §5.3](architecture.md#53-perception-sources) |
| Seed | The number that fixes a trial's random layout, so a rerun repeats it | [Roadmap §2](roadmap.md#2-how-to-read-this-roadmap) |
| Campaign | A batch of trials on a range of seeds, run from a copied source tree | [Gate 3 report](gates/G3_report.md) |
| Unused seed | A seed that no tuning has touched; gates run only on unused seeds | [Roadmap §2](roadmap.md#2-how-to-read-this-roadmap) |

## Measurements have fixed definitions

| Term | Meaning | Defined in |
|---|---|---|
| RTF | Real-time factor: simulated time divided by wall time; 1.0 is real time | [Dev runbook §7](runbooks/dev_environment.md#7-the-reference-laptop-runs-one-walking-simulation-at-a-time-near-real-time) |
| Wilson interval | The 95% confidence interval of a success rate; in the 20-trial campaigns of Gate 3 it spanned 16–23 points | [Roadmap §2](roadmap.md#2-how-to-read-this-roadmap) |
| Velocity RMSE, averaged | Root-mean-square gap between commanded and measured pelvis velocity, after a 1 s moving average; the Gate 3 measure | [Gate 3 report](gates/G3_report.md) |
| Velocity RMSE, unaveraged | The same gap per sample, which also counts the sway of every step | [Gate 3 report](gates/G3_report.md) |
| KPI | A key performance indicator with a fixed definition | [Roadmap §5](roadmap.md#5-kpi-definitions) |
| MCAP | The recording format of every trial; its SHA-256 hash sits in the evidence CSV | [Dev runbook §3](runbooks/dev_environment.md#3-a-trial-is-recorded-with-one-argument-and-replayed-in-foxglove) |
| HAL | Hardware abstraction layer: the Gazebo plugin that applies the motor PD law | [Architecture §6.3](architecture.md#63-hal-plugin-and-controllers-hl_gz_plugins-hl_control) |
