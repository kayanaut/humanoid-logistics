# P2 passes Gate 2 with 50 of 50 deliveries and 65 of 65 faults as expected

The robot delivered 50 of 50 boxes on seeds 100–149, around two unknown obstacles per hall, after a median of 68.65 s. Of 65 missions with an injected fault, all 65 ended as expected. The measured criteria pass with margin, so P2 can close and the MVP is complete.

One check remains with the owner. The Stakeholder layout passes its tests, but nobody has yet looked at it in the Foxglove desktop app. Tag v2.0.0 after that look.

## Five criteria have recorded evidence, and one visual check is open

| Criterion | Measured result | Evidence |
|---|---|---|
| ≥ 80% success over 50 randomised trials | 50 of 50 (100%). The 95% Wilson interval spans 92.9% to 100%. | [Per-seed results](evidence/p2/g2_delivery.csv) |
| Median ≤ 75 s of simulation time until the box is delivered and checked | 68.65 s. The 90th percentile is 71.27 s and the slowest delivery took 73.52 s. | [Summary](evidence/p2/g2_delivery.json) |
| ≥ 90% of injected faults end as expected | 65 of 65 (100%). The 95% Wilson interval spans 94.4% to 100%. | [Per-mission results](evidence/p2/g2_faults.csv) |
| Stakeholder demo from one command | `scripts/demo.sh 3` recorded a successful delivery of 100.5 MiB with image, map, LiDAR cloud, mission status and a KPI table. Tests check every topic of the layout against that recording. The look in Foxglove is open. | [Runbook](../runbooks/demo.md) |
| Architecture, ADRs and runbooks are current | The recovery matrix and safety rules describe the obstacle check, ADR-16 records it, the demo runbook is new, and the hazard log is at v1.4. | [Architecture](../architecture.md), [hazard log](../safety/hazard_log.md) |

## All 50 deliveries on unused seeds succeeded in one run

Seeds 100–149 guided no tuning, and each ran once. We reran no seed. The campaign used the frozen code, assisted grasp, fiducial perception, both sensors and `obstacles:=2`.

| Measure | Result |
|---|---|
| Missions that ended `SUCCEEDED` | 50 of 50 |
| Box delivered and checked (simulation time) | median 68.65 s, 90th percentile 71.27 s, maximum 73.52 s |
| Whole mission including the walk back | median 88.8 s, 90th percentile 91.8 s |
| Final box position error | median 1.5 mm, maximum 4.0 mm; yaw at most 0.69°, tilt below 0.001° |
| Parking error at both stations | at most 5 mm ahead and 0.8 mm aside |
| Recoveries needed | 0 in 50 missions |
| Real-time factor | median 0.93, minimum 0.82 |
| Recordings audited | 50 of 50, no errors |

The first criterion counts the steps `walk_to_table` to `check_delivery`. Their medians were 9.3 s, 3.7 s, 10.6 s, 2.9 s, 27.8 s, 4.0 s, 7.8 s, 2.9 s and 0.1 s. The walk to the truck takes 27.8 s, 40% of the delivery, because the robot detours 2.4 times the straight line around the obstacles.

### The robot passed every obstacle without contact, with small margins at the truck wheel

We measured the gap between the robot body and every piece of furniture from the recorded poses. All 150 walks kept a positive gap.

| Walk | Smallest gap | Nearest object |
|---|---:|---|
| To the table | 15.1 cm | an unknown obstacle |
| To the truck, with the box | 6.2 cm | an unknown obstacle |
| Back to the start | 2.9 cm | the left wheel of the truck |

In 12 of 50 walks back, the robot passed the left wheel within 5 cm. The earlier navigation report did not measure this gap, because the wheels were not part of the scene model. The [walk list](evidence/p2/g2_walks.csv) holds every gap.

## All 65 injected faults ended as expected

Nine faults ran on seeds 100–104, and the E-stop and the pause on seeds 100–109. The seed draws the moment of each fault.

| Fault | Expected end | As expected | Median mission time |
|---|---|---:|---:|
| Camera detector silent for a while | delivers the box | 5 of 5 | 99.8 s |
| Camera detector stays silent | stops with `NO_OBJECT` | 5 of 5 | 57.3 s |
| LiDAR silent for a while | delivers the box | 5 of 5 | 81.6 s |
| Odometry lost | stop lock, then reset and resume: delivers the box | 5 of 5 | 80.4 s |
| Wall across the hall for 25 s | delivers the box | 5 of 5 | 103.2 s |
| Wall stays | box back on the table, `NAV` | 5 of 5 | 88.4 s |
| Pallet stays behind the robot after the pick | the robot stands still, `APPROACH` | 5 of 5 | 79.9 s |
| Box falls back onto the table | picks again and delivers | 5 of 5 | 84.3 s |
| Box falls on the floor | stops with `DROP` | 5 of 5 | 31.7 s |
| E-stop | stop lock, then reset and resume: delivers the box | 10 of 10 | 74.9 s |
| Pause for a while, then resume | delivers the box | 10 of 10 | 74.7 s |

The pallet fault is new. In all five missions, the retreat from the table stopped after 3 s of simulation time, with the robot 0.41–0.59 m from the pallet. Each mission ended with the code `APPROACH`, and the robot stood still with the box in its hands ([mechanism](../performance/p2_recovery.md#a-pallet-behind-the-robot-stops-the-retreat)).

## The code changed after the P2 results, and the gate ran on the final code

Four changes followed the first P2 campaigns. The gate measured all of them.

1. **An obstacle check for the last metre.** The approach and the retreat bypass the collision monitor, so they read the LiDAR cloud ([hazard H22](../safety/hazard_log.md), ADR-16).
2. **The truck wheels on the map.** The wheels reach 0.2 m beyond the deck, and the check had taken them for obstacles.
3. **A new fault.** `retreat_blocked` tests the obstacle check in the simulator.
4. **The Stakeholder demo.** A KPI table on `/diagnostics`, a Foxglove layout and `scripts/demo.sh`.

The checks on this tree passed before the campaigns started ([details](evidence/p2/g2_checks.md)). The simulator tests passed 15 of 15. The P1 regression passed 8 of 8 on seeds 0, 1, 4, 6, 38, 43, 44 and 48. Local CI passed 1008 tests with 0 failures.

The obstacle check stopped no delivery. No skill ended with a "blocked" message, and every retreat took 2.9 s.

## Six limits remain

- **The robot glides on a virtual base.** It knows its position exactly, and it does not walk. P3 replaces both.
- **A simulated attachment holds the box.** All 50 deliveries used the assisted grasp and fiducial markers.
- **Five missions per fault leave wide intervals.** One fault alone has a 95% Wilson interval of 56.6% to 100%.
- **Gazebo ignored the stop signal in 3 of 115 simulations,** in seeds 100 and 127 of the deliveries and in one LiDAR fault mission. Each mission had ended, each recording closed, and the cause is still unknown.
- **The fault campaign ran slower than real time.** Its median real-time factor was 0.96, but 27 of 65 missions stayed below our target of 0.8, down to 0.56. No outcome changed, because deadlines count simulation time.
- **A pallet that leaves from behind the robot stays in the costmap.** The LiDAR does not look backward, so the robot finds no way home. The variant `retreat_blocked_briefly` failed in 4 of 5 missions, and we dropped it ([cause](../errors_challenges_along_the_way.md#p2-a-pallet-that-had-left-stayed-in-the-costmap-behind-the-robot)).

The Foxglove buttons for E-stop, reset, pause and resume work through a real bridge in tests. Nobody has clicked them in the app.

## Reproduce the gate from a copied tree

```bash
cd "$(scripts/campaign_tree.sh g2)"
python3 scripts/freeze_p1_snapshot.py --mission delivery --output-dir build/snap_g2 \
  --seeds 100-149 --cpu-quota 8 --domain-base 60
python3 scripts/run_p1_local_array.py --mission delivery --seeds 100-149 --workers 2 \
  --launch-arg obstacles:=2 --domain-base 60 --output build/runs/g2 --run-id g2 \
  --snapshot-manifest build/snap_g2/baseline_snapshot.json
python3 scripts/run_fault_campaign.py --workers 2 --first-seed 100 --output build/runs/faults
```

The deliveries took 3076 s of run time with two workers, and the faults took 77 min. The CSV paths are relative to the copied tree, `build/campaigns/g2_final/`, on the measurement host.

The CSV and JSON files below are in git, and they carry a SHA-256 hash for every recording except the 65 fault missions. The MCAP recordings are public in the [gate recordings dataset](https://huggingface.co/datasets/kayanaut/humanoid-logistics-gate-recordings), and its manifest also lists the hashes of the fault missions. Rerunning the commands regenerates the recordings with the same seeds, but not with the same bytes.

The dataset keeps the file name of each recording, so a CSV row leads to its file.

## Evidence

| File | Content |
|---|---|
| [g2_delivery.csv](evidence/p2/g2_delivery.csv) · [g2_delivery.json](evidence/p2/g2_delivery.json) | the 50 deliveries per seed and as a summary, with recording hashes |
| [g2_delivery_snapshot.json](evidence/p2/g2_delivery_snapshot.json) | frozen settings and file hashes |
| [g2_faults.csv](evidence/p2/g2_faults.csv) · [g2_faults.json](evidence/p2/g2_faults.json) | the 65 fault missions |
| [g2_regression.csv](evidence/p2/g2_regression.csv) · [g2_regression.json](evidence/p2/g2_regression.json) | the eight P1 regression seeds |
| [g2_walks.csv](evidence/p2/g2_walks.csv) | time, path, speed and gap of the 150 walks |
| [g2_checks.md](evidence/p2/g2_checks.md) | simulator tests and local CI |
