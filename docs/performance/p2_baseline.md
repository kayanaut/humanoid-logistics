# The stabilised stack completes 50 of 50 seeded missions

Use this tree as the starting point for the planar base. All 50 seeded missions succeeded, and an independent audit confirmed all 50 recordings. The fixes remove five timing faults; nine runs still needed a forced Gazebo shutdown.

P1 passed Gate 1 with 48 of 50 missions. Its two failures and several repeats looked like host overload, so results could change with the machine's load. This baseline shows which faults we removed, and what remains before P2 adds motion.

## Every mission met the Gate 1 criteria

Four local workers ran seeds 0–49 in 713.1 s on the reference laptop, with the camera and LiDAR on. The [per-seed results](../gates/evidence/p2/baseline.csv), [summary](../gates/evidence/p2/baseline.json) and [frozen settings](../gates/evidence/p2/snapshot.json) are in the repository.

| Measure | G1, 2026-12-12 | This baseline, 2026-12-16 |
|---|---:|---:|
| Successful missions | 48 of 50 | 50 of 50 |
| 95% Wilson interval | 86.5–98.9% | 92.9–100% |
| Largest placement error | 6.38 mm | 5.14 mm |
| Largest placement yaw error | 0.80° | 0.92° |
| Median fiducial error | 4.56 mm, 0.120° | 4.56 mm, 0.111° |
| Forced Gazebo shutdowns | 3 of 50 | 9 of 50 |
| Safety stops | 0 | 0 |

Two more successes in 50 do not prove a higher success rate, because the two intervals overlap. The evidence for the fixes is the cause of each fault, and a test that reproduces it.

## Five faults had looked like host overload

| Fault | Effect | Fix |
|---|---|---|
| MoveIt canceled moves 0.5 s after their planned end | Shelf moves failed by chance on seeds 38, 43 and 44 | The trajectory controller decides |
| `move_group` started a move before its first `/clock` message | Seed 4 lost its first move | The same fix |
| Gazebo's attachment report got lost | The skill failed while the box hung from the wrist | The grasp assist asks for a new report after 1 s |
| A pending controller check blocked the E-stop reset | The robot stopped safely, but needed a restart | The supervisor finishes the check while stopped |
| The recorder missed messages that are sent once | The audit could not confirm one mission | The recorder requests earlier messages |

The [challenges log](../errors_challenges_along_the_way.md) gives the symptom, cause and fix of each fault. Version 1.0.0 contains all five.

Seeds 4, 38, 43, 44 and 48 ran three times each, before and after the first fixes. The old tree completed 14 of 15 missions with 2 MoveIt timeouts, and the fixed tree completed 15 of 15 with none. The [comparison](../gates/evidence/p2/timeout_seeds.csv) lists every run.

## Simulation time now decides each outcome

Skills and missions now measure their deadlines in simulation time. A wall-clock limit, ten times as long, only catches a simulation that stands still. Each KPI row records both clocks and the real-time factor.

| Mission time | Minimum | Median | Maximum | Correlation with the real-time factor |
|---|---:|---:|---:|---:|
| Simulation time | 16.0 s | 18.7 s | 22.3 s | 0.20 |
| Wall time | 17.3 s | 24.6 s | 41.4 s | −0.95 |

The real-time factor ranged from 0.42 to 0.99 with a median of 0.78. Wall time therefore measures the load on the laptop, while simulation time measures the robot. The Gate 2 mission-time target (Q6) must use simulation time.

## Two faults remain, and neither changed an outcome

**Gazebo ignored the stop signal in nine runs:** seeds 11, 18, 20, 22, 28, 29, 35, 42 and 48. The cause is unknown. Each recording had closed before the forced stop, and the audit confirmed it.

We also changed how we count these runs. Gate 1 repeated a seed after a forced shutdown; the runner now keeps the result and reports the count separately. Under the Gate 1 rule, these nine seeds would have needed a repeat.

**MoveIt lost the first move of seed 13.** It had not yet found the trajectory controller, so it gave up before the arms moved. The mission's automatic retry started 0.4 s later and succeeded. Since the first delivery milestone, the skill server repeats a first move that `move_group` refuses before the arms start (`test_moveit_executor.py`).

## Reproduce the baseline from a copied tree

`campaign_tree.sh` copies and builds the working tree in about 17 s. You can then edit the original while the campaign runs.

```bash
cd "$(scripts/campaign_tree.sh my_baseline)"
python3 scripts/freeze_p1_snapshot.py --output-dir build/snap --seeds 0-49 \
  --cpu-quota 8 --domain-base 60
python3 scripts/run_p1_local_array.py --seeds 0-49 --workers 4 --domain-base 60 \
  --output build/runs/baseline --run-id baseline \
  --snapshot-manifest build/snap/baseline_snapshot.json
scripts/dev.sh cpu-run "python3 src/hl_experiments/scripts/audit_p1.py \
  build/runs/baseline/local_array.json"
```

Seeds 0–49 have guided our tuning, so this result does not predict performance on new seeds. Gate 2 uses seeds 100–149, which we keep unused until then.
