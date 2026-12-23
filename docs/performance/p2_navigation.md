# The robot delivered 20 of 20 boxes around obstacles it had never seen

Nav2 now walks the robot between the table, the truck and its starting place. Each hall held two obstacles that are missing from the map. The robot delivered 20 of 20 boxes, touched no obstacle and returned to its start after a median of 86.8 s of simulation time.

The first delivery followed fixed waypoints through an empty hall. This milestone replaces them with Nav2 and adds the way back. Gate 2 then repeated the delivery on 50 unused seeds, and all 50 succeeded ([Gate 2 report](../gates/G2_report.md)).

[![Floor plan of three deliveries: the robot walks from the start to the table, around two obstacles to the truck, and back to the start](../media/p2/navigation_tracks.png)](../media/p2/navigation_tracks.png)

*Three deliveries from above. The planner learns about the grey obstacles only from the LiDAR.*

## Four runs found three problems, and the final run counted none

Two local workers ran seeds 0–19 with camera, LiDAR, varied light and two obstacles per hall. We changed the code after each run and then repeated all 20 seeds. The four runs delivered 76 of 80 boxes, and an independent audit confirmed all 20 recordings of the final run.

| Measure | First run | Second run | Third run | Final run |
|---|---:|---:|---:|---:|
| Successful deliveries | 18 of 20 | 20 of 20 | 18 of 20 | 20 of 20 |
| 95% Wilson interval | 69.9–97.2% | 83.9–100% | 69.9–97.2% | 83.9–100% |
| Median time until the box is delivered and checked | 68.2 s | 67.5 s | 67.7 s | 67.5 s |
| Median time until the robot is back | 87.1 s | 86.8 s | 87.1 s | 86.8 s |
| Largest placement error | 4.6 mm, 0.86° | 3.1 mm, 0.53° | 3.8 mm, 0.69° | 3.6 mm, 0.58° |
| Largest parking error | 5.0 mm | 4.9 mm | 4.9 mm | 4.9 mm |
| Median marker error | 4.81 mm, 0.135° | 4.86 mm, 0.148° | 4.90 mm, 0.140° | 4.80 mm, 0.150° |
| Safety stops | 0 | 0 | 0 | 0 |
| Forced shutdowns | 1 of 20 | 1 of 20 | 2 of 20 | 2 of 20 |

None of the four failures happened while the robot moved or held a box. Two missions never started, and two ended correctly before a program refused to stop.

- **First run, seed 0 never started.** The answer to the mission goal was lost on its way. The sender now repeats a goal without an answer ([cause and fix](../errors_challenges_along_the_way.md#p2-one-lost-answer-kept-a-mission-from-ever-starting)).
- **Third run, seed 1 never started.** Nav2 did not load, because another answer was lost. Nav2 now loads without such answers ([cause and fix](../errors_challenges_along_the_way.md#p2-nav2-never-started-because-launch-waited-for-a-lost-answer)).
- **First run, seed 16, and third run, seed 7, did not stop.** Both delivered the box, but the LiDAR filter ignored the stop signals. Every Python node now ends within 3 s ([cause and fix](../errors_challenges_along_the_way.md#p2-a-python-node-ignored-the-stop-signals)).

The eight P1 regression seeds and all 15 simulator tests also passed on the final code.

## The simulation slowed down from run to run

| Run | First | Second | Third | Final |
|---|---:|---:|---:|---:|
| Median real-time factor | 0.95 | 0.88 | 0.79 | 0.69 |

Our target is 0.8, and 14 of the 20 missions in the final run stayed below it. **The cause is not proven yet.** Heat is the first suspect: within the final run, the factor jumped from 0.65 to 0.85 at seed 14 on identical code. The processor reached 94 °C, and its clock swung between 0.9 and 3.0 GHz.

The mission times do not depend on this factor, because every deadline of a skill and every time in this report uses simulation time. A direct comparison of the second and the final code on a cool laptop comes next.

## The detour to the truck takes most of the extra time

| Step | Median time | What the robot does |
|---|---:|---|
| Walk to the table | 8.7 s | follows Nav2 to 0.5 m in front of the table |
| Approach the box | 3.7 s | parks in front of the measured box |
| Pick | 10.5 s | grasps, lifts and checks the box |
| Leave the table | 2.9 s | steps back |
| Walk to the truck | 27.4 s | carries the box around the obstacles |
| Approach the slot | 3.8 s | parks in front of the slot |
| Place | 7.9 s | lowers and releases the box |
| Leave the truck | 2.9 s | steps back |
| Check the delivery | 0.1 s | measures where the box stands |
| Lower the arms | 3.6 s | brings the arms to the walking posture |
| Walk to the start | 15.7 s | returns with empty hands |

The box arrived 20.3 s later than in the [first delivery](p2_first_delivery.md), which took 47.2 s. The walk to the truck causes 16.3 s of that, because the obstacles stand on the direct way. In 14 of 20 halls of the second run, the robot took the long way past its start: about 5 m instead of 2.2 m in a straight line.

## Gate 2 allows 75 s until the box is delivered

The project owner set the target on 2026-12-16 ([question Q6](../roadmap.md#8-open-questions)). The median time until the robot has checked the delivered box may reach 75 s of simulation time, with two unknown obstacles. This leaves 7.5 s above today's 67.5 s. The target applies to the median: one of the 20 missions needed 75.8 s.

An earlier proposal of 60 s came from a hall without obstacles and a mission that ended at the truck. The target therefore names the hall and the moment when the clock stops.

## The robot keeps its distance from everything in the hall

This table comes from the second run; the analysis of the final run follows.

| Walk | Median time | Path compared with the straight line | Smallest clearance | Top speed |
|---|---:|---:|---:|---:|
| To the table | 9.1 s | 1.07 × | 14.3 cm | 0.31 m/s |
| To the truck, with the box | 27.1 s | 2.26 × | 7.9 cm | 0.32 m/s |
| To the start | 16.0 s | 1.69 × | 8.6 cm | 0.35 m/s |

Clearance is the gap between the footprint, with its arms and the box, and the nearest object. The closest pass was at the table, on the way out with the box. The unknown obstacles were rarely the nearest object: the table or the truck was closer in 48 of 60 walks.

The scene model of this run did not contain the wheels of the truck, which reach 0.2 m beyond the deck. With the wheels in the model, the 50 walks back of Gate 2 passed the left wheel at a median of 6.7 cm and at least 2.9 cm ([Gate 2 report](../gates/G2_report.md#the-robot-passed-every-obstacle-without-contact-with-small-margins-at-the-truck-wheel)).

## Nav2 proved itself before it joined the mission

Nav2 could have failed with a robot this wide, so we tested it alone first. It walked 20 rounds of three legs each, with two unknown obstacles per round. All 60 legs arrived, and the closest pass was also 7.9 cm.

## Nav2 only has to stop within the reach of the approach

Nav2 stops within 0.10 m and 0.10 rad of its goal, and the approach skill corrects the rest with the camera. We started that skill from 31 wrong positions to see how much it corrects.

| Start error | Parked correctly up to | First failure |
|---|---:|---|
| Sideways | 0.5 m | none found |
| Turned | 30° | none found |
| Too close | 0.15 m | none found |
| Too far | 0.2 m | 0.3 m: the camera does not see the box |

The 28 successful starts ended 4–8 mm from the goal. Nav2's tolerance therefore leaves at least 0.1 m in the weakest direction.

## Limits

- **The robot glides.** It moves on three virtual joints, and walking follows in P3. Its speed limits come from the plan, not from a walking robot.
- **The robot knows its position exactly.** The virtual joints supply the position without drift, so this report says nothing about localization.
- **The obstacles stand still.** The only moving obstacle so far is the wall in the [recovery report](p2_recovery.md).
- **Nav2 does not guard the last 0.5 m.** The approach and the retreat move at 0.25 m/s at most without the collision monitor. They read the LiDAR cloud themselves (hazard H22, [ADR-16](../architecture.md#13-architecture-decision-records-adr-log)).
- **The seeds of this report are known.** Seeds 0–19 guided our tuning. Gate 2 used seeds 100–149.
- **Gazebo sometimes does not stop by itself.** It ignored the stop signals after seeds 11 and 18 of the final run, and Launch had to kill it. Both missions had already ended, and the cause is still unknown.

## Reproduce the deliveries from a copied tree

```bash
cd "$(scripts/campaign_tree.sh my_navigation)"
python3 scripts/freeze_p1_snapshot.py --mission delivery --output-dir build/snap \
  --seeds 0-19 --cpu-quota 8 --domain-base 60
python3 scripts/run_p1_local_array.py --mission delivery --seeds 0-19 --workers 2 \
  --launch-arg obstacles:=2 --domain-base 60 --output build/runs/navigation \
  --run-id navigation --snapshot-manifest build/snap/baseline_snapshot.json
scripts/dev.sh cpu-run "python3 src/hl_experiments/scripts/audit_p1.py \
  build/runs/navigation/local_array.json"
scripts/dev.sh cpu-run "python3 src/hl_experiments/scripts/navigation_report.py \
  build/runs/navigation/local_array.json --csv build/walks.csv --figure build/tracks.png"
```

## Evidence

| File | Content |
|---|---|
| [navigation_delivery.csv](../gates/evidence/p2/navigation_delivery.csv) · [navigation_delivery.json](../gates/evidence/p2/navigation_delivery.json) | the 20 deliveries of the final run, per seed and as a summary |
| [navigation_delivery_first_run.csv](../gates/evidence/p2/navigation_delivery_first_run.csv) · [navigation_delivery_first_run.json](../gates/evidence/p2/navigation_delivery_first_run.json) | first run, with the failed seeds 0 and 16 |
| [navigation_delivery_second_run.csv](../gates/evidence/p2/navigation_delivery_second_run.csv) · [navigation_delivery_second_run.json](../gates/evidence/p2/navigation_delivery_second_run.json) | second run |
| [navigation_delivery_third_run.csv](../gates/evidence/p2/navigation_delivery_third_run.csv) · [navigation_delivery_third_run.json](../gates/evidence/p2/navigation_delivery_third_run.json) | third run, with the failed seeds 1 and 7 |
| [navigation_delivery_snapshot.json](../gates/evidence/p2/navigation_delivery_snapshot.json) | frozen settings and file hashes |
| [navigation.csv](../gates/evidence/p2/navigation.csv) · [navigation_walks.json](../gates/evidence/p2/navigation_walks.json) | time, path, speed and clearance of every walk in the second run |
| [approach_capture.csv](../gates/evidence/p2/approach_capture.csv) | the 31 starts of the approach |
