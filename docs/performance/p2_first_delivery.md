# The robot delivered 20 of 20 boxes from the table to the truck

The first P2 mission works: the robot goes to a table, picks a box, carries it 3.2 m and places it in a truck. All 20 seeded deliveries succeeded, and an independent audit confirmed all 20 recordings. The median mission took 47.2 s of simulation time, in a hall without obstacles.

P1 proved the pick and the place with a robot welded to one spot. This milestone moves the robot between two stations, on a simulated base that glides instead of walking. It is an early indicator for Gate 2 and does not replace the gate, which needs 50 trials on unused seeds. Since then, the robot [finds its own way](p2_navigation.md) and [recovers from faults](p2_recovery.md).

[![Looping replay of one delivery: the robot lifts the box at the table, carries it across the hall and places it in the truck](../media/p2/seed-3-delivery.gif)](../media/p2/seed-3-delivery.mp4)

*Seed 3 at four times real speed. The robot glides on a virtual base and does not walk yet.*

## The first run lost one mission, and the second run lost none

Two local workers ran seeds 0–19 with camera, LiDAR and marker perception. The first run lost seed 3 to a start-up fault. We fixed the fault and ran all 20 seeds again on the final code.

| Measure | First run | Final run |
|---|---:|---:|
| Successful deliveries | 19 of 20 | 20 of 20 |
| 95% Wilson interval | 76.4–99.1% | 83.9–100% |
| Median mission time (simulation) | 46.8 s | 47.2 s |
| Largest placement error | 4.41 mm, 0.61° | 4.09 mm, 0.71° |
| Largest parking error | 5.0 mm | 5.0 mm |
| Median marker error | 4.69 mm, 0.100° | 4.61 mm, 0.103° |
| Forced Gazebo shutdowns | 2 of 20 | 1 of 20 |
| Safety stops | 0 | 0 |

**Seed 3 failed before its first step.** The mission began before the walking skill knew the robot's position on the map. The skill now waits up to 10 s for this position, and a test sends it late on purpose ([cause and fix](../errors_challenges_along_the_way.md#p2-one-delivery-started-to-walk-before-the-robot-knew-where-it-stood)).

The eight P1 regression seeds also passed on the final code, so the stationary mission still works.

## Moving takes 61% of the mission

| Step | Median time | What the robot does |
|---|---:|---|
| Go to the table | 4.7 s | moves to a waypoint in front of the table |
| Approach the box | 3.7 s | parks 0.30 m in front of the measured box |
| Pick | 10.5 s | grasps, lifts and checks the box |
| Leave the table | 2.9 s | steps back 0.5 m |
| Go to the truck | 11.1 s | carries the box to the truck |
| Approach the slot | 4.0 s | parks 0.33 m in front of the slot |
| Place | 8.0 s | lowers and releases the box |
| Leave the truck | 2.3 s | steps back 0.35 m |
| Check the delivery | 0.2 s | measures where the box stands |

The robot covered 5.6 m per mission at up to 0.41 m/s. Faster moves between the stations would therefore save more time than faster arms.

**Heavy boxes slow the place.** It took 6.1 s with the lightest box (0.6 kg) and 16.2 s with the heaviest (2.0 kg). The loaded arms need longer to stand still, and the skill waits for that. This made seed 8 the slowest mission in both runs, at 56.6 s in the final run.

## These timings led to the Gate 2 time target

The roadmap left the mission-time target open until the first timed missions (Q6). These 20 deliveries took a median of 47.2 s, in a hall without obstacles.

The target is now [75 s with two unknown obstacles](p2_navigation.md#gate-2-allows-75-s-until-the-box-is-delivered). It uses simulation time, because wall time follows the load on the laptop and says little about the robot.

## The robot stopped within 42 mm, with and without the box

The simulator test presses the E-stop once on the way to the table and once on the way to the truck. It also commands 5 m/s to check the speed limits.

| Check | Measured | Limit |
|---|---:|---:|
| Stopping distance at 0.35 m/s, empty hands | 42 mm | 158 mm |
| Stopping distance at 0.35 m/s, with the box | 41 mm | 158 mm |
| Time to standstill | 0.24 s | – |
| Box slip in the hands during the stop | 0.9 mm | – |
| Top speed forward, under a 5 m/s command | 0.504 m/s | 0.5 m/s |
| Top speed sideways | 0.202 m/s | 0.2 m/s |
| Top turning speed | 0.603 rad/s | 0.6 rad/s |

Both missions ended `FAILED`. Today an E-stop only [pauses a mission](p2_recovery.md#after-an-e-stop-the-operator-decides-when-the-robot-goes-on). The robot then ignored further commands until the reset. The measured speeds pass the controller limits by at most 1%, which is the overshoot of the drive.

## The simulation kept up, with little reserve on a busy laptop

The real-time factor had a median of 0.88, and 18 of 20 missions stayed above our target of 0.8. Seeds 12 and 13 reached 0.79. Repeated alone, they reached 0.81 and 0.85.

The first two missions reached 0.99, and the first run had a median of 0.97. Desktop programs were active right after the run, so other load on the laptop is the likely reason. It changed no outcome.

## Limits

- **The robot glides.** Three virtual joints move the pelvis, and the legs hold still. Walking follows in P3.
- **The robot sees no obstacles.** It follows fixed waypoints through a hall that contains only the table and the truck. Nav2 replaced them in the next step.
- **A simulated attachment holds the box.** It closes only after both palms touch the box.
- **A failed step ends the mission.** Only the pick and the place have one retry. The next step added a recovery for each failure.
- **The seeds are known.** Seeds 0–19 guided our tuning, while Gate 2 uses seeds 100–149, which stay unused until then.
- **Gazebo ignored the stop signal once.** This happened after seed 0 had finished, and its recording is complete. The cause is still unknown.

## Reproduce the deliveries from a copied tree

```bash
cd "$(scripts/campaign_tree.sh my_delivery)"
python3 scripts/freeze_p1_snapshot.py --mission delivery --output-dir build/snap \
  --seeds 0-19 --cpu-quota 8 --domain-base 60
python3 scripts/run_p1_local_array.py --mission delivery --seeds 0-19 --workers 2 \
  --domain-base 60 --output build/runs/delivery --run-id delivery \
  --snapshot-manifest build/snap/baseline_snapshot.json
scripts/dev.sh cpu-run "python3 src/hl_experiments/scripts/audit_p1.py \
  build/runs/delivery/local_array.json"
scripts/dev.sh sim-test hl_bringup   # includes the speed limits and the stops
```

The 20 deliveries took 13.8 min with two workers.

## Evidence

| File | Content |
|---|---|
| [delivery.csv](../gates/evidence/p2/delivery.csv) · [delivery.json](../gates/evidence/p2/delivery.json) | final run, per seed and as a summary |
| [delivery_snapshot.json](../gates/evidence/p2/delivery_snapshot.json) | frozen settings and file hashes of the final run |
| [delivery_first_run.csv](../gates/evidence/p2/delivery_first_run.csv) · [delivery_first_run.json](../gates/evidence/p2/delivery_first_run.json) | first run, with the failed seed 3 |
| [planar_base.json](../gates/evidence/p2/planar_base.json) | speed limits and E-stop measurements |
| [p2_parking_tolerance.md](p2_parking_tolerance.md) | how precisely the robot must park |
