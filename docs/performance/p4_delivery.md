# With AMCL, the walking robot delivers once it measures the truck with its LiDAR

With AMCL, the EKF and the camera, the walking robot delivered 6 of 6 boxes on the last set of new seeds. It did so after we fixed a pick defect and let the LiDAR measure the slot on the truck. The 50-trial result of Gate 4 stands in the [Gate 4 report](../gates/G4_report.md).

With the simulator's robot pose, it had already delivered 6 of 6 new scenes with the camera. Boxes weigh at most 1 kg. The grasp is assisted in every run of this note.

## Each step ran once on seeds that no earlier step had used

Every scene ran the [delivery mission](../../src/hl_orchestration/trees/deliver_box.xml) in Gazebo with an assisted grasp. A box counts as placed within 5 cm of its slot. The steps build on each other from top to bottom.

| Step | Seeds | Box | Box position | Robot pose | Delivered | Main cause of failure |
|---|---|---:|---|---|---:|---|
| First code | 1–5 | 1.1–1.9 kg | true | true | 2 of 5 | little room to turn, heavy box |
| Light box, more room, stop brake | 6–11 | 0.5–1.0 kg | true | true | 6 of 6 | – |
| Camera | 12–17 | 0.6–0.9 kg | camera | true | 0 of 6 | box out of sight |
| Camera, closer look at the table | 18–23 | 0.6–0.9 kg | camera | true | 1 of 6 | placed box out of sight |
| Camera, closer look at the truck | 24–29 | 0.5–0.9 kg | camera | true | 6 of 6 | – |
| AMCL | 30–35 | 0.6–0.8 kg | camera | AMCL | 0 of 6 | pose off by 8–12 cm at the pick |
| AMCL, outline map | 36–41 | 0.6–0.9 kg | camera | AMCL | 0 of 6 | pick skill mixed two poses |
| Pick fixed, truck measured | 42–47 | 0.5–0.9 kg | camera | AMCL | 4 of 6 | table taken for an obstacle; box out of view |
| Table and waist fixed | 900–905 | 0.5–1.0 kg | camera | AMCL | 6 of 6 | – |

Five runs never started their mission. On seeds 7, 9 and 11, two simulators wanted the same port for the tree viewer; the table counts their repeats without the viewer. On seeds 13 and 40, Nav2 did not start, and the table counts both as failures.

The robot never fell; its pelvis stayed at 0.67 m or higher. The 12 deliveries on seeds 6–11 and 24–29 took 97 to 240 s and ended within 9 mm of the slot. The 10 deliveries on seeds 42–47 and 900–905 took 100 to 148 s and ended within 18 mm.

Between the rows, we reran used seeds to check wiring and fixes; those runs do not count. Seeds 36 and 39 delivered 2 of 2. Seeds 36 and 37 then both stopped at the truck, and both delivered after the fix ([evidence](../gates/evidence/p4/)).

## A light box and more room removed the first failures

On seeds 1 to 5, heavy boxes and tight waypoints caused all three failures:

- **Seed 1, 1.07 kg.** After placing the box, the robot backed away. A corner of its footprint then lay on the truck, so the controller rejected every trajectory.
- **Seed 3, 1.86 kg.** The robot could not park at the truck in three attempts. It returned to 49 cm from the table, inside the 52 cm that the planner keeps clear.
- **Seed 4, 1.88 kg.** The robot walked 59 cm past its goal, 44 cm of it under a zero command, up to the truck. The recorded policy input was zero, so the policy ignored the stop.

The walking scenes now draw boxes of 0.5 to 1.0 kg, and the robot turns 0.7 m from the furniture instead of 0.5 m. A [brake](p4_stopping.md) pushes back if the robot walks on after a stop. It is a limit for now: the 2 kg target needs a grip with both hands.

## The assisted grasp loads one wrist up to its limit

The assisted grasp fixes the box to the right wrist, whose pitch motor gives at most 5 Nm. That motor stood at its limit for 1% of the time with 1.07 kg and for 58% with 1.86 kg. The wrist does not explain the overrun alone: seed 3 loaded it most, but overran by only 17 cm.

## The camera needed its own distances

The walking robot stands 6 cm lower than the planar one, so its camera sees less far. It loses a box on the table beyond 0.93 m, and on the highest truck deck beyond 0.67 m.

The waypoints did not respect these limits on seeds 12 to 23. Eight boxes stood within 17 mm of their slots, but the final check did not see them. The robot now looks from 0.40 m in front of the table station and checks from 0.25 m behind the truck station.

## AMCL moved the pose away from good odometry

The raw odometry stayed within 6 cm of the truth in the runs that we compared. AMCL then moved the pose by more than that, so it made the estimate worse.

| Map | Seeds | Error at the first pick | Largest error at a mission step |
|---|---|---:|---:|
| Solid furniture | 30–35 | 8–12 cm | 24 cm |
| Furniture outlines | 36–41 | 5–14 cm | 45 cm |

- **Solid map.** AMCL scored a scan point inside a block as well as one on its edge, so the pose slid towards the table. Three runs then found no plan for the lift, one lost sight of the box, and two found no free path at the truck. The defect below also touched the five runs that reached the pick, so we cannot blame AMCL alone.
- **Outline map.** The pose error did not shrink clearly. The largest errors, on seeds 37 and 38, came after the robot had walked 9 to 10 m backwards by mistake.

The hall is probably too empty for AMCL, without the walls and racks of the [Gate 3 hall](../gates/G3_report.md). In the later runs, the pose was still 4 to 12 cm off at the pick. The delivery therefore measures what it needs near each station.

## The pick skill mixed the true box pose with the estimated robot pose

On seeds 36 to 39 and 41, the robot grasped the box and lifted it, but the next move failed every time. After the grasp, the skill took the box pose from the simulator and the robot pose from AMCL. The error of AMCL then looked like a shifted box, 12 to 15 cm out of reach.

The skill now places the true box into the robot's own map, as an ideal sensor on the robot would see it. A second defect sent the robot to approach a box that it already held; it now only picks again. Both fixes have a test.

## The LiDAR measures the slot within 0.1 cm

A place needs the slot within 3 cm, and AMCL does not give that. `station_fit.py` therefore fits the LiDAR points on the truck walls to the known outline of the truck. `LocateSlot` hands the measured slot to `Place` and to the final check.

| Cloud noise per axis | Good fits | Position error at the truck |
|---|---:|---|
| none | 965 of 965 | median 0.03 cm, largest 0.1 cm |
| 1 cm | 965 of 965 | 95th percentile 0.15 cm |
| 2 cm | 650 of 965 | largest 0.7 cm |

The table comes from clouds of two recorded deliveries, with pose errors of up to 15 cm and 5° added. The fit rejects a cloud when too few points lie on the walls. The simulated LiDAR has no noise of its own.

## The same pose error then appeared as an obstacle and as a turned waist

**The truck and the table looked like obstacles.** The approach accepts points within 5 cm of mapped furniture, and AMCL was 10 to 12 cm off. All 628 points that we traced lay on the furniture itself.

At the truck, the check now also accepts furniture where the LiDAR measured the slot. At the table, it accepts points at the box's table height, up to 15 cm from the mapped table. The [hazard log](../safety/hazard_log.md) records what this cannot see.

**The camera looked past a placed box.** The pick had turned the waist by 37° to reach the box, and nothing turned it back. The mission now lowers the arms, which straightens the waist, before the final check.

## Two simulators needed 16 CPUs

Two walking deliveries ran at about 0.1 times real time with a quota of 8 CPUs. The container was throttled in 88% of the scheduling periods. With `P1_CPU_QUOTA=16`, the same two runs reached about 0.7 times real time.

## A footprint made for the planar robot stopped the first two runs

While the robot holds a box, Nav2 plans with a longer footprint. It reached 54 cm ahead, but the tucked box and the hands reach only 38 cm. With a footprint of 45 cm, the third run on seed 0 delivered its 1.68 kg box in 307 s.

## Limits

- **Assisted grasp.** The box is fixed to one wrist after the hands reach it. The [Gate 4 report](../gates/G4_report.md) gives the physics-only figures.
- **Light boxes.** The success holds up to 1.0 kg.
- **No obstacles.** No delivery has met an unknown obstacle while walking with a box.
- **Ideal sensors.** The LiDAR has no noise, and the box pose after the grasp comes from the simulator.

[p4_delivery.json](p4_delivery.json) holds every step and event of the runs up to seed 41, and the hash of each recording. The [Gate 4 evidence](../gates/evidence/p4/) covers the later runs.
