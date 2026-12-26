# With its true pose, the walking robot delivers boxes up to 1 kg; with AMCL, it has not yet

With boxes of up to 1 kg, the walking robot delivered in 6 of 6 new scenes with the true box position. With the camera, it delivered in 6 of 6 more, once its viewing distances were right. Both sets took the robot's pose from the simulator.

With AMCL as the source of the pose, none of 12 scenes ended in a delivery. A defect in our pick skill stopped five of the last six, and it may have affected the first six as well. The runs therefore do not show whether localization is good enough.

The 50-trial campaign of Gate 4 waits for that fix and for a new set of localized runs.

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

Five runs never started their mission. On seeds 7, 9 and 11, two simulators wanted the same port for the tree viewer; the table counts their repeats without the viewer. On seeds 13 and 40, Nav2 did not start, and the table counts both as failures.

The robot never fell; its pelvis stayed at 0.67 m or higher. The 12 deliveries on seeds 6–11 and 24–29 took 97 to 240 s and ended within 9 mm of the slot.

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

The hall is probably too empty for AMCL. It holds only a table and a truck, while the [Gate 3 hall](../gates/G3_report.md) has walls and racks.

## The pick skill mixed the true box pose with the estimated robot pose

On seeds 36 to 39 and 41, the robot parked correctly, grasped the box and lifted it. The box stood 0.29 to 0.33 m ahead, as in the successful runs. The next move, which draws the box towards the torso, then failed every time.

**Cause.** After the grasp, the skill takes the box pose from the simulator and the robot pose from AMCL. The error of AMCL then looks like a shifted box: the skill saw it 0.36 to 0.39 m ahead. It planned to pull the hands 12 to 15 cm back instead of 5 to 9 cm, which the arms cannot do.

**Check.** We solved the five moves again without the simulator. With the pose that the skill had used, all five failed; with the true pose, all five succeeded.

**Second defect.** After such a failure, the mission sends the robot to approach the box again, although the robot holds it. On seeds 37 and 38, the robot backed away from its own box for 90 s and walked 9 to 10 m.

Both defects are still open. With the true robot pose, the first one has no effect, so the other results stand.

## A footprint made for the planar robot stopped the first two runs

While the robot holds a box, Nav2 plans with a longer footprint. It reached 54 cm ahead, but the tucked box and the hands reach only 38 cm. With a footprint of 45 cm, the third run on seed 0 delivered its 1.68 kg box in 307 s.

## Limits

- **Few scenes.** Six runs per step give a rough success rate, not a gate result.
- **Assisted grasp.** The box was fixed to one wrist after the hands reached it. No physics grasp has run while walking.
- **Light boxes.** The success holds up to 1.0 kg.
- **No obstacles.** The new footprint has not met an unknown obstacle.

[p4_delivery.json](p4_delivery.json) holds every step and event of the runs, and the hash of each recording.
