# The robot may park up to 3 cm too far away, but only 1.5 cm too close

Park the pelvis 0.30 m in front of the box and 0.33 m in front of the slot. From there the pick still works 3 cm too far away, 1.5 cm too close, 5 cm to the side and 12° turned. The approach skill parks within 5 mm, so it uses a third of the smallest margin.

In P1 the robot was welded in front of the table, and the pick was proven only for that place. A robot that walks never stops exactly where it should. This measurement came before the approach skill, because it decides how precisely the robot must park.

## Being too close costs more than being too far away

The sweep moves the robot off its parking pose and plans the complete skill there, with the same planner as the skill server. A sample passes when every stage has a solution that clears the body and the furniture by 5 mm. The [parking sweep](../../src/hl_experiments/scripts/parking_sweep.py) needs no simulator.

**The pick passed in 1,207 of 1,575 samples.** They cover three box types, three box angles, and five parking angles up to ±12°. The box stands 0.30 m ahead at the nominal pose.

| Sideways error | 8 cm far | 6 cm far | 4 cm far | 2 cm far | Nominal | 2 cm close | 4 cm close |
|---|---:|---:|---:|---:|---:|---:|---:|
| 0 cm | 5 of 45 | 35 of 45 | 45 of 45 | 45 of 45 | 45 of 45 | 45 of 45 | 45 of 45 |
| ±4 cm | 0 of 90 | 50 of 90 | 85 of 90 | 90 of 90 | 90 of 90 | 90 of 90 | 89 of 90 |
| ±8 cm | 0 of 90 | 40 of 90 | 60 of 90 | 80 of 90 | 88 of 90 | 90 of 90 | 90 of 90 |

Beyond 4 cm the arms cannot reach the far side of the box. The parking angle made no difference in this range, because the waist and the arms compensate for it.

**The place passed in 572 of 648 samples.** They cover two box types, decks at 0.75, 0.80 and 0.85 m, ±5 cm sideways and ±8°. The slot lies 0.33 m ahead.

| 4 cm far | 2 cm far | Nominal | 2 cm close | 4 cm close | 6 cm close |
|---:|---:|---:|---:|---:|---:|
| 106 of 108 | 108 of 108 | 108 of 108 | 108 of 108 | 102 of 108 | 40 of 108 |

Closer than 4 cm, the torso and the hips come too close to the deck.

## Gazebo confirms the range, except for the closest picks

The planner ignores how the arms sag and how the box shifts in the hands. Sixteen simulated runs therefore tested the corners of the range, each with several errors at once.

| Skill | Distance error | Sideways | Angle | Passed |
|---|---|---|---|---:|
| Pick | 3 cm far | ±5 and ±8 cm | ±12° | 4 of 4 |
| Pick | 1.5 cm close | ±5 cm | ±12° | 4 of 4 |
| Pick | 3 cm close | ±5 and ±8 cm | ±12° | 2 of 4 |
| Place | 4 cm far and 4 cm close | 0 cm | ±8° | 4 of 4 |

In both failures the robot stood 3 cm too close, to the right of the box and turned towards it. One missed the 5 mm between arm and body by less than 0.5 mm. The other found no way to lift the box past the body. The sweep had passed such poses, so it is too optimistic at close range.

## Four settings follow from the measurement

| Setting | Value | Reason |
|---|---|---|
| Parking distance for the pick | 0.30 m | 3 cm of margin on the far side, 1.5 cm on the close side |
| Parking distance for the place | 0.33 m | 4 cm of margin on both sides |
| Tolerance of the approach skill | 5 mm, 0.5° | a third of the smallest margin |
| Lift height in P2 | 0.14 m | the box passes 4 cm above the highest deck (0.85 m) |

The lift height needed its own check, because higher lifts cost reach. Of 162 poses each, 161 passed at 0.10 m and at 0.14 m, 156 at 0.17 m and 157 at 0.20 m.

## Limits

- The margins hold for boxes up to 2 kg and 0.30 m wide, in the assisted grasp mode.
- The furniture has straight edges and stands exactly where the scenario says.
- A failed lift plan took up to three minutes of computing time in this sweep. Since then, a [shorter search](p2_recovery.md#a-search-for-an-arm-posture-now-ends-within-seconds) gives up within seconds.

## Evidence

[Pick sweep](../gates/evidence/p2/parking_pick.csv) · [Place sweep](../gates/evidence/p2/parking_place.csv) · [Gazebo runs](../gates/evidence/p2/parking_gazebo.csv)

```bash
P1_CPU_QUOTA=18 scripts/dev.sh cpu-run "python3 src/hl_experiments/scripts/parking_sweep.py --skill pick"
P1_CPU_QUOTA=18 scripts/dev.sh cpu-run "python3 src/hl_experiments/scripts/parking_sweep.py --skill place \
  --x=-0.04:0.06:6 --y=-0.05,0,0.05 --yaw=-8,8 --surface 0.75,0.80,0.85 --boxes tote_300 flat_300"
```
