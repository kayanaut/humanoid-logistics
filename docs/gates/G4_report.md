# P4 passes Gate 4: the walking robot delivered 48 of 50 boxes with its own localization

The walking robot delivered 48 of 50 boxes on unused seeds, with AMCL, the EKF, the camera and an assisted grasp. It lost no box on 49 carries and did not fall in 751.5 m of walking. With friction alone holding the box, it delivered 0 of 50 on the same seeds.

Three results need the reader's attention:

- **Physics-only delivery does not work.** The box slid out of the hands in 28 of 44 lifts, and no mission noticed.
- **Approaches are the weakest step.** Ten walking approaches ran into their 90 s limit, and a retry rescued six of the eight affected trials.
- **The localization alone is too coarse to place a box.** AMCL was a median 8.5 cm off at the pick, so the robot measures the truck with its LiDAR.

## Both criteria have recorded evidence

| Criterion | Measured result | Evidence |
|---|---|---|
| ≥ 70% end-to-end success over 50 trials while walking with a box; assisted and physics-only grasps reported separately | Assisted: 48 of 50 (96%), 95% Wilson interval 86.5–98.9%. Physics-only: 0 of 50, 95% Wilson interval 0–7.1%. | [Assisted](evidence/p4/g4_delivery.csv), [physics-only](evidence/p4/g4_physics.csv) |
| Drop rate while carrying and falls per 100 m, against the planar-base baseline | 0 of 49 carries lost and 0 falls per 100 m. The planar base lost 0 of 50 and cannot fall. | [Figures and baseline](evidence/p4/g4_delivery.json) |

## The assisted campaign delivered 48 of 50 boxes on seeds 800–849

Each seed ran once in its own Gazebo, two at a time, from a frozen copy of the tree. A seed draws the table, the truck, the slot and a box of up to 1 kg. A delivery counts only when the mission succeeds and the true box stands within 5 cm of its slot.

| Measure | Result |
|---|---|
| Delivered | 48 of 50; 95% Wilson interval 86.5–98.9% |
| Boxes lost while carrying | 0 of 49 carries; 95% upper bound 7.3% |
| Falls | 0 in 751.5 m; 95% upper bound 0.4 per 100 m |
| Mission time of delivered trials, simulation time | median 129.8 s, range 95.6–396.9 s |
| Final box position error | median 3.6 mm, largest 12 mm |
| AMCL position error at the pick | median 8.5 cm, range 5.4–13.4 cm |
| Recoveries | 12, in 8 trials |
| Box mass | 0.51–1.00 kg |

On seeds 811, 846 and 848, Nav2 did not finish its start-up, so the trial script started it again. This happened before the mission, and each row records it. No mission was repeated.

## Walking costs 41 s against the planar base, and no boxes

The baseline is the [Gate 2 campaign](G2_report.md), 50 deliveries on the planar base on seeds 100–149. The two campaigns differ in more than the walking, as the last three rows show.

| Measure | Walking (Gate 4) | Planar base (Gate 2) |
|---|---|---|
| Delivered | 48 of 50 | 50 of 50 |
| Boxes dropped while carrying | 0 of 49 | 0 of 50 |
| Falls per 100 m | 0 | not possible, virtual joints hold the base |
| Median mission time | 129.8 s | 88.8 s |
| Median time of the two final approaches | 45.9 s | 7.8 s |
| Median time of the three walks | 39.1 s | 53.2 s |
| Median time of pick and place | 17.6 s | 18.4 s |
| Robot pose | AMCL and EKF | exact |
| Unknown obstacles per hall | 0 | 2 |
| Box mass | 0.5–1.0 kg | 0.5–2.0 kg |

## Physics-only delivery fails: the box slid out in 28 of 44 lifts

The same 50 seeds ran again with the grasp assist off, and none delivered. Friction between the two hands lost the box mostly while the robot stepped back. A box counts as lost once it lies on the floor or more than 0.6 m from the robot, checked at each step.

| Step in which the box was lost | Trials |
|---|---:|
| Step back from the table | 14 |
| Step back from the truck | 9 |
| Walking approach to the slot | 4 |
| Walk back to the table | 1 |
| Walk to the truck | 0 |

The other 22 trials failed too: 16 kept the box, and 6 never raised it by 5 cm. Of the 16 that kept it, 9 failed on an approach, 4 on the place, 2 on the plan and 1 on navigation. No robot fell in 844.7 m.

No mission reported a drop. The holding check reads a flag that the pick sets, so the robot walked on with empty hands ([hazard H27](../safety/hazard_log.md)). The grip was tuned on a standing robot, and why it fails in a step back is not yet known.

A box held by friction also rides lower. Where the robot still had it on the walk, it rode a median 9.8 cm above table height, against 13.6 cm assisted. Whether this explains the approach failures is not checked.

## Both failed trials have a known cause

**Seed 821 (`PLAN`): the planning scene put the torso inside the truck.**

The planning scene places the surveyed furniture around the pose that AMCL believes. With that pose 3 cm and 1.9° off and the waist turned 32°, torso and deck overlapped by 3 mm. In truth they were 25 mm apart, but MoveIt refused to place the box, and the robot set it back on the table.

**Seed 826 (`APPROACH`): the walking approach looped on the spot.**

The robot stood 0.497 m short of the table and 13 cm to the side, so it backed off. The back-off ends at 0.50 m, which the leaning pelvis alone reached, and the lean then swung back. This repeated 41 times in 90 s, and the retry stepped back until the camera lost the box.

## Ten approaches ran into their time limit in three ways

The recordings show what the robot did during each of the ten approaches.

| Behaviour during the 90 s | Approaches | Seeds |
|---|---:|---|
| Backed off by a lean only, about 40 times | 4 | 815, 826, 833, 838 |
| Walked in and backed off 7–8 times without stopping in the parking window | 5 | 805, 815, 835, 847 (twice) |
| Walked against the truck deck with the box | 1 | 821 |

The carried box hangs about 2 cm above the highest truck deck. On seed 821, its lower front corner caught on the deck edge, and the robot walked in place for 82 s.

No robot code changed after the gate run, so the figures match the code that ran. These three behaviours and the planning scene are the next work.

## The gate run followed two rounds of fixes

| Round | Seeds | Delivered | What changed after it |
|---|---|---:|---|
| AMCL, two kinds of map | 30–41 | 0 of 12 | one frame for the box; the LiDAR measures the truck |
| First pilot | 42–47 | 4 of 6 | table height in the obstacle check; waist straightened before the last look |
| Second pilot | 900–905 | 6 of 6 | nothing |
| Gate | 800–849 | 48 of 50 | – |

The plan named seeds 500–549, but the payload sweep had used some, so the gate ran on 800–849. The [delivery note](../performance/p4_delivery.md) describes each defect and its fix.

## Seven limits remain

- **The grasp is assisted.** A simulated attachment holds the box, and nothing measures whether it is still there.
- **Boxes are light.** A walking robot carries at most 1 kg; the 2 kg target needs a grip with both hands.
- **The halls are empty.** No delivery met an unknown obstacle while walking with a box.
- **The sensing is ideal in part.** The LiDAR has no noise, and after the grasp the simulator supplies the box pose.
- **The truck must be known.** The LiDAR fit needs its outline, and the table comes from the map.
- **The obstacle check has a blind spot.** An object at table height, within 15 cm of the table, would pass ([hazard H22](../safety/hazard_log.md)).
- **All trials ran on one laptop** with CPU rendering and a quota of 16 CPUs.

## Reproduce the gate from a copied tree

```bash
tree="$(scripts/campaign_tree.sh g4)"
run="source install/setup.bash && ros2 run hl_experiments run_p4_delivery.py"
(cd "$tree" && P1_CPU_QUOTA=16 scripts/dev.sh sim-run "$run --output build/g4")
(cd "$tree" && P1_CPU_QUOTA=16 scripts/dev.sh sim-run \
  "$run --output build/g4_physics --grasp-mode physics --record-profile p2")
summarize="python3 src/hl_experiments/scripts/summarize_p4_g4.py"
$summarize "$tree/build/g4" --output docs/gates/evidence/p4
$summarize "$tree/build/g4_physics" --output docs/gates/evidence/p4 --name g4_physics
```

The CSV and JSON files are in git, and they carry a SHA-256 hash of every recording. The 100 MCAP recordings of both campaigns are public in the [gate recordings dataset](https://huggingface.co/datasets/kayanaut/humanoid-logistics-gate-recordings); those of the pilots are in the [tuning recordings dataset](https://huggingface.co/datasets/kayanaut/humanoid-logistics-tuning-recordings). A rerun regenerates the recordings with the same seeds, but not with the same bytes.

The CSV paths are relative to the copied trees `build/campaigns/p4_gate/` and `build/campaigns/p4_physics/` on the measurement host. The dataset keeps the file name of each recording, so a CSV row leads to its file.

Each JSON file names the base commit and a hash of the copied sources, because the campaigns ran before a commit.

## Evidence

| File | Content |
|---|---|
| [g4_delivery.csv](evidence/p4/g4_delivery.csv) · [g4_delivery.json](evidence/p4/g4_delivery.json) | the 50 assisted trials, their recording hashes and the planar baseline |
| [g4_physics.csv](evidence/p4/g4_physics.csv) · [g4_physics.json](evidence/p4/g4_physics.json) | the 50 physics-only trials on the same seeds |
| [pilot1.csv](evidence/p4/pilot1.csv) · [pilot2.csv](evidence/p4/pilot2.csv) | the two pilots |
| [pilot0_before](evidence/p4/pilot0_before_clearance_fix.csv) · [pilot0_after](evidence/p4/pilot0_after_clearance_fix.csv) | seeds 36 and 37, before and after the obstacle-check fix |
