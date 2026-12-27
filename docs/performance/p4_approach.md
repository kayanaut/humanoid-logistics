# A walk-and-stop approach parks the walking robot in 17 of 20 Gazebo trials

The walking robot can now park by itself: in 9 of 10 trials without a box, and 8 of 10 with 2 kg. That is not yet reliable enough for [Gate 4](../roadmap.md#p4-walking-while-carrying-xl-1525-pw-research), because the coast after a walk varies too much. A pick and a place need one approach each, so these rates alone would leave about 72% of missions.

**Update, 2026-12-27.** [Three fixes](#after-three-fixes-no-approach-timed-out-but-four-robots-got-stuck) removed the approach timeouts of Gate 4, but four of 50 new deliveries got stuck at the truck. With a [shorter aim at the truck](#with-a-2-cm-shorter-aim-20-of-20-deliveries-over-low-decks-succeeded), 20 of 20 deliveries over low decks succeeded.

## The law walks in, stops early and retries with a new run-up

The walking policy ignores small commands, so the law commands 0.2 m/s or nothing. It walks toward the goal, steers out side and heading errors, and stops early by the expected coast. When the robot has stood for 2 s, the law accepts the pose or tries again.

The law accepts 4 cm short to 2 cm past, ±3.5 cm sideways and ±6° of heading. After a miss it walks on, or backs off to 0.5 m and walks in again. Each measured coast moves the expected coast halfway.

The retreat walks straight back and stops 2 cm early. All retreats in all runs succeeded, at 0.47–0.51 m for 0.5 m requested.

## The final law missed once without the box and twice with it

Each run used the same 10 start poses: 0.6 m before the goal to 0.1 m past it. They lay up to 0.15 m to the side and were turned by up to 15°. A trial counts if the robot still stands inside the window 5 s after the skill ends.

| Final law | Inside the window | Skill reported success | Median time of successes | Lowest pelvis |
|---|---:|---:|---:|---:|
| No box | 9 of 10 | 10 of 10 | 13 s | 0.70 m |
| 2 kg held close | 8 of 10 | 9 of 10 | 34 s | 0.69 m |

One box trial ran out of its 90 s while backing off for another walk. The other two misses passed the skill, then settled 0.4° and 0.5° past the heading limit. The planner accepts more heading error than the law does: ±12° for the pick and ±8° for the place.

## With the box, the coast is too uneven for a 6 cm window

The coast is how far the robot moves after the walk command ends. A walk ends inside the window only if its coast lands within about 3 cm of the estimate.

| Final law | Walks | Median coast | 10th to 90th percentile | Range |
|---|---:|---:|---:|---:|
| No box | 19 | 5 cm | 1 to 10 cm | −5 to 13 cm |
| 2 kg held close | 33 | 6 cm | −5 to 11 cm | −5 to 17 cm |

A negative coast means that the robot rocked back. Retries make up for the spread, so the box trials take longer and sometimes run out of time.

## Each change to the law answered a failure in Gazebo

| Law | Trials without a box | Trials with 2 kg | What failed |
|---|---:|---:|---|
| Nudge back after an overshoot | 1 of 3 | — | a 0.4 s step only rocked the pelvis |
| New run-up instead of the nudge | 3 of 3, then 8 of 10 | — | a short turn only twisted the pelvis |
| No turn on the spot at the goal | 10 of 10 | 7 of 10 | short walks coasted up to 25 cm |
| Final: walk at least 0.3 m, average the coast | 9 of 10 | 8 of 10 | coast spread and heading settling |

Before the first row, a law that assumed a 12 cm coast timed out short of the goal.

## The arms accept a parking error of a few centimetres

The walking robot stands with its pelvis at 0.73 m, 59 mm below the pinned robot. Its waist cancels the pelvis pitch, so the torso stays upright. It drifts at most 9 mm in 20 s.

We repeated the [parking sweep](p2_parking_tolerance.md) at that height, with the same planner and no simulator. The pick passed 1540 of 1575 samples, against 1366 at the pinned height. The place passed 563 of 648, against 572.

| Skill | Too far | Too close | Sideways |
|---|---:|---:|---:|
| Pick | 8 cm | 2 cm | ±4 cm |
| Place | 4 cm | 2 cm | ±5 cm |

Within these errors, all 810 pick samples and 431 of 432 place samples passed. They covered headings of ±12° for the pick and ±8° for the place. The far limits are the edges of the sweep. The close side of the pick stops at 2 cm, because [Gazebo failed at 3 cm](p2_parking_tolerance.md#gazebo-confirms-the-range-except-for-the-closest-picks) in P2.

## Pulses move the robot too little or too far

Each pulse held 0.2 m/s or 0.2 rad/s from a standstill, three times per condition. The table gives mean distances without a box.

| Pulse | 0.4 s | 0.8 s | 1.6 s |
|---|---:|---:|---:|
| Forward | 0.1 cm | 0.2 cm | 25.4 cm |
| Backward | 1.8 cm | 0.8 cm | 12.6 cm |
| Left | 0.5 cm | 0.5 cm | 9.3 cm |
| Right | 0.3 cm | 0.4 cm | 18.7 cm |
| Turn left | 0.7° | 1.3° | 2.5° |
| Turn right | 1.3° | 2.4° | 4.9° |

Long turn pulses change the heading in small steps, but short turns at the goal did not stick. The 1.6 s right pulses spread from 8 to 37 cm. With 2 kg held close, one 0.8 s forward pulse moved the robot 33 cm.

## The pose estimate is too coarse for the simulator's box pose

The pick places the hands relative to the robot's estimated pose. The simulator reports the box in the world, so the estimate's error passes into the pick. AMCL's error was 4 cm RMSE and reached 12 cm in the [Gate 3 repeat](../gates/G3_report.md#the-fixed-code-passed-a-repeat-of-the-gate-on-new-seeds).

A camera measures the box relative to the robot, which cancels that error. The walking delivery therefore needs the perception source, or ground-truth localisation for a first test.

## A tuck to 0.24 m keeps every planned pick

A walking pick now pulls the lifted box back to 0.24 m ahead of the pelvis. All 243 samples planned at 0.24 m, 234 at 0.23 m and 142 at 0.20 m. The [payload sweep](p4_payload.md) held the box 0.10 m closer than the delivery pose; this tuck is 0.06 m closer and has not walked yet.

## Limits

- **Not held out.** The same 10 start poses shaped the law and measured it.
- **Small samples.** With 10 trials per condition, both success rates are rough.
- **True pose.** The law read the simulator's robot pose, and the goal stood still.
- **Skill only.** No pick or place ran, and the obstacle check was off.
- **Box held from the start.** The robot never lifted it.

[p4_approach.json](p4_approach.json) holds the sweep counts, every pulse, every trial and the hash of each recording.

## After three fixes no approach timed out, but four robots got stuck

At [Gate 4](../gates/G4_report.md#ten-approaches-ran-into-their-time-limit-in-three-ways), ten walking approaches ran into their 90 s limit. Each of the three causes now has its own fix.

| Cause at Gate 4 | Timeouts | Fix |
|---|---:|---|
| A pelvis lean ended the back-off, and the lean swung back | 4 | A back-off walks at least 15 cm |
| Walk after walk ended outside the window | 5 | The limit is 180 s instead of 90 s |
| The box caught on the truck deck, and the robot walked on the spot | 1 | The skill fails after 3 s without 5 cm of movement |

### 50 deliveries on new seeds delivered 43

Seeds 1000–1049 ran with the three fixes. No robot fell or lost its box in 763.8 m of walking.

| Outcome of 50 trials | Gate 4, seeds 800–849 | With the fixes, seeds 1000–1049 |
|---|---:|---:|
| Delivered | 48 | 43 |
| Failed: stuck at the truck | 0 | 4 |
| Failed: MoveIt planning or the truck fit, both fed by localisation | 1 | 3 |
| Failed: the approach looped on a lean | 1 | 0 |
| Approaches that hit the time limit | 10 | 0 |
| Approaches that took over 90 s | 10 | 6 |

**The four stuck robots walked 5 to 9 cm past the parking pose, over a deck lower than 0.775 m.** The other seven trials with such a deck parked at or short of the pose and delivered. On the way, some had walked up to 6 cm past it. The pelvis stands at 0.73 m, so the likely cause is that the deck edge catches at the hips; no contact sensor confirms it.

The stall check fired in these four trials and in no other. The mission then tried to step back twice, and each time the robot stayed. Whether a longer push would have freed it is not known.

### No tested ending steadies the stop, so the limit is longer

At the truck, only about one walk in three ends inside the window. The coast spread by 5 cm over the 273 walks of the Gate 4 runs, while the window is 6 cm long. One coast does not predict the next (correlation 0.00), so the law cannot learn the spread away.

We tried to shrink the spread by changing how a walk ends, with 25 stops per ending and a 1.0 kg box.

| End of the walk | Spread of the travel (standard deviation) | Stops inside the best 6 cm window |
|---|---:|---:|
| Zero command, as the law does | 4.3 cm | 60% |
| 1.0 s at 0.1 m/s first | 5.2 cm | 44% |
| 0.4 s backward first | 5.6 cm | 48% |
| 0.8 s backward first | 3.4 cm | 64% |

None of them helps enough to change the law, and 25 stops cannot tell 60% from 64%. A limit of 90 s allowed about seven walks, and 180 s allows about fourteen.

[p4_approach_fixes.csv](p4_approach_fixes.csv) holds one row per delivery with the hash of its recording, and [p4_approach_fixes.json](p4_approach_fixes.json) the figures. [p4_approach_endings.json](p4_approach_endings.json) holds every stop. The recordings are not published.

## With a 2 cm shorter aim, 20 of 20 deliveries over low decks succeeded

At the truck, a walk now aims 3 cm short of the parking pose instead of 1 cm. We ran 20 deliveries on unused seeds, each with a deck lower than 0.775 m. All 20 delivered, with no recovery, fall or stall.

| Deliveries over a deck lower than 0.775 m | Aim 1 cm short, seeds 1000–1049 | Aim 3 cm short, 20 new seeds |
|---|---:|---:|
| Trials | 11 | 20 |
| Stuck at the truck | 4 | 0 |
| Furthest point past the parking pose during the approach, median | 4.8 cm | 3.0 cm |
| Robots that walked 5 cm or more past it | 5 | 6 |

**The aim moved the walks back by about 2 cm, but the robot still walks past the pose.** Six robots walked 5 cm or more past it, one of them 11.6 cm, and none got stuck. So distance alone does not decide the stick, and its cause stays unconfirmed.

**These 20 runs give no overall success rate.** We picked the seeds for their low decks, so Gate 4's 48 of 50 remains the measured rate. A difference as large as 4 of 11 against 0 of 20 has about a 1 in 100 chance without a cause.

[p4_approach_lowdeck.csv](p4_approach_lowdeck.csv) holds one row per delivery with the hash of its recording, and [p4_approach_lowdeck.json](p4_approach_lowdeck.json) the seeds and figures. The distances come from the simulator's true pose. The recordings are not published.
