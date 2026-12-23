# The robot recovers from injected faults, and an E-stop only pauses the mission

We injected ten faults into 60 seeded deliveries on seeds 0–9, and all 60 ended as expected (95% Wilson interval 94–100%). Gate 2 repeated eleven faults on unused seeds, and all 65 missions ended as expected ([Gate 2 report](../gates/G2_report.md)). An earlier campaign stopped at 22 of 25 missions, and two missions failed for a cause that the retry fix removed (see below).

The first delivery could not recover: after one failed step the mission ended, sometimes with the box in the air. Now every failure has a bounded recovery, a failure code and a safe end. The [recovery matrix](../architecture.md#94-recovery-matrix) lists them all.

## Every fault has one expected end

The seed draws the moment of each fault, so a trial can be repeated. The faults "E-stop" and "pause" each met ten mission steps once. Only the 0.1 s check of the delivered box stayed without a fault.

| Fault | Expected end | As expected | Median mission time |
|---|---|---:|---:|
| Camera detector silent for a while | delivers the box | 5 of 5 | 98.5 s |
| Camera detector stays silent | stops with `NO_OBJECT` | 5 of 5 | 56.3 s |
| LiDAR silent for a while | delivers the box | 5 of 5 | 79.1 s |
| Odometry lost | stop lock, then reset and resume: delivers the box | 5 of 5 | 79.7 s |
| Wall across the hall for 25 s | delivers the box | 5 of 5 | 104.6 s |
| Wall stays | box back on the table, `NAV` | 5 of 5 | 88.7 s |
| Box falls back onto the table | picks again and delivers | 5 of 5 | 82.6 s |
| Box falls on the floor | stops with `DROP` | 5 of 5 | 33.3 s |
| E-stop | stop lock, then reset and resume: delivers the box | 10 of 10 | 75.6 s |
| Pause for a while, then resume | delivers the box | 10 of 10 | 75.5 s |

An undisturbed mission in the same hall took about 72 s. A short fault therefore added between 4 s (a pause) and 30 s (a wall). A mission that could not continue always stopped with the code that names its cause.

**Under the new rule, "E-stop" and "Odometry lost" also deliver the box.** The repeat confirmed this in all 15 missions. The table lists the final campaign.

## After an E-stop, the operator decides when the robot goes on

An E-stop used to end the mission. The project owner decided on 2026-12-16 that it should pause it:

1. The stop brakes the base, freezes the arms and pauses the mission.
2. The operator resets the stop. The robot may move again, but it stands still.
3. The operator resumes the mission, and the interrupted step starts again.

A resume before the reset is refused. A cancel still ends the mission, also while the stop holds. `test_estop_during_pick.py` stops the robot during a lift: the arms froze within 0.02 s, did not move after the reset, and delivered the box after the resume ([measurements](../gates/evidence/p2/estop_during_pick.json)).

### The first ten stops found two faults, and both are fixed

The first version delivered the box in 8 of 10 stopped missions, with one stop in each mission step.

| Seed | Stopped during | What went wrong | Fix |
|---|---|---|---|
| 2 | the pick | MoveIt waited forever for the end of the aborted move ([cause](../errors_challenges_along_the_way.md#p2-an-e-stop-during-a-pick-could-leave-moveit-waiting-forever)) | The cancel waits until the controller has reported |
| 7 | the step back from the truck | The robot stepped back twice and lost sight of the box ([cause](../errors_challenges_along_the_way.md#p2-a-resumed-retreat-walked-its-full-distance-again)) | The robot walks only the rest of the distance |

After the fixes, we stopped seven more missions in the same two steps, and all seven delivered their box.

## The robot looks again before it gives up on a blocked way

A wall across the hall makes the truck unreachable. Nav2 plans again up to three times. Then the robot turns by 100°, looks past the box and waits 5 s, up to twice.

- **The wall leaves after 25 s:** the robot finds its way and delivers the box.
- **The wall stays:** the robot brings the box back to the table and ends with the code `NAV`.

The turn is necessary because the held box hides the floor up to 3 m ahead. Without it, the robot kept seeing a wall that had already gone ([cause](../errors_challenges_along_the_way.md#p2-the-robot-still-saw-a-wall-that-had-already-gone)).

## A search for an arm posture now ends within seconds

A recovery can start only after the failed step has ended. In 395 recorded missions, the search for an arm posture took up to 219.7 s. A search that failed took up to 169 s.

| Limit | Before | Now |
|---|---:|---:|
| Iterations per attempt | 400 | 60 |
| Attempts per search | 1000 | 500 |
| Longest of 73 recorded searches, offline | – | 4.2 s |

The new limits changed none of the 73 recorded outcomes. Postures that work converge within 42 iterations, and the hardest case needed 445 attempts.

## Lost signals stop the robot or are reported

The supervisor listens for four heartbeats. It latches the stop lock only where nobody else would react.

| Lost signal | Reaction | Measured |
|---|---|---:|
| Odometry | stop lock, mission paused | about 1.8 s after the loss |
| Mission manager, killed while the robot carried the box | stop lock | 1.96 s after the kill, robot standing 0.12 s later |
| LiDAR | collision monitor holds the robot; event `PERCEPTION_LOST` | reported after 1.5 s |
| Camera detector | the detection step fails and tries again; event `PERCEPTION_LOST` | reported after 1.5 s |

Without the mission heartbeat, Nav2 kept walking at 0.18 m/s after its mission manager had died. We killed the manager by hand in one mission; the campaign does not include this case.

## An operator can pause every step

`/hl/mission/pause` cancels the running skill, and `/hl/mission/resume` starts the same step again. A pick that already holds the box continues with the lift, and a step back covers only the rest of its distance. All ten paused missions delivered their box, after a median of 75.5 s.

## A pallet behind the robot stops the retreat

The approach and the retreat work 0.30 m from the furniture, so the collision monitor cannot guard them. They read the filtered LiDAR cloud instead. Points on a mapped cell are furniture, and at least four other points in a zone around the body are an obstacle ([ADR-16](../architecture.md#13-architecture-decision-records-adr-log)).

The fault `retreat_blocked` puts a pallet of 0.3 m × 0.5 m into the way of the retreat, about 0.5 m behind the robot, as the retreat starts. In 5 of 5 missions on seeds 100–104, the robot stopped, waited 3 s of simulation time and failed the skill with the position of the pallet.

| Seed | Distance to the pallet | Result |
|---:|---:|---|
| 100 | 0.56 m | `APPROACH`, robot standing, box in its hands |
| 101 | 0.41 m | the same |
| 102 | 0.51 m | the same |
| 103 | 0.41 m | the same |
| 104 | 0.59 m | the same |

The mission retried the step two or three times, and the pallet stayed. The recovery then tried to put the box back on the table, found no free path and ended the mission. A robot that cannot move and holds a box is the safe end here, and no operator command was needed to prevent a collision.

### A pallet that leaves again stays in the costmap

The variant `retreat_blocked_briefly` removed the pallet after a few seconds. It passed in 1 of 5 missions and we dropped it.

- **Seeds 2–4** ended with `NAV` and "no free path (208)". The LiDAR looks forward, so the costmap kept the pallet that stood behind the robot.
- **Seed 1** ran until the mission limit of 244 s without a result from the action. We did not find the cause.

The guard itself behaved correctly in all five missions, because it reads the cloud, and not the costmap. The planner needs a rear view or a timeout for cells that nobody observes.

## Darker and brighter halls changed neither the result nor the marker error

Each seed now draws its own light: the ambient level, the sun and its angle. We delivered a box in the darkest and in the brightest of 50 halls.

| Hall | Mission time | Median marker error at the approach |
|---|---:|---:|
| Darkest (seed 45) | 71.5 s | 3.6 mm |
| Brightest (seed 39) | 69.7 s | 3.4 mm |

The [navigation report](p2_navigation.md) adds 20 deliveries with varied light.

## Four earlier campaigns stopped early; one showed a real fault

| Campaign | Missions that ended | Reason to stop | Change |
|---|---|---|---|
| First | 5 of 5 as expected | The fault injector and the supervisor used 1.5 CPU cores, only to follow the 1 kHz simulation clock | Both read the time from messages that they receive anyway; the supervisor dropped from 0.89 to 0.41 cores |
| Second | 2 deliveries | The session that ran it was closed | none |
| Third | 5 of 5 as expected, then 5 scored as wrong | The record lost the failure code, although the robot had ended correctly ([cause](../errors_challenges_along_the_way.md#p2-the-campaign-called-correct-missions-wrong-because-the-failure-code-came-last)) | The record now accepts a late code |
| Fifth | 22 of 25 as expected, then stopped | The brief wall failed in seeds 0 and 1: the robot turned first, the wall left during the wait that followed, and the robot never saw the free path. A docker client cancelled one more mission | The robot now waits 5 s and then looks ([cause](../errors_challenges_along_the_way.md#p2-the-robot-still-saw-a-wall-that-had-already-gone)); the whole campaign ran again |

The sixth campaign produced the 60 results above. Its real-time factor had a median of 0.76, and 38 of 60 missions stayed below our target of 0.8; the lowest reached 0.53. The factor of the fourth campaign had a median of 0.91, with a lowest value of 0.49. The factor followed the clock of the processor (correlation 0.86), which the laptop lowered from 2.5 GHz to as little as 0.7 GHz. No outcome changed, because the skills measure their deadlines in simulation time.

## Limits

- **The first campaign used known seeds.** Seeds 0–9 guided our tuning. The Gate 2 campaign repeated the faults on seeds 100–104 and 100–109, and all 65 missions ended as expected.
- **Small numbers per fault.** Five of five leaves a 95% Wilson interval of 57–100% for a single fault.
- **A cancel can still collide with an E-stop.** If an operator cancels within about 10 ms of a stop, MoveIt may lose the end of its move. The arms stay frozen, but the stack then needs a restart.
- **A box on the floor stays there.** The robot can pick only from table height, so it stops and reports `DROP`.
- **A pallet that leaves stays in the costmap.** See the section above; the robot waits for it in vain.
- **A blocked retreat leaves the robot holding the box.** The mission ends with `APPROACH`, and an operator must clear the way.
- **Some simulations did not stop by themselves.** In the fourth campaign, Gazebo ignored the stop signal twice and the manipulation server once, after their missions had ended. Python nodes now [end within 3 s](../errors_challenges_along_the_way.md#p2-a-python-node-ignored-the-stop-signals); the cause in Gazebo is still unknown.
- **The real-time factor stayed low.** The median was 0.76, and 38 of 60 missions stayed below our target of 0.8; the lowest reached 0.53. No outcome changed.
- **Three simulations did not stop by themselves.** Gazebo ignored the stop signal in two LiDAR missions and one brief wall; each recording closed and was audited.

## Reproduce the campaign from a copied tree

```bash
cd "$(scripts/campaign_tree.sh my_faults)"
python3 scripts/run_fault_campaign.py                     # all faults, two workers
python3 scripts/run_fault_campaign.py --faults path_blocked --output build/runs/one
```

To see one fault, add it to a delivery:

```bash
scripts/dev.sh run "ros2 launch hl_bringup p2.launch.py seed:=1 fault:=path_blocked"
```

## Evidence

| File | Content |
|---|---|
| [faults.csv](../gates/evidence/p2/faults.csv) · [faults.json](../gates/evidence/p2/faults.json) | the 60 missions of the fourth campaign, before the new E-stop rule |
| [g2_faults.csv](../gates/evidence/p2/g2_faults.csv) · [g2_faults.json](../gates/evidence/p2/g2_faults.json) | the 65 missions of Gate 2 on seeds 100–109, with the pallet fault |
| [faults_first_pausing_stop.csv](../gates/evidence/p2/faults_first_pausing_stop.csv) | the first ten missions with a pausing E-stop, with the failed seeds 2 and 7 |
| [estop_during_pick.json](../gates/evidence/p2/estop_during_pick.json) · [planar_base_full_mission.json](../gates/evidence/p2/planar_base_full_mission.json) | stops during the lift and during both walks |
| [faults.py](../../src/hl_gazebo/hl_gazebo/faults.py) | the faults, their moments and their expected ends |
