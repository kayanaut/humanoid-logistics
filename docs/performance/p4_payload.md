# Held close to the torso, a 2 kg box barely changes how the robot walks

NVIDIA's pre-trained walking policy carried 0.5–2 kg without a fall when the arms held the box close. Its velocity error stayed at 0.058–0.060 m/s, against 0.068 m/s without a box. We therefore see no need for a payload-aware policy (WP4.3). Two faults that stalled the loaded robot on the course are now fixed.

## In the delivery's carry pose, 2 kg pushes the robot forward

Up to 1.5 kg, the velocity error stayed within 0.010 m/s of walking without a box, although reversing slowed. At 2 kg, two of three runs went forward on a command to reverse, at 0.18 and 0.26 m/s.

| Box | Velocity error | Forward 0.4 | Backward 0.2 | Left 0.2 | Right 0.2 | Drift at stop |
|---|---:|---:|---:|---:|---:|---:|
| none, Gate 3 pose | 0.068 m/s | 0.36 | 0.14 | 0.09 | 0.08 | 0.00 |
| 0 kg, arms raised | 0.064 m/s | 0.37 | 0.12 | 0.10 | 0.11 | 0.00 |
| 0.5 kg | 0.066 m/s | 0.37 | 0.11 | 0.10 | 0.10 | 0.00 |
| 1 kg | 0.073 m/s | 0.38 | 0.10 | 0.11 | 0.10 | 0.00 |
| 1.5 kg | 0.078 m/s | 0.40 | 0.10 | 0.11 | 0.10 | 0.00 |
| 2 kg | 0.157 m/s | 0.42 | **−0.12** | 0.12 | 0.11 | 0.06 |

The columns name the command in m/s and give the speed reached in that direction, in m/s. A negative value means that the robot moved the other way. Turns at 0.3 rad/s reached 0.26–0.28 rad/s in every condition of both tables.

## Holding the box 0.10 m closer removes the drift

The posture `carry_close` moves both palms 0.10 m towards the torso and keeps their orientation. With 2 kg, the centre of mass then sits 33 mm ahead of the pelvis instead of 54 mm. Without a box, it sits 28 mm ahead.

| Box | Velocity error | Forward 0.4 | Backward 0.2 | Left 0.2 | Right 0.2 | Drift at stop |
|---|---:|---:|---:|---:|---:|---:|
| none, Gate 3 pose | 0.068 m/s | 0.36 | 0.14 | 0.08 | 0.08 | 0.00 |
| 0.5 kg | 0.060 m/s | 0.35 | 0.14 | 0.11 | 0.11 | 0.00 |
| 1 kg | 0.060 m/s | 0.35 | 0.14 | 0.11 | 0.11 | 0.00 |
| 1.5 kg | 0.058 m/s | 0.35 | 0.14 | 0.11 | 0.11 | 0.00 |
| 2 kg | 0.059 m/s | 0.36 | 0.13 | 0.11 | 0.11 | 0.00 |

## At 2 kg, the wrists reach their torque limit

The wrist pitch motors give at most 5 Nm. With 2 kg held close, each wrist reached that limit in 3–10 of about 100 one-second windows per run. In a first test with all 2 kg on one wrist, that wrist stayed at the limit and sagged 0.6 rad.

## On the Gate 3 course, two faults stalled the loaded robot

With 2 kg held close, one of the first three runs failed on the Gate 3 course. The robot stood beside a waypoint while Nav2 asked for 0.02–0.08 m/s sideways. A step test then showed that such commands do not move a standing robot.

| Sideways command from a standstill | Reached without a box | Reached with 2 kg |
|---|---:|---:|
| 0.05, 0.10 and 0.15 m/s | 0.00 m/s | 0.00–0.02 m/s |
| 0.20 m/s | 0.08 m/s | 0.11 m/s |

- **The command shaper** now raises a lone sideways command to 0.2 m/s. Commands stay unchanged while the robot walks or turns.
- **The leg odometry** counted only about half of each sidestep, so the robot then overshot one goal. It now reads [only the standing foot](../../src/hl_state_estimation/README.md#a-swinging-foot-cancelled-half-of-every-sideways-and-backward-step).

| 2 kg held close | Completed | Velocity error | Longest leg | Largest arrival error |
|---|---:|---:|---:|---:|
| Before the fixes, seeds 500–502 | 2 of 3 | 0.049 m/s | 87 s | 0.18 m |
| Shaper only, seeds 500–505 | 5 of 6 | 0.051 m/s | 25 s | 0.28 m |
| Both fixes, seeds 500–505 | 6 of 6 | 0.047 m/s | 22 s | 0.19 m |

No run fell. Without a box, both fixes gave 3 of 3 course runs and 3 of 3 station missions. A full [repeat of Gate 3](../gates/G3_report.md#the-fixed-code-passed-a-repeat-of-the-gate-on-new-seeds) without a box then completed 40 of 40 trials.

## The first sweep found a fault in our walking controller

One 1.5 kg run in the close pose drifted sideways, with a velocity error of 0.268 m/s. The controller had held a wrong posture at start-up, and in that run both ankle targets came from unused memory ([symptom, cause and fix](../errors_challenges_along_the_way.md#p4-one-walk-held-both-ankles-at-full-torque)). We fixed it and repeated all 33 runs; apart from that run's condition, the velocity errors of both sets agree within 0.013 m/s.

## How we measured

- **Commands.** Each run stands, walks forward at 0.4 m/s and backward, left and right at 0.2 m/s, and turns at 0.3 rad/s. No planner corrects the path.
- **Repeats.** Each condition ran three times. The speeds leave out the first 2 s of each command.
- **Velocity error.** It is the RMSE of the planar velocity, averaged over 1 s as at Gate 3.
- **Course check.** [`run_p3_navigation.py`](../../src/hl_experiments/scripts/run_p3_navigation.py) drove the course with `--posture carry_close --payload-mass 2`.
- **Step test.** The `sideways_step` profile of `run_p3_pilot.py` ran three times with and without the box.
- **Box.** A rigid 0.20 × 0.30 × 0.20 m box puts half of its mass on each wrist and has no collision shape.
- **Arms.** The carry poses use the stiffer P1 arm gains. The Gate 3 pose keeps the default gains.

Run both sweeps from a copied tree:

```bash
cd "$(scripts/campaign_tree.sh payload)"
scripts/dev.sh sim-run "/usr/local/bin/hl-entrypoint python3 src/hl_experiments/scripts/run_p3_payload_sweep.py \
  --posture carry --output build/payload_carry"
scripts/dev.sh sim-run "/usr/local/bin/hl-entrypoint python3 src/hl_experiments/scripts/run_p3_payload_sweep.py \
  --posture carry_close --mass 0.5 --mass 1 --mass 1.5 --mass 2 --output build/payload_close"
```

[p4_payload.json](p4_payload.json) holds every run of the sweeps, the step test and the course checks, with a SHA-256 hash of each recording. It includes the runs before each fix. The recordings are public in the [tuning recordings dataset](https://huggingface.co/datasets/kayanaut/humanoid-logistics-tuning-recordings).

## Limits

- **Flat ground.** The sweeps used no planner, and no run had an obstacle or a slope.
- **Three runs per condition.** The course check is too small to give a success rate.
- **A simple box.** It cannot slip, swing or touch the body.
- **Two wrists, not one.** The delivery's assisted grasp fixes the box to the right wrist only.
- **Not yet in the mission.** The delivery does not move its arms to `carry_close` after the pick.
- **No speed limit for a held box.** No run applied the mission's limits, because only the manipulation server reports a held box. The walking gate now allows 0.2 m/s sideways instead of 0.1 m/s, since the policy does not step at 0.15 m/s or less.
- **No loaded gate run.** The repeat of Gate 3 carried no box, so it says nothing about a loaded success rate.
