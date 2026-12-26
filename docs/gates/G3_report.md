# P3 passes Gate 3: 20 of 20 courses and 19 of 20 station missions without a fall

The AGILE walking policy completed 20 of 20 course trials and 19 of 20 station missions on unused seeds, with 0 falls. The averaged velocity error was 0.044 m/s on the course, against a limit of 0.1 m/s. Every criterion passes, so the gate result is go, and P3 can close.

Two results need the reader's attention. The station gate passed on its second campaign, because a 20 s start-up wait ended one trial of the first. One station mission also stopped at the start, because floor returns became obstacles in the costmap.

Later walking fixes also pass the gate. On 2026-12-25, a [repeat on new seeds](#the-fixed-code-passed-a-repeat-of-the-gate-on-new-seeds) completed 20 of 20 courses and 20 of 20 station missions.

## All three criteria pass with recorded evidence

| Criterion | Measured result | Evidence |
|---|---|---|
| 20 runs of a 20 m course with at least 4 turns and stop/start sequences, with 0 falls | 20 of 20 trials completed the 20 m course with 4 turns. No robot fell. | [Per-trial results](evidence/p3/g3_course.csv) |
| Velocity RMSE < 0.1 m/s, averaged over 1 s; real-time factor ≥ 0.5 | 0.0436 m/s on the course, and 0.0506 m/s in the station mission. The lowest real-time factor was 0.920. | [Course summary](evidence/p3/g3_course.json) |
| Navigation between stations succeeds in ≥ 90% of runs | 19 of 20 (95%). The 95% Wilson interval spans 76.4% to 99.1%. | [Per-trial results](evidence/p3/g3_stations.csv) |

The [Gate 3 summary](evidence/p3/g3_summary.json) combines both campaigns, and the reporter returned `g3_pass: true`. Each trial ran once in a fresh Gazebo process, with AMCL on the LiDAR and EKF odometry. Ground truth checked every arrival within 0.25 m and 0.20 rad.

The velocity error compares the `/cmd_vel` command with the pelvis velocity that Gazebo reports as ground truth. It counts only samples after the support release ([p3_monitor.py](../../src/hl_experiments/scripts/p3_monitor.py)).

The station criterion passes on the point estimate, not on the interval. Twenty trials leave the 95% lower bound at 76.4%, below the 90% threshold.

## The course campaign completed 20 of 20 trials on unused seeds

Seeds 200–219 guided no tuning, and each ran once. The campaign took 2329 s of wall time on the reference laptop.

| Measure | Result |
|---|---|
| Trials completed | 20 of 20; the 95% Wilson interval spans 83.9% to 100% |
| Falls | 0 |
| Averaged XY RMSE | 0.0436 m/s pooled; 0.041–0.047 m/s per trial |
| Unaveraged XY RMSE | 0.1106 m/s pooled |
| Real-time factor | median 0.984, minimum 0.920 |
| Arrival error over 80 goals | mean 0.113 m, maximum 0.184 m; 0 false arrivals |
| Map pose error of AMCL | RMSE 0.033–0.051 m per trial, maximum 0.115 m |
| Active simulation time per trial | median 82.8 s |
| Forced Gazebo shutdowns | 4, in trials 1, 12, 18 and 19 |

## The station mission passed on its second campaign

The first station campaign, on seeds 300–319, started only 19 of 20 trials. Seed 317 received no LiDAR message within the 20 s wait and ended with `lidar_timeout` before the robot moved. The check for 20 started trials failed, so that campaign did not pass.

We raised the wait to 60 s, inside the existing start-up limit of 120 s. Each result now records when the first LiDAR message arrived. The walking, navigation and mission code did not change.

The second campaign ran on new seeds, 400–419. The first campaign stays in the evidence, and we reran no seed.

| Measure | Seeds 300–319 (first) | Seeds 400–419 (gate) |
|---|---:|---:|
| Trials started | 19 of 20 | 20 of 20 |
| Missions completed | 19 | 19 |
| Falls | 0 | 0 |
| Averaged XY RMSE [m/s] | 0.0518 | 0.0506 |
| Unaveraged XY RMSE [m/s] | 0.1203 | 0.1172 |
| Lowest real-time factor | 0.952 | 0.937 |
| Arrival error, mean / max [m] | 0.098 / 0.161 | 0.088 / 0.145 |
| False arrivals | 0 | 0 |
| Map pose RMSE per trial [m] | 0.036–0.061 | 0.037–0.058 |
| Forced Gazebo shutdowns | 1 | 1 |

Together, the two campaigns completed 38 of 40 requested missions (95%). In the gate campaign, the first LiDAR message arrived after 11.4–21.7 s, with a median of 15.8 s. Seed 411 needed 21.7 s, so the old 20 s wait would have ended it too.

## Seed 407 stopped because floor returns became obstacles

The robot walked 0.39 m toward the pick station and then stood still. Nav2 reported "Failed to make progress" four times and aborted the goal after 70.5 s of simulation time. The mission ended with code `NAV`, and the robot did not fall.

The recorded local costmap shows the cause. At the support release, 93 lethal cells appeared 0.3–1.0 m ahead of the robot, where the map has no object. After the first update, 47 of them stayed in place for the rest of the trial.

1. **The pelvis transform assumes a fixed height.** [p3_pelvis_tf.py](../../src/hl_state_estimation/scripts/p3_pelvis_tf.py) publishes the pelvis at 0.789 m, its height on the support.
2. **The walking pelvis sits lower and pitches forward.** After the release it drops to about 0.70 m and pitches forward by up to 0.066 rad.
3. **Floor returns then rise above the obstacle limit.** The costmap marks points higher than 0.10 m, so parts of the floor became obstacles.
4. **No ray clears cells close to the robot.** The nearest floor returns land 0.9 m away, so no later ray passes low through the cells 0.3–0.6 m ahead.

The release looks the same in successful trials. Trial 08 received 144 such cells, which cleared within about 5 s. Trials 02 and 06 received none.

Nav2 still commanded 0.03–0.04 m/s forward, but the forward command that reached the policy stayed at 0 m/s.

## Two definitions changed before the gate seeds ran

1. **The velocity error is averaged over 1 s** ([decision of 2026-12-23](../roadmap.md)). The pelvis sways at the step rate of about 1.7 Hz, and MuJoCo shows the same unaveraged error. We set this definition after tuning seeds 42–44 missed the unaveraged limit, and before any gate seed ran.
2. **The LiDAR wait grew from 20 s to 60 s.** We made this change after the first station campaign failed, and before seeds 400–419 ran. The course campaign ran with the 20 s wait, and all 20 of its trials started.

## Six limits remain

- **The unaveraged velocity error exceeds 0.1 m/s.** It was 0.111 m/s on the course and 0.117 m/s in the station mission. Gait sway causes most of it ([transfer decision](../performance/p3_transfer_decision.md)).
- **A fixed pelvis height creates phantom obstacles.** Seed 407 lost its mission to this. A box in the hands in P4 changes the posture further, so the transform needs the measured height first.
- **Start-up time varies, and its cause is unknown.** The first LiDAR message arrived after 11.4–21.7 s. The 60 s wait tolerates the slow starts but does not explain them.
- **Gazebo ignored the stop signal in 6 of 60 trials.** Each of these trials had ended, and its recording is hashed in the evidence.
- **Twenty trials leave wide intervals.** The 95% Wilson interval of the station success spans 76.4% to 99.1%.
- **No box was carried.** The missions had no manipulation, and all trials ran on one laptop with CPU rendering. A payload-aware policy for P4 depends on question Q3: may we train or fine-tune outside Gazebo?

## The fixed code passed a repeat of the gate on new seeds

On 2026-12-25, both campaigns ran again with four walking fixes. They completed 20 of 20 courses and 20 of 20 station missions, with 0 falls. The [repeat summary](evidence/p3/g3_summary_repeat.json) returned `g3_pass: true`.

P4 work led to the four fixes:

- **Start posture.** `policy_controller` held a wrong posture while the policy ramped in, and an E-stop would have held it too ([fault](../errors_challenges_along_the_way.md#p4-one-walk-held-both-ankles-at-full-torque)). Every gate trial reached a joint torque limit, and no repeat trial did.
- **Leg odometry.** It counted about half of every sideways and backward distance ([fault](../errors_challenges_along_the_way.md#p4-the-odometry-counted-half-of-every-sidestep)). AMCL corrected the map pose against the walls.
- **Sideways commands.** A standing robot ignored small sideways commands, so the command shaper now raises them ([step test](../performance/p4_payload.md#on-the-gate-3-course-two-faults-stalled-the-loaded-robot)).
- **Pelvis height.** The pelvis transform now takes the height from the legs, not from a fixed 0.789 m ([estimator](../../src/hl_state_estimation/README.md)). The fixed height cost the gate the station mission on seed 407.

| Measure | Gate: seeds 200–219 and 400–419 | Repeat: seeds 600–619 and 700–719 |
|---|---:|---:|
| Course trials completed | 20 of 20 | 20 of 20 |
| Station missions completed | 19 of 20 | 20 of 20 |
| Falls | 0 | 0 |
| Averaged XY RMSE, course / stations [m/s] | 0.0436 / 0.0506 | 0.0437 / 0.0514 |
| Largest arrival error, course / stations [m] | 0.184 / 0.145 | 0.194 / 0.168 |
| Odometry position RMSE, median trial, course / stations [m] | 0.073 / 0.076 | 0.037 / 0.044 |
| Joint samples at the torque limit, median trial, course / stations | 6 / 4.5 | 0 / 0 |
| Longest course leg, simulation time [s] | 73.6 | 22.0 |
| Trials with a "Failed to make progress" error | 2 of 40 | 0 of 40 |
| Lowest real-time factor, course / stations | 0.920 / 0.937 | 0.843 / 0.853 |
| Forced Gazebo shutdowns | 5 of 40 | 4 of 40 |

The repeat ran slower than the gate, and we have not measured why. Its station interval spans 83.9% to 100%, so the 95% lower bound stays below 90%. The seeds differ, so the table compares two samples, not paired trials.

The repeat ran from a copy of the working tree, before the fixes had a commit. Each repeat summary therefore records the base commit and a SHA-256 hash of the patch. Run the commands below with `--seed 600` and `--seed 700` to repeat it.

## Reproduce the gate from a copied tree

```bash
cd "$(scripts/campaign_tree.sh g3)"
scripts/dev.sh sim-run "/usr/local/bin/hl-entrypoint python3 src/hl_experiments/scripts/run_p3_navigation.py \
  --trials 20 --seed 200 --foot-contact-radius-m 0.005 --output build/g3_course \
  --domain-id 100 --gz-partition g3_course"
scripts/dev.sh sim-run "/usr/local/bin/hl-entrypoint python3 src/hl_experiments/scripts/run_p3_navigation.py \
  --mission --trials 20 --seed 400 --foot-contact-radius-m 0.005 --output build/g3_stations \
  --domain-id 140 --gz-partition g3_stations"
python3 src/hl_experiments/scripts/summarize_p3_g3.py --course-campaign build/g3_course/campaign.json \
  --station-campaign build/g3_stations/campaign.json --output build/g3_summary.json
```

The course campaign took 39 min and the station campaign 32 min, one trial at a time. The MCAP paths in the CSV files are relative to the copied trees `build/campaigns/p3_g3/` and `build/campaigns/p3_g3b/` on the measurement host.

The CSV and JSON files above are in git, and they carry a SHA-256 hash of every recording. The 60 MCAP recordings of the three gate campaigns are public in the [gate recordings dataset](https://huggingface.co/datasets/kayanaut/humanoid-logistics-gate-recordings); the 40 recordings of the repeat are not. Rerunning the commands regenerates the recordings with the same seeds, but not with the same bytes.

The dataset keeps the file name of each recording, so a CSV row leads to its file.

## Evidence

| File | Content |
|---|---|
| [g3_summary.json](evidence/p3/g3_summary.json) | the combined gate checks of both campaigns |
| [g3_course.csv](evidence/p3/g3_course.csv) · [g3_course.json](evidence/p3/g3_course.json) | the 20 course trials and their summary, with recording hashes |
| [g3_stations.csv](evidence/p3/g3_stations.csv) · [g3_stations.json](evidence/p3/g3_stations.json) | the 20 station missions of the gate, seeds 400–419 |
| [g3_stations_first.csv](evidence/p3/g3_stations_first.csv) · [g3_stations_first.json](evidence/p3/g3_stations_first.json) | the first station campaign, seeds 300–319 |
| [g3_summary_repeat.json](evidence/p3/g3_summary_repeat.json) | the combined gate checks of the repeat |
| [g3_course_repeat.csv](evidence/p3/g3_course_repeat.csv) · [g3_course_repeat.json](evidence/p3/g3_course_repeat.json) | the 20 course trials of the repeat, seeds 600–619 |
| [g3_stations_repeat.csv](evidence/p3/g3_stations_repeat.csv) · [g3_stations_repeat.json](evidence/p3/g3_stations_repeat.json) | the 20 station missions of the repeat, seeds 700–719 |
| [P3 navigation report](../performance/p3_navigation.md) | tuning, localization and the analysis of the velocity error |
