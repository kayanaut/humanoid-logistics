# Four workers cut P1 turnaround by 58% on the matched sample

Use four local workers for headless Gate 1 trials on this workstation. All four seeds matched the serial outcomes in 62.9 s, down from 150.3 s. The two-worker run needed a forced Gazebo shutdown, so it failed the infrastructure check.

The [50-seed gate report](../gates/G1_report.md) records 48 successes and 2 controller timeouts in 860.989 s, including three shutdown retries. The serial rate projects to 1,878.7 s for 50 seeds. The matched four-seed run is the only direct serial comparison.

## The same four seeds passed serially and with four workers

The comparison used seeds 0, 1, 4 and 6 on a GeForce RTX 4050 Laptop GPU. Each container could use up to 8 CPUs. The [frozen manifest](../gates/evidence/p1/snapshot.json) identifies the source, image, cell, and launch settings.

| Local workers | Elapsed | Verified trials/h | Speedup | Missions succeeded | Clean trials | Infrastructure failures |
|---:|---:|---:|---:|---:|---:|---:|
| [1 worker](../gates/evidence/p1/serial.csv) | 150.299 s | 95.81 | 1.00× | 4/4 | 4/4 | 0 |
| [2 workers](../gates/evidence/p1/w2.csv) | 106.886 s | 101.04 | 1.41× | 4/4 | 3/4 | 1 |
| [4 workers](../gates/evidence/p1/w4.csv) | 62.902 s | 228.93 | 2.39× | 4/4 | 4/4 | 0 |

All 12 MCAPs independently confirmed the hold, release, terminal state and slot placement. Gazebo needed SIGKILL after the two-worker seed 4 mission finished. Its recording remains in the evidence, and the throughput calculation excludes that trial.

Elapsed time includes startup and shutdown. Medians below describe clean trials only. Detection can overlap startup because the perception node starts before the mission.

| Local workers | Startup | Detection | IK | Planning | Execution | Shutdown |
|---:|---:|---:|---:|---:|---:|---:|
| 1 worker | 13.350 s | 0.027 s | 0.153 s | 0.394 s | 12.077 s | 3.093 s |
| 2 workers | 12.540 s | 0.036 s | 0.234 s | 0.302 s | 12.093 s | 3.190 s |
| 4 workers | 15.128 s | 0.054 s | 0.312 s | 0.526 s | 23.309 s | 5.277 s |

The comparison tests outcome equality on one matched sample. It cannot establish the distribution of serial variability. Slurm timing, allocation isolation, and rendering on a compute node remain pending because this host lacks Slurm clients.

## The new grasp avoids long IK searches

The original approach left too little room for the wrist at contact. The revised approach angles both pads inward and preserves the measured transforms during the lift. The wrist supports one fixed attachment, while both arms track the rigid grasp.

The maximum predicted static wrist load fell below 5 N·m across 50 nominal scenarios. The new assisted gains compensate gravity while preserving the original actuator limits. Physics-only trials retain the original gains.

The saved lift passed three [CPU-only MoveIt replays](../gates/evidence/p1/replays.json) at both 8% and 55% motion scaling. The minimum clearance stayed at 24.9 mm. Mean planning times were 26.7 ms and 30.1 ms, respectively.

The saved collision case failed all three replays at both settings. No valid trajectory existed for a path clearance measurement. In Gazebo, seed 48 exposed a separate retreat problem after release.

Reversing the angled palm normals pushed the hands beyond reach. Opening each palm 40 mm laterally and retracting both 10 mm restored reach. Seed 48 then completed retreat IK in 8 ms and placed within 2.5 mm.


## Reproduce the comparison on one frozen workspace

Run from the repository root, or from a copy that `scripts/campaign_tree.sh NAME` builds under `build/campaigns/`. The packages are symlinks, so an edit in the original tree would change a run in progress. Build the image and workspace once, then freeze the source and settings. Use a new output directory for each experiment.

```bash
scripts/slurm/submit_p1.sh prepare
ROOT=build/p1_repeat
SNAPSHOT=$ROOT/snapshot/baseline_snapshot.json
python3 scripts/freeze_p1_snapshot.py --output-dir "$ROOT/snapshot" --seeds 0-49 \
  --cpu-quota 8 --domain-base 60
scripts/dev.sh sim-run "python3 src/hl_experiments/scripts/run_p1_campaign.py \
  --seeds 0,1,4,6 --domain 60 --run-id reference --output $ROOT/serial \
  --snapshot-manifest $SNAPSHOT"
for n in 2 4
do
  python3 scripts/run_p1_local_array.py --workers "$n" --seeds 0,1,4,6 \
    --domain-base 60 --output "$ROOT/w$n" --run-id "repeat_w$n" \
    --snapshot-manifest "$SNAPSHOT" --baseline-campaign "$ROOT/serial/campaign.json"
done
```

Check each `local_array.json` for matching outcomes, complete evidence and zero infrastructure failures. Choose the fastest qualifying worker count. Pass that count through `WORKERS` for the acceptance run.

```bash
python3 scripts/run_p1_local_array.py --seeds 0-49 --workers "$WORKERS" \
  --domain-base 60 --output "$ROOT/acceptance" --run-id acceptance \
  --snapshot-manifest "$SNAPSHOT"
scripts/dev.sh cpu-run "python3 src/hl_experiments/scripts/audit_p1.py $ROOT/acceptance/local_array.json"
```

The runner records lean MCAPs and a terminal KPI row per mission. It verifies RGB, depth and LiDAR messages during each launch. The independent audit reads the recorded ground truth, safety state, mission events, and attachment transitions.

## Keep infrastructure retries separate from mission failures

**Since P2, a forced Gazebo shutdown needs no retry.** The runner keeps the mission result and reports `forced_shutdowns` separately, and the audit must still confirm the recording. The steps below reproduce the Gate 1 campaign under its original rule.

Inspect the audit and original logs before a retry. Only a forced Gazebo shutdown after recorder closure qualifies. Repeat those seeds on the same frozen settings and worker limit, with fresh output paths.

```bash
python3 scripts/run_p1_local_array.py --seeds "$RETRY_SEEDS" --workers "$WORKERS" \
  --domain-base 60 --output "$ROOT/retry" --run-id retry --snapshot-manifest "$SNAPSHOT"
scripts/dev.sh cpu-run "python3 src/hl_experiments/scripts/audit_p1.py $ROOT/retry/local_array.json"
python3 src/hl_experiments/scripts/reconcile_p1.py "$ROOT/acceptance/local_array.json" \
  "$ROOT/retry/local_array.json" --output "$ROOT/verified"
scripts/dev.sh cpu-run "python3 src/hl_experiments/scripts/audit_p1.py $ROOT/verified/local_array.json"
```

The report keeps the initial failures, adds repeat time and verifies the unchanged action and safety outcomes. A controller failure remains a failed mission.

## Replay planning on CPUs before testing controllers in Gazebo

Each trial stores its inputs under `moveit_cases`. Use the saved IK case when the motion fails before MoveIt. Use the MoveIt request for planning failures.

```bash
CASES=docs/gates/evidence/p1/cases
CASE=$CASES/lift.json
scripts/dev.sh cpu-run "python3 src/hl_experiments/scripts/replay_p1_case.py $CASE \
  --domain 120 --repeats 3 --output $ROOT/replay"
scripts/dev.sh cpu-run "python3 src/hl_experiments/scripts/replay_p1_case.py $CASE \
  --domain 120 --motion-scale 0.55 --repeats 3 --output $ROOT/faster"
scripts/dev.sh cpu-run "python3 src/hl_experiments/scripts/replay_p1_case.py \
  $CASES/lateral_retreat.json --output $ROOT/retreat"
```

The [case directory](../gates/evidence/p1/cases/) includes the lift, collision and retreat captures. The lateral retreat case changes only the requested translations from the failed retreat.

MoveIt loads the saved planning scene and start state, then plans with execution disabled. The IK replay runs the project's joint and clearance checks. Only Gazebo tests tracking, attachment, lift and release.

A grasp-only diagnostic takes the box pose from simulator ground truth. Disable both sensors explicitly for this diagnostic. The acceptance campaign always uses fiducial perception and both sensors.

```bash
scripts/dev.sh sim-run "python3 src/hl_experiments/scripts/run_p1_campaign.py \
  --seeds 0 --domain 115 --run-id physics --output $ROOT/physics \
  --grasp-only --grasp-mode physics --object-source sim_ground_truth --no-camera --no-lidar"
```

## Submit CPU and GPU jobs separately on Slurm

Prepare the shared workspace once before freezing it. Compute nodes need the same image, workspace paths, and container runtime. Run the following submissions separately.

```bash
printf '%s\n' "$CASE" > "$ROOT/replay_cases.txt"
scripts/slurm/submit_p1.sh replay "$ROOT/replay_cases.txt"
export P1_SNAPSHOT_MANIFEST=$SNAPSHOT
P1_ARRAY=0%1 scripts/slurm/submit_p1.sh gazebo
```

Verify one compute node first. Check that the task received its allocated GPU and that the trial recorded RGB, depth, LiDAR, and its own MCAP. Then compare two tasks with four tasks.

```bash
P1_ARRAY=0,1,4,6%2 scripts/slurm/submit_p1.sh gazebo
P1_ARRAY=0,1,4,6%4 scripts/slurm/submit_p1.sh gazebo
python3 scripts/slurm/report_p1.py "build/p1_speedup/slurm_gazebo/$JOB_ID" "$ROOT/serial/campaign.json"
```

Run the report after each array finishes, setting `JOB_ID` to its Slurm array ID. Elapsed time spans submission through the last recorded task, including queue time. Missing tasks invalidate the comparison.

## Historical baselines explain the original failures

The earlier campaign CSV recorded seed 0 passing and seeds 1, 4 and 6 failing clearance. A subsequent A2 baseline produced a different outcome. These measurements predate the current assisted grasp and carry no weight in Gate 1.

| Run | Elapsed | Speedup | Throughput | Passed | Complete MCAPs |
|---|---:|---:|---:|---:|---:|
| Serial baseline A2 | 784.9 s | 1.00× | 18.34 trials/hour | 0/4 | 4/4 |
| Local, 2 workers | 487.0 s | 1.61× | 29.57 trials/hour | 0/4 | 4/4 |
| Local, 4 workers | 342.0 s | 2.30× | 42.11 trials/hour | 1/4 | 4/4 |

A2 used snapshot `4c537eca7f88abfb4435f8d591fa5a204d3d94150d1bc1370800e2bf4e4151d9`. Its four-worker outcomes differed from serial execution. Some early runs also lacked complete KPI rows.

## CPU-only replays isolate planning-scene and IK costs

`scripts/dev.sh cpu-run` starts the planning container without requesting a GPU. The replay script applies saved robot state, planning scene, attached box, allowed-collision matrix, and motion request without starting Gazebo.

| Replay | Result | Planning time | Minimum clearance |
|---|---|---:|---:|
| Seed 0 attached-box pass | 1/1 passed | 36.6 ms | 11.4 mm |
| Seed 4 duplicate-box failure, unchanged scene | 3/3 failed before planning | 0 ms | Not applicable |
| Seed 4 after removing attached/world duplicate | 3/3 passed | 14–33 ms | 10.4–10.7 mm |

The seed 4 failure scene contained `box` as both a world object and an attached object. MoveIt rejected the start state with a `box - box` collision. Removing the duplicate world object produced valid plans in all three replays.


An earlier lift search needed 389 reseeds at IK seed 42. A different seed improved that one replay but failed hold verification in Gazebo. The accepted grasp retains seed 42 and changes the approach geometry instead.
