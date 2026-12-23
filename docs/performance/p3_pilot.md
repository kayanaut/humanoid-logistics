# The pre-trained policy stands and walks in Gazebo and in local MuJoCo

Three Gazebo pilots without sensors completed a 5 m walk and controlled stop without falls.
Each used NVIDIA's pinned AGILE History policy on CPU and ran 65.020 s of active simulation.
The later 20 m Nav2 trials completed all four turns, but their unaveraged velocity RMSE missed the Gate 3 limit of 0.1 m/s.

Paths under `data/` name raw results that stay on the measurement host; the repository does not publish them.

## The installed policy bundle matches immutable NVIDIA sources

The History YAML comes from Isaac ROS learned-policies commit
[`564e93b`](https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_learned_policies/tree/564e93b21d41b1d8048a224288969fed09727660).
The ONNX model comes from AGILE commit
[`ad4ff6e`](https://github.com/nvidia-isaac/WBC-AGILE/tree/ad4ff6ee6b38da207592b3e71dcee4c118049f6d).
The YAML maps observations across 29 joints and outputs targets for 14 leg and waist joints.

The export contains `agile_velocity.yaml` and `agile_velocity.onnx`, with no safetensors state file.
Its history tensors start at zero, as the YAML specifies.

| Artifact | SHA-256 |
|---|---|
| YAML | `b2648754c57863704225f47035b6628d6e1a68829673b759bff2e40cced0c0c2` |
| ONNX | `8995f2462ba2d0d83afe08905148f6373990d50018610663a539225d268ef33b` |

CMake verifies both hashes and installs the bundle under `share/hl_control/policies/`.

## Local CPU MuJoCo runs the 60 s reference without a fall

The frozen sequence stands for 10 s, walks forward for 20 s, stops for 10 s, turns for 10 s, and stops for 10 s.
The phase sequence lives in [p3_profiles.py](../../src/hl_experiments/scripts/p3_profiles.py).
The run used MuJoCo 3.3.5, 2 ms physics steps, and 50 Hz policy updates.

The robot stayed up for 60 s after a 5 s gantry release, with a pelvis height of at least 0.692 m.
It walked at 0.213 m/s for a 0.25 m/s command and turned at 0.195 rad/s for 0.2 rad/s.
The C++ adapter replay matched joint targets within 0.000000012 rad over 3,000 samples.
See the run summary (`data/p3/mujoco_reference_pd_every_step/summary.json`) and input trace (`data/p3/mujoco_reference_pd_every_step/reference.jsonl`).

### An earlier fall came from our script, not from the policy

The first script computed joint torques only every 20 ms and held them.
That robot fell at 5.34 s, 0.34 s after the gantry release.
The script now computes torques at every physics step, as Gazebo does; the failed run (`data/p3/mujoco_reference_gantry/summary.json`) stays saved.

This local CPU reference is not NVIDIA's Isaac ROS runtime.
The Ubuntu 24.04 host runs ROS Jazzy and cannot use the Isaac ROS 5.0 binary setup, which targets ROS Lyrical.
See NVIDIA's [AGILE deployment guide](https://nvidia-isaac-ros.github.io/v/release-5.0/repositories_and_packages/isaac_ros_deploy/tutorials/deploy_agile.html).

## The Gazebo pilot without sensors completed three independent trials

The opt-in launch set `camera:=false` and `lidar:=false` for the control-only pilot.
Each trial used an isolated ROS domain, Gazebo partition, output directory, and MCAP.

| Trial | Result | Startup [s] | Active sim [s] | Active wall [s] | Shutdown [s] | Total wall [s] | RTF | Evidence |
|---:|---|---:|---:|---:|---:|---:|---:|---|
| 0 | Complete, 0 falls | 7.512 | 65.020 | 65.258 | 0.628 | 73.692 | 0.996 | result (`data/p3/pilot_contact_validated/trial_00/result.json`), MCAP (`data/p3/pilot_contact_validated/trial_00/bags/20261221T175931Z_p3_trial_00/metadata.yaml`) |
| 1 | Complete, 0 falls | 10.513 | 65.020 | 75.102 | 0.679 | 86.524 | 0.866 | result (`data/p3/pilot_contact_validated/trial_01/result.json`), MCAP (`data/p3/pilot_contact_validated/trial_01/bags/20261221T180045Z_p3_trial_01/metadata.yaml`) |
| 2 | Complete, 0 falls | 10.514 | 65.020 | 76.116 | 0.780 | 87.621 | 0.854 | result (`data/p3/pilot_contact_validated/trial_02/result.json`), MCAP (`data/p3/pilot_contact_validated/trial_02/bags/20261221T180211Z_p3_trial_02/metadata.yaml`) |

Each run ramped the policy for 5 s with support, stood unsupported for 30 s, walked at 0.25 m/s for 20 s, and stopped for 10 s.
Policy traces show 50 Hz updates and zero deadline misses.
Ground-truth planar RMSE ranged from 0.0616–0.0743 m/s, while yaw RMSE ranged from 0.0597–0.0638 rad/s.

Gazebo contact-point measurements estimate 0.289–0.425 m of foot slip across the three trials.
The previous ankle-link proxy reported 10.63–17.49 m and did not measure foot-ground motion.
The HAL effort ratio reached 1.0, with 4, 7, and 7 saturated joint samples.

## A 50-trial pilot batch without sensors projects 34.4 minutes on two workers

The three trials took 247.837 s total, or 82.612 s per trial on average.
That average projects 34.4 min for 50 trials on two workers and 17.2 min on four workers.
These are compute estimates; the P3 route workload has measured two-worker RTF values from 0.818–0.879.

No Slurm batch or four-worker batch ran, and queue time remains unmeasured.
The P3 control pilot keeps both sensors off, while Nav2 route trials enable headless LiDAR.
The [route evidence](p3_navigation.md) remains diagnostic and does not replace the Gate 3 campaigns.
