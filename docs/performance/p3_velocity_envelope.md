# The policy tracks 0.2–0.4 m/s, while 0.1 m/s falls in a dead zone

Three speed-step and three ramp trials completed without falls. Their unsupported planar RMSE
ranged from 0.089–0.094 m/s, and their minimum RTF ranged from 0.985–0.988. The profile-level
RMSE passes the 0.1 m/s Gate 3 limit, but the lowest step did not produce useful motion.

## The speed steps show a repeatable linear response above 0.1 m/s

| Forward command | Mean actual speed across trials | Per-step RMSE range |
|---:|---:|---:|
| 0.1 m/s | 0.010 m/s | 0.092 m/s |
| 0.2 m/s | 0.151–0.163 m/s | 0.072–0.082 m/s |
| 0.3 m/s | 0.261–0.266 m/s | 0.042–0.051 m/s |
| 0.4 m/s | 0.355–0.358 m/s | 0.054–0.055 m/s |

The 0.1 m/s command generated almost no forward motion despite an RMSE below 0.1 m/s. A low
aggregate RMSE therefore does not prove that the robot reached its goal. The 0.2–0.4 m/s commands
produced consistent movement, although actual speed stayed below the requested value.

The 20 s ramp from 0 to 0.4 m/s repeated this result. Actual speed averaged 0.015–0.027 m/s near
the 0.1 m/s command, 0.159–0.161 m/s near 0.2 m/s, 0.264–0.274 m/s near 0.3 m/s, and
0.350–0.353 m/s near 0.4 m/s.

## Turn steps bound Nav2 commands at 0.3 rad/s

Three turn-step trials completed without falls, at RTF 0.987–0.998. The 0.1 rad/s command
produced only 0.019–0.058 rad/s mean yaw, which confirms the low-speed dead zone.

| Yaw command | Mean actual yaw | Per-step RMSE | Peak absolute yaw |
|---:|---:|---:|---:|
| 0.1 rad/s | 0.019–0.058 rad/s | 0.058–0.084 rad/s | 0.243 rad/s |
| 0.2 rad/s | 0.134–0.159 rad/s | 0.090–0.107 rad/s | 0.356–0.447 rad/s |
| 0.3 rad/s | 0.262–0.264 rad/s | 0.102–0.107 rad/s | 0.493–0.589 rad/s |

The opt-in P3 launch now caps Nav2 at the largest tested command, 0.3 rad/s. The shared P2
configuration remains unchanged. Route-level turning still needs sensor-enabled Gazebo validation.

## The P3 step and ramp profiles reproduce these measurements

Run the diagnostic profiles with:

```bash
ros2 run hl_experiments run_p3_pilot.py --profile velocity_step --trials 3 \
  --output data/p3/velocity_step
ros2 run hl_experiments run_p3_pilot.py --profile velocity_ramp --trials 3 \
  --output data/p3/velocity_ramp
```

Each profile releases the pelvis support after a 5 s ramp. The step profile tests 0.1, 0.2, 0.3,
and 0.4 m/s, then a stop and a 0.2 rad/s yaw command. The ramp rises to 0.4 m/s, holds, decelerates,
and ends with a 0.2 rad/s yaw command.

Trial results and their MCAPs live under `data/p3/velocity_step/`, `data/p3/velocity_ramp/`,
and `data/p3/turn_step/`.
Each campaign JSON records separate startup, active, shutdown, total wall, simulated time, and RTF.

## The turn-step evidence is reproducible with the checked-in profile

The `turn_step` profile tests 0.1, 0.2, and 0.3 rad/s, with settling periods between commands:

```bash
ros2 run hl_experiments run_p3_pilot.py --profile turn_step --trials 3 \
  --output data/p3/turn_step
```

The alignment and velocity measurements remain diagnostic. The ankle-link slip proxy also needs
Gazebo contact validation before P3 can claim ground-relative foot slip or pass Gate 3.
