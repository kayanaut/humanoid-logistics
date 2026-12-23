# Contact evidence is available, but the tested radius did not improve tracking

Three 65.02 s Gazebo pilots recorded foot-ground contacts and estimated 0.289–0.425 m of contact slip.
Three 20 m Nav2 routes at the 5 mm baseline reported 1.611–1.937 m of slip and no falls.
A matched 10 mm radius trial increased slip to 2.432 m and planar RMSE to 0.1109 m/s.

## The one-factor matrix remains available for follow-up

Run the checked-in matrix with:

```bash
ros2 run hl_experiments run_p3_sweep.py \
  --matrix $(ros2 pkg prefix hl_experiments)/share/hl_experiments/config/p3_alignment.yaml \
  --output data/p3/alignment
```

The matrix repeats each condition 3 times with a 60 s velocity-step profile.
It varies policy-emitted PD gain scale, controller rate, rotor armature, command delay, friction, foot-contact radius, physics step, engine, and ground friction.
The `bullet-featherstone` case records a startup failure when Gazebo lacks that engine.

## Current evidence supports a control-response check next

Turns and steady walking produce 79.2% of route-level planar error energy, with lateral error dominant.
The 10 mm contact trial did not improve tracking or slip, so retain the 5 mm radius.
Test one actuator or policy-gain factor on matched seed 42 before launching the Gate 3 campaign.

The local CPU MuJoCo run completed 60 s without a fall and matched adapter targets within 0.000000012 rad.
NVIDIA Isaac ROS runtime validation remains unavailable.
Headless Gazebo LiDAR worked with CPU llvmpipe; GPU rendering remains unmeasured.
