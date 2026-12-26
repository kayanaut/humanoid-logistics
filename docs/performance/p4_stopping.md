# With a box of up to 1 kg, the robot stops as it does with empty hands

A 1 kg box leaves the stop unchanged: the robot travels a median 7 cm after the command goes to zero, against 6 cm without a box. A 1.9 kg box raises that to 10 cm, whether one wrist or both carry it. Walking deliveries therefore carry 0.5 to 1.0 kg for now.

None of 352 stops repeated the 59 cm overrun of [delivery seed 4](p4_delivery.md). Its cause stays open.

## The mass sets the travel, not the number of wrists

Each row holds 40 stops in Gazebo, with the simulator's true pose. The robot walked straight at 0.2 or 0.3 m/s, along a left or right arc, or backwards, and stopped after 2.5 to 3.5 s. The travel is the largest distance from the point of the stop command.

| Box | Median travel | Largest travel | Stops over 15 cm |
|---|---:|---:|---:|
| none | 6 cm | 22 cm | 3 of 40 |
| 1.0 kg on one wrist | 7 cm | 14 cm | 0 of 40 |
| 1.9 kg on one wrist | 10 cm | 25 cm | 8 of 40 |
| 1.9 kg on both wrists | 10 cm | 20 cm | 7 of 40 |

## A turn before the stop does not cause the overrun

On seed 4, the robot got only a turn command for the last 0.7 s before the stop, yet it walked forward at about 0.22 m/s. It then walked on under a zero command until the truck held it. The recorded policy input was zero during that time, so the command path worked.

We repeated this sequence 56 times without the brake. The longest travel was 6 cm with 1.0 kg and 15 cm with 1.9 kg.

## The new brake ended two slow run-ons in a delivery

The [velocity gate](../../src/hl_navigation/README.md#only-the-velocity-gate-publishes-cmd_vel) now watches the robot after a stop. If the robot still moves faster than 0.12 m/s after 1.0 s, the gate commands 0.2 m/s against the motion.

| Box on one wrist | Brake | Median travel | Largest travel | Stops over 15 cm | Pushes |
|---|---|---:|---:|---:|---:|
| 1.0 kg | off | 7 cm | 14 cm | 0 of 40 | – |
| 1.0 kg | on | 7 cm | 21 cm | 3 of 40 | 2 |
| 1.9 kg | off | 10 cm | 25 cm | 8 of 40 | – |
| 1.9 kg | on | 10 cm | 27 cm | 4 of 40 | 5 |

The brake did not shorten ordinary stops, because most of their travel happens in the first second. The 21 cm stop had covered its distance before the push. The brake is a bound for the rare case.

That case came in [delivery seed 9](p4_delivery.md), with 0.95 kg. At the truck, the robot twice still crept forward at about 0.12 m/s, 1 s after the stop, and each push ended the motion. A steady gait of 0.2 m/s, as on seed 4, has not met the brake yet.

## Limits

- **Closer pose.** The trials held the box in the `carry_close` posture. A picked box sits 4 cm farther forward.
- **Short walks.** Each walk took 2.5 to 3.5 s, while Nav2 walks for longer and changes its command more often.
- **Rare event.** The overrun came once in six deliveries, so 352 stops without one do not rule it out. A light box does not rule out a slow run-on either.

[p4_stopping.json](p4_stopping.json) holds every stop and the hash of each recording. [`p4_stop_trials.py`](../../src/hl_experiments/scripts/p4_stop_trials.py) repeats the trials.
