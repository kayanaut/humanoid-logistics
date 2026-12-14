# Physics-only grasps held the box in 46 of 50 trials, but half tilted more than 10°

Frozen contact settings raised the physics-only grasp rate to 46 of 50 trials (92%), above the 70% target. The [squeeze spike](p1_squeeze_spike.md) had measured 0 of 20 with an earlier skill design. Only 25 of the 50 boxes stayed within 10° of tilt, so physics-only grasps are not yet fit for placement.

**Status:** measured 2026-12-14 on the reference laptop, with the working tree after commit `668fca9`. Each trial ran headless, without camera or LiDAR, and took the box pose from simulator ground truth.

## The physics engine leaves the squeeze geometry as the main lever

DART, the physics engine behind Gazebo Harmonic, offers fewer contact settings than the roadmap assumed. Three findings come from reading the DART 6.13 and gz-physics 7 sources and the generated robot SDF.

- **Friction takes the minimum.** DART's default contact handler combines two friction coefficients with `std::min`. The palm pads keep the SDF default of μ = 1.0, so the box μ of 0.4–0.6 sets the grip.
- **Soft contact does not apply.** DART ignores the ODE parameters `soft_cfm`, `soft_erp`, `kp` and `kd`. It reads μ, μ2, `fdir1`, slip compliance and restitution.
- **Pad tags do not reach the pads.** The SDF converter merges each rubber hand into its wrist link. A `<gazebo reference>` tag on the hand link is dropped, so pad friction cannot change without a model restructure.

The box friction comes from the seeded cell and stays as in G1. Raising the pad μ above 1.0 would not change the minimum, so the tuning varied the arm motion instead.

## The squeeze depth limited the grasp more than friction did

At the start, no physics-only pick reached the lift. The default 0.04 m squeeze needed an arm pose that brought the elbows within 3 mm of the torso, and the planner requires 5 mm.

| Configuration | Seeds | Held 2 s | Tilt ≤ 10° | Median lift | Median tilt | Failures |
|---|---|---:|---:|---:|---:|---|
| Squeeze 0.04 m, default arm gains | 0–3 | 0/4 | – | – | – | 4 self-clearance |
| Squeeze 0.04 m, P1 arm gains | 0–3 | 0/4 | – | – | – | 3 self-clearance, 1 pose race |
| Squeeze 0.02 m | 0–3 | 3/4 | not logged | – | – | 1 self-clearance |
| Squeeze 0.02 m, offset 0.03 m | 0–3 | 2/4 | not logged | – | – | 1 self-clearance, 1 MoveIt |
| Squeeze 0.01 m | 0–3 | 3/4 | not logged | – | – | 1 self-clearance |
| Squeeze 0.01 m, offset 0.03 m | 0–3 | 2/4 | not logged | – | – | 1 self-clearance, 1 MoveIt |
| Squeeze 0.01 m, waist on | 0–7 | 4/8 | 0/4 | 4.5 cm | 17.6° | 3 self-clearance, 1 settling |
| Squeeze 0.01 m, waist off | 0–7 | 5/8 | 4/5 | 9.6 cm | 6.6° | 2 self-clearance, 1 pose race |
| Squeeze 0.01 m, free roll | 0–7 | 7/8 | 2/7 | 5.1 cm | 18.9° | 1 self-clearance |
| Squeeze 0.01 m, free roll, offset 0.02 m | 0–7 | 7/8 | 4/7 | 6.3 cm | 8.9° | 1 MoveIt |
| **Squeeze 0.01 m, roll fallback (frozen)** | 0–7 | **8/8** | 5/8 | 7.5 cm | 8.2° | none |

"Held 2 s" is the roadmap's grasp KPI: the box stays 2 cm above its grasp height for 2 s. The offset shifts the palms along the face, away from the torso. The "pose race" was a skill-server bug, fixed during the sweep. Seeds 0, 1 and 3 of the frozen configuration ran twice, because a source edit during the first run stopped the skill server.

Three choices follow from the sweep, and `hl_manipulation/contact.py` freezes them:

- A 0.01 m squeeze keeps the 5 mm self-clearance; deeper squeezes gained nothing.
- The waist stays fixed, because turning it during the squeeze tilted the box by a median 17.6°.
- The palms keep a fixed roll, which lifted the box 9.6 cm at 6.6° median tilt. A free roll is the fallback when no fixed-roll plan exists, because it holds more boxes but tilts them more.

All trials after the first row used the stiff P1 arm gains, which now apply in both grasp modes. The [per-trial table](../gates/evidence/contact/sweep.csv) lists every sweep trial.

## Fifty trials confirmed the rate, and the fallback traded tilt for holds

The final run used seeds 0–49 with the frozen settings and no overrides. The [per-trial results](../gates/evidence/contact/physics50.csv) give lift, tilt and palm roll for every trial.

| Measure | Result |
|---|---|
| Held 2 s (the grasp KPI) | 46/50 (92%); Wilson 95% interval 81.2–96.8% |
| Held with tilt ≤ 10° | 25/50 (50%) |
| Held with lift ≥ 8 cm and tilt ≤ 15° (the spike's test, without slip) | 28/50 (56%) |
| Lift of the held boxes: median, range | 8.8 cm, 3.0–10.9 cm |
| Tilt of the held boxes: median, 90th percentile, maximum | 8.6°, 25.0°, 39.1° |
| Trial time, median | 78.7 s |

The fixed palm roll planned 35 picks, and all 35 held at a median tilt of 7.7°. The free-roll fallback ran on the other 15 and held 11, at a median tilt of 19.4°. All four failures stopped on self-clearance: seeds 20 and 43 at contact, 48 at the squeeze and 26 at the lift.

Seed 46 held its box, but a transform publisher then ignored the shutdown signal for 5 s. The runner marked that trial as an infrastructure fault, and the grasp count includes it.

## Physics-only placement needs a tilt fix first

The trials stop after the hold, so they do not test carry or placement with physics only. The placement check rejects a tilt above 10°, which half of the held boxes exceeded.

Two leads remain for P4, which reports physics and assisted grasps separately. The fallback could limit the free roll to a few degrees. A longer palm-pad box would also resist the box's turn about the palm normal.

## The frozen settings are in the code and under test

`test_contact_parameters.py` fails if the settings drift from this note. The offline replay needed the fallback on the same six seeds as the simulator. The test checks four things:

- the values in `contact.py`;
- that the skill server declares them as its defaults;
- that the box μ range stays at or below the pad μ;
- that the server's planner, replayed without Gazebo, plans seeds 0–19 with 5 mm self-clearance and the fallback on at most 6 of them.

`test_description.py` checks that the generated SDF keeps both lumped palm pads without a surface override.

The assisted grasp of G1 does not read these settings. A 10-seed assisted regression on the closeout tree, with the new collision matrix, succeeded in 10 of 10 missions. The audit verified every outcome from MCAP. The largest placement error was 4.19 mm. [Evidence](../gates/evidence/contact/assisted_regression.csv)

## Reproduce

Run the 50 physics-only trials in the project container:

```bash
scripts/dev.sh sim-run "python3 src/hl_experiments/scripts/run_p1_campaign.py \
  --seeds 0-49 --grasp-mode physics --grasp-only --object-source sim_ground_truth \
  --no-camera --no-lidar --no-record --domain 100 --run-id physics50 \
  --output build/p1_closeout/physics50"
```

A sweep configuration is a parameter YAML for the skill server, passed with `--launch-arg manipulation_params:=PATH`. For example, this file restores the free roll:

```yaml
/**:
  ros__parameters:
    physics_free_roll: true
```

Run the assisted regression with the [campaign procedure](p1_campaign_speedup.md), using `--seeds 0-9` and two workers.
