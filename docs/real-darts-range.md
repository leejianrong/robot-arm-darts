# Real darts range (2.37 m): the maths and the numbers

Why this exists: the twin throws at a board 0.5 m away because the servo speed limit reaches no further. A real darts board is 2.37 m from the throw line. This page keeps the calculations so nobody redoes them. Pandan card DART-33.

## Setup numbers (all from `twin.yaml` or the regulation)

| Quantity | Value |
|---|---|
| Throw line to board face | 2.37 m (regulation) |
| Board centre height | 1.73 m |
| Release point (measured on the 0.5 m throw) | about 1.9 m high, 0.1 m in front of the base axis |
| Horizontal flight dx | 2.37 - 0.1 = 2.27 m |
| Height change dz | 1.73 - 1.9 = -0.17 m |
| Gravity g | 9.81 m/s^2 |
| Arrival-angle margin the search keeps | 0.7 rad (40 deg) of the 0.9 rad stick limit (guesses, ADR-0005) |
| Joint speed limit in the twin now | 4.5 rad/s (datasheet 4.71 rad/s = 0.222 s per 60 deg, minus a buffer) |
| Release speed that gives | about 2.5 to 2.8 m/s (measured) |

## Release speed needed, no drag

Ballistic flight from release at angle a above horizontal and speed v:

    dz = dx tan(a) - g dx^2 / (2 v^2 cos^2(a))
    v  = sqrt( g dx^2 / (2 cos^2(a) (dx tan(a) - dz)) )
    flight time t = dx / (v cos(a))
    arrival angle below horizontal = atan( (g t - v sin(a)) / (v cos(a)) )

| Release angle | Speed v | Flight time | Arrival angle |
|---|---|---|---|
| 10 deg | 6.8 m/s | 0.34 s | 18 deg down |
| 20 deg | 5.4 m/s | 0.45 s | 27 deg down |
| 30 deg | 4.8 m/s | 0.55 s | 36 deg down |
| 45 deg | 4.6 m/s | 0.71 s | 49 deg down |

Reading: about 4.8 to 5.4 m/s at a 20 to 30 deg release, which arrives within the 0.7 rad margin (the dart flies point-first along its path, so a steeper arc arrives steeper). Real drag costs a few percent more. The arm now gives 2.8 m/s, so it needs about 1.8x the speed.

## What the simulation says the servo must do (measured)

First guess, from speed alone: release speed scales with joint speed (tip speed = rate x reach), so 2.8 m/s at 4.5 rad/s suggests about 8 to 9 rad/s. **That guess was wrong.** Throwing the 0.5 m throw with the speed limit raised from 4.5 to 14 rad/s at the stock torque (2.94 N.m) changes the release speed from 2.49 to 2.42 m/s. The arm is torque-limited, not speed-limited. Raising torque at fixed speed does help (9 rad/s: 6 N.m gives 6.0 m/s, untuned).

Scripted reach search at 2.37 m (differential evolution over a planar three-joint throw, about 10,800 throws per cell, seed 1, board stays at 2.37 m, 1.4 m stand, run on a CPU pod, `JOB=reach`). "Hits" means the dart lands inside the 17 cm scoring radius and sticks; miss is from the board centre.

| Speed limit | Torque limit | Best miss | Arrival | Hits board |
|---|---|---|---|---|
| 7 rad/s | 2.94 N.m | none reaches | | no |
| 7 rad/s | 4 N.m | 0.76 m | 40 deg | no |
| 7 rad/s | 6 N.m | 0.06 m | 38 deg | yes |
| 7 rad/s | 8 N.m | 0.05 m | 34 deg | yes |
| 9 rad/s | 2.94 N.m | none reaches | | no |
| 9 rad/s | 4 N.m | 0.67 m | 41 deg | no |
| 9 rad/s | 6 N.m | 0.07 m | 40 deg | yes |
| 9 rad/s | 8 N.m | 0.06 m | 9 deg | yes |
| 11 rad/s | 2.94 N.m | none reaches | | no |
| 11 rad/s | 4 N.m | 0.67 m | 40 deg | no |
| 11 rad/s | 6 N.m | 0.07 m | 33 deg | yes |
| 11 rad/s | 8 N.m | 0.01 m | 23 deg | yes |

Narrowing run at 7.85 rad/s (the STS3250's no-load speed), same method, seed 1:

| Torque | Best miss | Arrival | Hits board |
|---|---|---|---|
| 4.5 N.m | 0.27 m | 40 deg | no |
| 4.9 N.m | 0.06 m | 29 deg | yes |
| 5.2 N.m | 0.04 m | 26 deg | yes |
| 5.5 N.m | 0.04 m | 39 deg | yes |
| 5.8 N.m | 0.02 m | 33 deg | yes |

The threshold is between 4.5 and 4.9 N.m at 7.85 rad/s. Margin is thin: 4.9 N.m (the STS3250's listed stall torque) only just reaches, from one seed, with flat torque that real servos do not deliver at speed.

Reading:
- Torque decides it. Between 4 and 6 N.m the board goes from out of reach to reachable; speed above 7 rad/s adds almost nothing.
- Requirement for 2.37 m: **at least 4.9 N.m (50 kg.cm) of delivered torque at about 7 to 8 rad/s (67 to 75 rpm); about 6 N.m (61 kg.cm) for margin**. The threshold lies between 4.5 and 4.9 N.m at 7.85 rad/s.
- The 6 N.m hits are rough: one cell's best throw is a 58 deg lob. A finer search and the base-throw map come after a servo is chosen.
- The sim uses a flat torque limit at every speed. Real servo torque falls as speed rises, so a real part needs more than 6 N.m of stall torque to deliver it at 7 rad/s.

## With torque that falls as speed rises (the realistic servo)

A DC servo's torque falls roughly linearly from its stall torque T0 at standstill to zero at its no-load speed w0. The sim now models this (`servo.no_load_speed_rad_s` in `twin.yaml`, 0 keeps the flat torque of the tables above; every arm joint gets the same curve). Same 2.37 m reach search, `JOB=reach` with `REACH_DERATE=1`, seed 1. Peak mechanical power per joint is T0 x w0 / 4.

| No-load speed w0 | Stall torque T0 | Peak power | Best miss | Hits board |
|---|---|---|---|---|
| 7.85 rad/s | 4.9 N.m | 9.6 W | none reaches | no |
| 7.85 rad/s | 6 N.m | 11.8 W | 1.69 m | no |
| 7.85 rad/s | 8 N.m | 15.7 W | 1.05 m | no |
| 7.85 rad/s | 10 N.m | 19.6 W | 0.64 m | no |
| 12 rad/s | 6 N.m | 18 W | 0.84 m | no |
| 12 rad/s | 8 N.m | 24 W | 0.17 m | edge of the scoring radius |
| 12 rad/s | 10 N.m | 30 W | 0.11 m | yes |
| 16 rad/s | 6 N.m | 24 W | 0.46 m | no |
| 16 rad/s | 8 N.m | 32 W | 0.03 m | yes |
| 16 rad/s | 10 N.m | 40 W | 0.01 m | yes |

Reading: both numbers matter. Hitting 2.37 m needs about **12 rad/s (115 rpm) or more with 8 to 10 N.m (82 to 102 kg.cm) of stall torque, or 16 rad/s with 8 N.m: roughly 25 to 30 W of peak power per joint.** The flat-torque result above (4.9 N.m is enough) was too optimistic. Even 10 N.m at 7.85 rad/s does not reach the board.

## Real servo candidates

Figures come from retailer listings, not datasheets; check them before they go in `twin.yaml`.

| Servo | No-load speed | Stall torque | Peak power | Verdict |
|---|---|---|---|---|
| STS3215 7.4 V (SO-101 stock) | 5.4 rad/s (twin uses 4.5) | about 1.9 N.m (twin: 2.94 from the Menagerie model) | about 2.6 W | far too weak |
| STS3215 12 V "C018" | 4.7 rad/s | 2.9 N.m | 3.4 W | too weak |
| ST3215-HS 12 V | 11.1 rad/s | 1.96 N.m | 5.4 W | fast but weak |
| STS3250 12 V "C002" | 7.85 rad/s | 4.9 N.m | 9.6 W | fails even at 10 N.m and this speed; about a third of the power needed |
| Dynamixel XM430-W350 | 4.8 rad/s | 4.8 N.m | 5.8 W | too slow and weak |

Nothing in the hobby smart-servo class listed here comes close. The need is about 25 to 30 W of peak power at 12 to 16 rad/s, which points at brushless actuators (quasi-direct-drive or planetary-geared BLDC modules) on the shoulder and elbow. Not yet researched: which real ones fit.

Corrections: `docs/v1-feasibility.md` once said a 12 V STS3215 reaches about 7 rad/s. It does not; the 12 V part is the high-torque variant. An earlier version of this page also named the HS part and then the STS3250 as candidates; the flat-torque sweeps that suggested them ignored torque loss with speed.

Conversions: rpm x 2 pi / 60 = rad/s; kg.cm x 0.0981 = N.m.

## Brushless actuator shortlist (2.37 m)

Need: stall (peak) torque 8 to 10 N.m and no-load speed 12 to 16 rad/s or more on the shoulder and elbow (see the derated sweep). Figures are from retailer and distributor listings and conflict in places; the official datasheets decide before anything is bought or set in `twin.yaml`. Peak power = peak torque x no-load speed / 4. Treating "peak torque" as the stall torque of the sim's straight-line curve is a guess; real drives hold torque flat up to a base speed, so the line is probably conservative.

| Actuator | Peak torque | No-load speed | Peak power | Weight | Listed price | Fit |
|---|---|---|---|---|---|---|
| CubeMars AK60-6 V3 (KV80) | 9 N.m | 320 rpm = 33.5 rad/s (at 24 V; 640 rpm quoted for 48 V) | about 75 W | 380 g (one distributor says 1.5 kg, probably packaged) | about $400 to $500 | meets the bar with 3x speed margin; smallest and cheapest |
| MyActuator RMD-X6-8 | 10 N.m (another listing: 8) | 310 rpm = 32 rad/s (rated speed; no-load higher) | about 80 W | 0.49 to 0.8 kg (listings conflict) | not found | meets the bar; weight unclear |
| CubeMars AK70-10 KV100 | 24.8 N.m | 240 rpm = 25 rad/s (24 V) | about 155 W | 521 g | about $400 to $500 | well above the bar; more weight and cost than needed |
| CubeMars AK80-9 KV100 | 18 N.m | 533 rpm = 56 rad/s | about 250 W | 485 g | about $470 to $570 | far above the bar |

Not searched: Unitree actuators, Dynamixel's larger X-series, and ODrive-based DIY builds.

Reading:
- The brushless class clears the requirement by a wide margin on speed; the AK60-6 and RMD-X6-8 also reach the 8 to 10 N.m stall torque with little to spare, so torque is the number to watch.
- Costs add up: two big joints is about $800 to $1,000 before a supply, CAN interface and wiring. They run on 24 to 48 V over CAN, not the 6 to 12 V serial bus of the SO-101 servos, so the electronics and the LeRobot interface change.
- Weight: 0.4 to 0.5 kg sits on the arm. The stock SO-101 links total about 0.5 kg moving mass, so the arm would roughly double in weight. The sim has not seen this yet; the 25 to 30 W estimate assumed the stock links, and more mass needs more torque.
- Which joints: shoulder_lift and elbow_flex do the swing. A shoulder actuator mounted at the base mostly adds no moving mass; an elbow actuator rides on the upper arm and does.

Next in the spike: model the extra link mass and re-run the 2.37 m search with an AK60-6 (9 N.m, 33.5 rad/s) on the shoulder and elbow only, and the stock servos elsewhere.

## Power-joint search with added actuator mass (2.37 m)

`twin.yaml` has a `power` section: bigger actuators on shoulder_lift and elbow_flex only (stock servo elsewhere), with the actuator's mass added to the shoulder body and the upper arm. Off by default (`torque_limit_nm: 0`). Same reach search, seed 1, `REACH_POWER_SETS` on the pod job. Sets are torque : no-load speed : shoulder mass : elbow mass.

| Case | Best throw | Miss | Release | Sticks in 54 aero and timing variants |
|---|---|---|---|---|
| AK60-6, no added mass (9 N.m, 33.5 rad/s) | 5.1 m/s, 42 deg, from 1.32 m | 1 mm | 177 deg off its path | 22% |
| AK60-6, 0.38 kg on shoulder and elbow | 5.0 m/s, 43 deg, from 1.31 m | 4 mm | 175 deg off its path | 20% |
| RMD-X6-8-like (10 N.m, 32.5 rad/s, 0.65 kg each) | 5.0 m/s, 29 deg, from 1.88 m | 5 mm | 13 deg off | 24% |
| AK70-10 (24.8 N.m, 25.1 rad/s, 0.52 kg each) | 9.4 m/s, 2 deg, from 1.88 m | 0 mm | 17 deg off | 56%, median miss 3 cm |

Reading:
- Every case finds a throw that hits the centre, so reach is not the limit with this class of actuator, and the added 0.4 to 0.65 kg did not stop it.
- None of the throws is reliable. The search returns the single luckiest throw (a 1 mm miss), spins the dart at 54 to 59 rad/s (earlier 0.5 m throws spun at 6 to 18), and the AK60 throws release the dart tail-first. Across the aero guesses and +/-10 ms of release timing they stick only 20 to 56% of the time. This is the same knife-edge pattern as the V4 tumbling result; a reachable board is not yet a throwable one.
- The AK70's 9.4 m/s release is above the 6 m/s that CLAUDE.md treats as a likely artifact; do not trust it.
- The earlier flat-torque and derated sweeps used the same objective and were not checked for robustness either. Their "hits" show reach, not reliable throws.

Next: make the search objective robust (average the cost over release-time jitter and aero variants, and penalise tail-first or very fast spin releases) and re-run these four cases. Until then no actuator is confirmed.

## Robust search at 2.37 m (DART-34)

`darts throw --scripted --robust` averages the search cost over 6 of the 54 variants (nominal, release 10 ms early and late, two aero corners) and penalises tail-first releases, spin above 25 rad/s and release speed above 6 m/s. Same four power cases, seed 1, 8 vCPU CPU pod; the 54-variant `darts robust` check ran on each result. 2026-11-08.

| Case | Release | Miss (nominal) | Spin | Sticks in 54 | Earlier (not robust) |
|---|---|---|---|---|---|
| AK60-6, no added mass | 5.08 m/s, 30 deg | 4 cm | 24 rad/s | 57% | 22% |
| AK60-6, 0.38 kg each | 5.35 m/s, 25 deg | 8 cm | 33 rad/s | 44% | 20% |
| RMD-X6-8-like | 5.52 m/s, 23 deg | 9 cm | 33 rad/s | 48% | 24% |
| AK70-10 | 5.91 m/s, 23 deg | 17 cm | 17 rad/s | 56% | 56% (9.4 m/s) |

Reading:
- The objective fixes what it targeted: no tail-first releases, all releases under 6 m/s, and the AK60 stick rates roughly doubled. The AK70 now releases at a believable 5.9 m/s instead of 9.4 with the same stick rate.
- No case reaches the 80% bar. Averaging 6 variants costs the nominal accuracy (4 to 17 cm misses, against 1 to 5 mm before) without making the throw reliable.
- Spin is still 17 to 33 rad/s with mass added. The 0.4 to 0.65 kg of actuator mass hurts: both with-mass AK60 and RMD cases are worse than the bare AK60.
- Not checked: more search budget, all 54 variants in the cost, a lower spin cap, or the cap on arrival angle. A first run with a cost cap of 3 m per variant collapsed to 0.1 to 0.4 m/s releases (every short throw cost the same); the cap is now 13.

Second attempt (`--robust wide`: 18 variants, every aero corner with early, on-time and late release; spin cap 15 rad/s; 40 generations of 15; bare AK60 and AK70 only):

| Case | Release | Miss (nominal) | Spin | Sticks in 54 |
|---|---|---|---|---|
| AK60-6, no added mass | 5.07 m/s, 28 deg | 2 cm | 24 rad/s | 46% |
| AK70-10 | 5.99 m/s, 23 deg | 12 cm | 15.5 rad/s | 54% |

Tripling the variants in the cost did not help (57% and 56% before), and the AK60 still spins at 24 rad/s despite the cap. The knife-edge is not something a better average fixes with this search: the swing itself puts a fast spin and a sensitive release on the dart. Next ideas, none tried: a different grip or release (the dart is held across the fingers, `GRIP_*` in `sim.py`), a wrist that actively cancels spin, or accepting a looser stick criterion once real dart data exists (ADR-0005 numbers are guesses).

2.37 m stays a design target.

## Distance ladder (DART-35, 2026-11-10)

`darts ladder`: the robust search (`--robust`, 6 variants, 60 generations of 20, seed 1) with the AK60-6 power set (9 N.m, 33.5 rad/s, 0.38 kg on shoulder and elbow) at each board distance, then the 54-variant check on each result. The search caps release at a lean (0.4 m ahead of the base axis, 0.2 m as a sensitivity run at 2.37 m). Run on the laptop: 3 processes at low priority, about 2 hours. Bands flag a release outside the human numbers above.

| Distance | Sticks in 54 | Miss | Release speed | Release angle | Release x | Spin | Arrival | Outside bands |
|---|---|---|---|---|---|---|---|---|
| 1.0 m | 0% | 19 cm | 2.96 m/s | 15 deg | -0.03 m | 4 rad/s | 61 deg | speed |
| 1.4 m | 35% | 5 cm | 3.95 m/s | 52 deg | -0.23 m | 16 rad/s | 32 deg | speed, angle |
| 1.8 m | 56% | 4 cm | 4.83 m/s | 24 deg | -0.10 m | 22 rad/s | 3 deg | none |
| 2.1 m | 48% | 6 cm | 4.91 m/s | 27 deg | -0.11 m | 16 rad/s | 16 deg | angle |
| 2.37 m | 48% | 7 cm | 5.41 m/s | 23 deg | -0.07 m | 32 rad/s | 29 deg | none |
| 2.37 m, lean 0.2 | 48% | 7 cm | 5.40 m/s | 23 deg | -0.08 m | 32 rad/s | 28 deg | none |

No rung reaches 80%, so there is no working distance to move to: the twin stays at 0.5 m.

Reading:
- **The result is not monotone in distance, so the search is the suspect, not the physics.** 1.0 m should be easier than 2.37 m and gets 0%: the search settled on a slow 3 m/s lob that arrives 61 degrees off the board normal. One seed, one budget. Treat the table as "this search at this budget found nothing above 56%", not as the reach limit.
- **The lean cap never bound.** Every best throw releases behind the base axis (x from -0.03 to -0.23 m), not ahead of it; the 0.2 m run gave the same throw as 0.4 m. Humans release about 0.7 m in front of the line (derived above). The search's arm swing releases the dart near or behind the shoulder, which is the opposite of a human's reach forward. That looks like the next thing to look at: the start and end poses the search can reach, and the 0.45 s grip window, may keep the release back near the body.
- **Where the releases are human-like.** At 1.8 m and 2.37 m the speed (4.8 to 5.4 m/s) and angle (23 to 24 degrees) fall inside the bands, though the angle is steeper than a human's 16 degrees and the spin is 22 to 32 rad/s.
- **Stick rate is stuck at 35 to 56%, as in DART-34.** More distance did not make it worse, which fits "the knife-edge is structural" more than "2.37 m is out of reach".

Next steps this pointed to (DART-37): a longer or wider search at 1.0 m (done in DART-48: a lob sticks 93 to 94%), releasing further forward (DART-48 to 50), and the wrist_flex power variant and a spin-cancelling wrist (not done, DART-41).

## Why the best throws stick about half the time (DART-37, 2026-11-10)

Throwaway experiments on the ladder's best rung (1.8 m, AK60-6 power set, robust search, seed 1, one run each; the script was not kept). Each changed one thing from the ladder search and ran the 54-variant check.

| Experiment | Sticks | Release x | Spin | Release angle |
|---|---|---|---|---|
| Ladder baseline (1.8 m) | 56% | -0.10 m | 22 rad/s | 24 deg |
| Release required at least 0.25 m ahead of the base axis (penalty 1 m per m short) | 57% | -0.09 m | 22 rad/s | 22 deg |
| wrist_flex on a fast actuator (3 N.m, 30 rad/s) | 52% | -0.13 m | 16 rad/s | 28 deg |
| Both of the above | 57% | -0.09 m | 22 rad/s | 23 deg |
| Spin cap 8 rad/s, penalty 0.05 m per rad/s (was 15 and 0.01) | 35% | -0.14 m | 14 rad/s | 34 deg |
| Hard spin penalty and fast wrist | 15% | -0.17 m | 14 rad/s | 40 deg |
| Hard spin penalty and fast wrist, 2.37 m | 7% | -0.09 m | 16 rad/s | 26 deg |

Other checks:
- **A throw exists at 1.0 m, but only a knife-edge one.** The plain (non-robust) search with three seeds hits the centre to 0 to 1 cm, releasing 171 to 177 degrees off the direction of travel (tail-first) and spinning 55 to 69 rad/s. The ladder's 0% at 1.0 m is the robust cost correctly rejecting those, not a broken search.
- **Forward release is reachable but not chosen.** The dart can be 0.48 m ahead of the base axis (28% of random poses are past 0.3 m), yet requiring 0.25 m left the throw unchanged: the search pays the penalty rather than throw forward.
- **Every failure is the same kind, and the fin guess drives it.** For the 1.8 m and 2.37 m ladder throws, all 24 and 28 failing variants arrive slanted past the 0.9 rad stick limit; none are too slow or miss the plane. By fin torque multiplier the stick counts are 15/18, 12/18, 3/18 (0.5x, 1x, 2x) at 1.8 m and 14/18, 12/18, 0/18 at 2.37 m. Release-time jitter (plus or minus 10 ms) matters little (9 to 11 of 18 at each value).

Reading:
- A dart that tumbles at 14 to 30 rad/s arrives at an angle set by the phase of its fin-driven oscillation, so a stronger fin shifts that phase and the throw tuned to the nominal fin fails. Stick rate follows the fin coefficient, which is a guess (ADR-0005).
- The search cannot trade spin away: below about 14 rad/s it loses accuracy and sticks less. A fast wrist cut the spin from 22 to 16 rad/s without raising sticks.
- So the ceiling of about 55% is set by the stick model plus the aero guesses at least as much as by the throw. A human-thrown dart filmed in flight would pin the fin and damping numbers and show how a real dart settles; that needs no hardware beyond a dart and a phone camera.

Rerun (DART-42): `darts stickexp --distance 1.8 --variants baseline forward spin_cap --seeds 1 2 3` runs these searches (variants `baseline`, `forward` for the 0.25 m forward floor, `spin_cap` for the 8 rad/s cap) and prints JSON with stick rate, release x, spin, release angle and arrival angle per variant and seed. The fast-wrist rows are not available: `power` covers only shoulder and elbow.

Seed spread (DART-43): `darts stickexp --distance 1.8 --variants baseline spin_cap --seeds 1 2 3 4 5`, same budget (60 generations of 20), sticks out of the 54 variants:

| Variant | Seed 1 | 2 | 3 | 4 | 5 | Mean |
|---|---|---|---|---|---|---|
| baseline | 30 (56%) | 35 (65%) | 34 (63%) | 36 (67%) | 14 (26%) | 55% |
| spin_cap (8 rad/s) | 19 (35%) | 19 (35%) | 12 (22%) | 9 (17%) | 8 (15%) | 25% |

Four of five baseline seeds land at 56 to 67% with the same release (x -0.10 m, 22 rad/s, 23 to 24 degrees); seed 5 found a different, worse throw (16 rad/s, 35 degrees, 26%). So seed spread is about 11 points among like throws and 40 points when a search settles elsewhere: the DART-37 rows within 4 points of each other are noise, and a single seed can mislead either way. The spin cap lowers the stick rate on every seed (15 to 35% against 26 to 67%), so that result stands. Compare variants on at least 3 seeds.

Arrival angle against fin torque (DART-44): `darts finscan <stickexp json>` throws the 1.8 m baseline (seed 1) at 40 fin multipliers from 0.25x to 3x, damping and drag nominal, release on time. Curve: [docs/baselines/finscan-1.8m.svg](baselines/finscan-1.8m.svg), data: [finscan-1.8m.csv](baselines/finscan-1.8m.csv).

- The angle is a single V, not an oscillation: it falls from 32 degrees at 0.25x to 3.7 degrees at 0.95x (the nominal fin, where the search tuned it), then climbs to 24 degrees at 1.4x and 46 degrees at 1.7x.
- The throw sticks from 0.25x up to about 1.7x (limit 0.9 rad, 52 degrees) and fails from 2x (79 degrees and beyond). So the failures at 2x fin in DART-37 are this edge, and the 0.5x passes are the gentle side of the V.
- The other failing variants therefore come from damping, drag and release jitter combined with a fin above nominal, not from the fin alone. A throw tuned to arrive square at the nominal fin has no margin on the high side: 0.95x to 1.7x costs the whole 50 degrees.
- One slice (damping and drag nominal) of one throw: the phase picture in DART-37's reading is not seen over this range.

Stick rate against the stick angle limit (DART-45): `darts finscan <stickexp json> --limits 0.5 0.6 ...` reruns the 54-variant check on the seed 1 baseline throw with `board.stick_max_angle_rad` changed. The throw is not searched again, so this is how the same throw scores, not what a search would find at each limit.

| Limit (rad) | 0.5 | 0.6 | 0.7 | 0.8 | 0.9 (twin) | 1.0 | 1.1 | 1.2 | 1.4 |
|---|---|---|---|---|---|---|---|---|---|
| Sticks of 54 | 31% | 43% | 44% | 48% | 56% | 72% | 78% | 78% | 85% |

The curve is steep at the guess: 0.9 to 1.0 rad is 16 points, more than the seed noise of about 11 above. Opening the limit to 1.4 rad (80 degrees) still leaves 15% bouncing, so the stick criterion alone does not explain the failures; but a real cork's limit would move the 80% bar's verdict, so the limit needs a measurement along with the fin numbers (DART-40).

Stick rate against release-time jitter (DART-47): `darts finscan <json> --jitters-ms 0 5 10 20 30` reruns the 54-variant check with the jaw opening that much early or late (jitter values of minus, zero and plus the size, in place of the usual plus or minus 10 ms). Same throws rescored.

| Jitter (ms, early or late) | 0 | 5 | 10 | 20 | 30 |
|---|---|---|---|---|---|
| 0.5 m throw (`docs/baselines/best_throw.json`, stock servo) | 100% | 100% | 100% | 100% | 100% |
| 1.8 m throw (AK60-6, seed 1 baseline) | 61% | 61% | 56% | 37% | 20% |

The 0.5 m throw ignores 30 ms of timing error; the 1.8 m throw loses a third of its sticks by 20 ms. The 1.8 m throw is also fast (the dart moves several centimetres in 10 ms), so a real servo and jaw with 10 to 20 ms of spread would sit on the steep part of this curve. DART-30's fitter measures the real spread once there is hardware.

Arrival-angle margin in the search cost (DART-46): the search cost already had an arrival term (0.3 m per rad past 0.7 rad), so the card's premise of a pure stick count was not right. Variant `arrival_margin` adds a stronger slope (1 m per rad) past 0.3 rad in every aero variant, to keep the arrival well inside the 0.9 rad limit. `darts stickexp --distance 1.8 --variants arrival_margin --seeds 1 2 3`:

| Seed | 1 | 2 | 3 | Mean |
|---|---|---|---|---|
| baseline | 56% | 65% | 63% | 61% |
| arrival_margin | 39% | 70% | 72% | 60% |

No gain: the mean is the same and seed 1 got worse, inside the seed noise measured above. The search already finds throws arriving at 3 to 7 degrees at the nominal aero; what fails is the fin 1x to 2x side of the V in the fin scan, which a penalty on the nominal-ish variants does not move. Dropped as a search change; the variant stays in `darts stickexp` so the row can be rerun.

A robust throw at 1.0 m (DART-48): the ladder's 0% at 1.0 m was not the end. `darts stickexp --distance 1.0 --variants forward --seeds 1 2 3 --maxiter 120` (forward floor 0.25 m, twice the search budget, AK60-6 power set):

| Seed | Sticks of 54 | Release x | Release angle | Release speed | Arrival speed | Spin |
|---|---|---|---|---|---|---|
| 1 | 94% | 0.40 m | 48 deg | 4.0 m/s | 2.7 m/s | 13 rad/s |
| 2 | 0% | 0.09 m | -1 deg | 3.5 m/s | 3.4 m/s | 11 rad/s |
| 3 | 93% | 0.37 m | 45 deg | 3.9 m/s | 2.8 m/s | 13 rad/s |

- Two of three seeds find a throw that clears the 80% bar. It is a lob: released 0.37 to 0.40 m ahead of the base (at the lean limit), 45 to 48 degrees above horizontal, slow (4 m/s) and spinning 13 rad/s, arriving 12 to 23 degrees off square. Seed 2 settled on a flat throw that arrives at 72 degrees and sticks none, as seed 5 did at 1.8 m.
- It is not a fast-release artifact (CLAUDE.md): the speed is under 6 m/s, the dart does not touch the arm, the solver does not diverge on the nominal throw, and a 1.5 cm miss repeats. The search log did print solver instability warnings, from candidate throws that it then scored as crashes.
- It is outside the human bands: the angle is far above 10 to 25 degrees, and the 2.7 m/s arrival is only 0.7 m/s over the guessed stick floor. A real thrower lobs differently.
- So with a forward release the AK60-6 set has a robust throw at 1.0 m. Whether it holds against jitter and the stick limits is DART-49; whether a lob works at 1.4 and 1.8 m is DART-50.

Stressing the 1.0 m lobs (DART-49), seeds 1 and 3, same throws rescored by `darts finscan --jitters-ms` and `--limits`, plus the stick speed floor changed in `board.stick_min_speed_m_s`:

| Change | Seed 1 | Seed 3 |
|---|---|---|
| Jitter 0 / 10 / 20 / 30 ms | 100 / 94 / 33 / 33% | 100 / 93 / 33 / 33% |
| Stick angle limit 0.5 / 0.7 / 0.9 / 1.1 / 1.4 rad | 74 / 81 / 94 / 100 / 100% | 67 / 81 / 93 / 100 / 100% |
| Stick speed floor 1.5 / 2.0 / 2.5 / 2.8 / 3.2 m/s | 94 / 94 / 67 / 33 / 33% | 93 / 93 / 67 / 33 / 0% |

- **Timing.** Fine up to 10 ms early or late, then only the on-time third sticks at 20 ms: the cliff is between 10 and 20 ms. That is the same range as the 1.8 m throw, and far worse than the 0.5 m throw (100% at 30 ms).
- **Stick speed decides it.** The lobs arrive at 2.7 to 2.8 m/s, so a floor of 2.5 m/s drops them to 67% and 2.8 m/s to a third. The angle limit matters less (above 0.9 rad all sticks; at 0.5 rad it falls to two thirds). `stick_min_speed_m_s` is a guess (ADR-0005), so the 1.0 m throw rests on a number nobody has measured.
- The 1.0 m result is therefore a real finding, not a design: it needs a measured cork stick speed (DART-40's flight data plus a board test) before the board moves.

How far the lob reaches (DART-50): `darts stickexp --variants forward --seeds 1 2 3 --maxiter 120` at 1.4 and 1.8 m, same settings as the 1.0 m run:

| Distance | Seed 1 | Seed 2 | Seed 3 | Release of the best seeds |
|---|---|---|---|---|
| 1.0 m | 94% | 0% | 93% | 0.4 m ahead, 45 to 48 deg |
| 1.4 m | 59% | 46% | 67% | seeds 1 and 3: 0.35 m ahead, 40 to 43 deg |
| 1.8 m | 57% | 57% | 59% | all seeds: 0.09 m behind, 23 deg (the flat throw) |

- The lob stops working past 1.0 m. At 1.4 m two seeds still choose it but stick only 59 and 67%, under the 80% bar, and at 1.8 m every seed gives the flat throw of the baseline (57 to 59%, as without the forward floor), paying the floor's penalty rather than lobbing.
- So the 1.0 m lob is a short-range answer, and with it the usable range of the AK60-6 set on a robust throw is about 1.0 m under these guesses, not 1.8 m. The gap to 2.37 m is larger than the ladder suggested, and it depends on the guessed stick speed (see above).

Not tried: a cradle pad grip (a model change to `GRIP_*` and the release dynamics), a spin-cancelling wrist trajectory beyond the linear sweep, and a looser stick criterion. Not conclusive: single seed, one budget; the 3 to 4 point differences between rows are noise.

2.37 m and the move off 0.5 m stay blocked on real flight data or a different release mechanism.

## Decision (2026-11-07)

- `twin.yaml` stays at the working setup: board 0.5 m, stock servos, `power` off. It is the only setup with a robust throw (sticks 100% across the aero guesses, base-throw map in `docs/baselines/basemap.json`).
- The planned 2.37 m actuator is the CubeMars AK60-6 (9 N.m, 33.5 rad/s) on shoulder_lift and elbow_flex, stock servos elsewhere. It is a design target only: no 2.37 m throw has been shown reliable (20 to 56% sticks across variants), and the listing figures are unchecked against datasheets.
- Switching `twin.yaml` to 2.37 m waits for a robust search (average the cost over release jitter and aero variants, penalise tail-first and very fast spin releases) that finds a throw sticking in at least 80% of variants. Tracked as a Pandan card.

## Human reference numbers (DART-36, read 2026-11-09)

Measured values come from [Huang et al. 2024, JHSE 19(3)](https://www.jhse.es/index.php/jhse/article/view/joint-kinematics-analysis-accuracy-dart-throwing): 16 players (8 advanced, 8 intermediate) at the regulation 2.37 m and 1.73 m bull, motion capture, three throws at each of three target heights. The table is its Tables 2 and 5, advanced group, centre target, mean (SD).

| Quantity | Human value | Source |
|---|---|---|
| Dart release speed | 5.90 (0.29) m/s resultant; intermediates 6.02 (0.41) | Huang Table 2 |
| Release speed, Smeets 2002 darts data | 5.8 to 6.7 m/s, released 4 to 25 ms before the hand peaks, hand moving on a circle of 0.5 to 0.7 m radius | quoted in [Venkadesan and Mahadevan 2017](https://pmc.ncbi.nlm.nih.gov/articles/PMC5414278/), section 5.1 |
| Release velocity components | forward 5.68, up 1.59 m/s | Huang Table 2 |
| Release angle (dart, above horizontal) | 15.6 deg (derived: higher target 19.6, lower 13.0) | from Huang Table 2 |
| Release height | 1.70 m for players 1.77 m tall (board centre 1.73) | Huang Table 2 |
| Elbow extension speed at release | 485 deg/s = 8.5 rad/s | Huang Table 5 |
| Shoulder elevation speed | 216 deg/s = 3.8 rad/s | Huang Table 5 |
| Wrist palmar flexion speed | 1503 deg/s = 26 rad/s | Huang Table 5 |
| Elbow flexion angle at release | 70 deg | Huang Table 5 |
| Model optimum (theory, not measured) | 5.1 to 5.5 m/s, released 17 to 37 deg before the arm is vertical | Venkadesan and Mahadevan, section 5.1 |

What this changes:
- **The earlier 5.3 and 5.5 m/s figures were model optima, not measurements**; the measured speed is about 5.9 m/s (up to 6.7). The target speed of 4.8 to 5.4 m/s in the ballistic table is a little below a human's.
- **"17 to 37 degrees" is an arm angle, not the dart's release angle.** The dart leaves about 13 to 20 degrees above horizontal and arrives about 14 degrees below it (my ballistic integration of the measured release, with the twin's drag). The robust 2.37 m searches released at 23 to 30 degrees and arrived at 26 to 40 degrees: steeper lobs than a human's flat throw.
- **Lean (derived, not measured).** Integrating the mean release velocity from 1.70 m height until the dart is back at 1.73 m gives about 1.7 m of flight for a centre throw (2.2 m for the higher target, 1.1 m for the lower), so the mean release sits about 0.7 m in front of the throw line. The 0.4 m lean in ADR-0009 is inside that, and conservative; the paper does not report hand position against the line.
- **Humans throw with the wrist.** The wrist turns at 26 rad/s at release, the elbow at 8.5, the shoulder at 3.8. The twin's wrist_flex is a stock servo at 4.5 rad/s and only shoulder_lift and elbow_flex get the power set, so the sim cannot throw the way a human does. The earlier estimate of 9 to 12 rad/s of joint speed overstated what a human shoulder and elbow do; a fast wrist snap supplies the rest. This is the first thing to try if the ladder stalls (DART-37), and a candidate ladder variant: `power` on wrist_flex too.
- **Release timing.** Human timing variability is about 2 to 7 ms ([Springer 2017 review](https://link.springer.com/article/10.3758/s13428-017-0952-0), second-hand figure for Smeets), and the `darts robust` variants jitter release by plus or minus 10 ms. The 80% bar is stricter than a human's timing; a robot's jitter comes from servo and jaw delay, which DART-30's fitter measures once there is hardware.
- **Mass and power.** The arm's moving links weigh about 0.5 kg (twin model). Moving them at 2.5 m/s average is about 1.6 J in about 0.15 s: roughly 10 W average and 25 to 30 W at the peak. The dart itself (10 g at 5.9 m/s) carries 0.17 J.

Bands for the ladder (ADR-0009), from the measurements above: release speed 4.5 to 7 m/s, release angle 10 to 25 degrees (flag, not reject, above), hand no further than the lean past the base. Not sourced: arm length (about 0.6 to 0.7 m is general anatomy; Smeets' hand circle is 0.5 to 0.7 m, which agrees) and any limit on lean.

Other papers read and not useful for speeds: [Nasu et al. 2014](https://pmc.ncbi.nlm.nih.gov/articles/PMC3922883/) (16 players at 2.44 m, speeds not reported); [PLOS ONE 2019, pone.0223837](https://pmc.ncbi.nlm.nih.gov/articles/PMC6797117/) (8 players at 2.37 m, speeds shown only in a figure).

## Open items

- No source reports the hand position against the throw line; the lean is derived (see above).
- Run the distance ladder (DART-35) before treating 2.37 m as reachable.
- Check the shortlist against official datasheets (the listings conflict) and fit the real torque-speed curve instead of the straight line.
- Mass and inertia of the bigger actuators (the sim still uses the stock SO-101 links), joint backlash, and which joints really need the big actuator (probably shoulder and elbow; the wrist and gripper may stay small).
- Repeat the 12 rad/s, 8 N.m edge with more seeds; one seed decides it.
- Drag, grip creep (the dart slips out after 0.45 s) and the arrival margin are guesses.
- Decide the arm: SO-101 with bigger actuators on two joints, or a different arm.

Reproduce the table:

```python
import math

g, dx, dz = 9.81, 2.27, -0.17
for deg in (10, 20, 30, 45):
    a = math.radians(deg)
    v = math.sqrt(g * dx**2 / (2 * math.cos(a) ** 2 * (dx * math.tan(a) - dz)))
    t = dx / (v * math.cos(a))
    print(
        deg,
        round(v, 2),
        round(t, 2),
        round(math.degrees(math.atan2(g * t - v * math.sin(a), v * math.cos(a)))),
    )
```

## 2.37 m on three seeds (DART-34 closing check)

`darts stickexp --distance 2.37 --variants baseline forward --seeds 1 2 3 --power 9:33.5:0.38:0.38 --workers 8` (AK60-6 with 0.38 kg on shoulder and elbow, the robust 6-variant search, 54-variant check on each result; local CPU, about an hour):

| Variant | Seed | Sticks in 54 | Release x | Spin | Release angle | Arrival |
|---|---|---|---|---|---|---|
| baseline | 1 | 48% | -0.07 m | 32 rad/s | 23 deg | 29 deg |
| baseline | 2 | 48% | -0.07 m | 32 rad/s | 23 deg | 29 deg |
| baseline | 3 | 37% | -0.12 m | 27 rad/s | 30 deg | 8 deg |
| forward floor (0.25 m) | 1, 2, 3 | 50%, 50%, 50% | -0.07 m | 32 rad/s | 23 deg | 29-30 deg |

No seed reaches the 80% bar: the best is 50%. The forward floor did not move the release ahead of the base (x stays at -0.07 m), so the lob that works at 1.0 m (slow, 45 deg, 0.4 m forward) is not what the search finds here. Seeds 1 and 2 of the baseline land on the same throw. Together with the table at the top of the DART-34 section (44-57% over four power cases, 46-54% with 18 variants), the finding is that **no 80% throw at 2.37 m exists for this search, grip and joint set**, and the fast spin (27-32 rad/s) comes with the swing itself. What would change it is the untried list above: a different grip or release (DART-41) or real stick thresholds (DART-40), not more search budget.

## Wrist brake: a spin-cancelling wrist (DART-41)

`ThrowParams` gained an optional wrist brake: from `wrist_brake_t_s` the wrist heads for `wrist_brake_q` instead of `q_end`. `darts finscan row.json --brake-leads-ms ... --brake-dq ...` scans the brake time (before release) and angle (relative to the end wrist angle) and reports the 54-variant stick rate for each, on a saved `darts stickexp` throw. Brake angles above the end angle change nothing, because the wrist is still slewing toward the end angle at release.

- **1.8 m** (seed 1 baseline throw, 56% in 54 variants, spin 22.2 rad/s): 54 cells, brake 10-120 ms before release, -1.2 to -0.2 rad. The best is -0.3 rad at any lead: **59%**, spin 21.8 rad/s, arrival 5.8 deg. Larger reversals cut the spin (to 13 rad/s) only by throwing the dart off the board: 4-37% stick with 40-107 deg arrival.
- **2.37 m** (seed 1 baseline throw, 48%, spin 32 rad/s): 60 cells, the same grid. **No cell beats the original 48%**; the lowest spin (23 rad/s) belongs to a collapsed throw.

So 3 points at 1.8 m (one throw, inside the 5-seed spread of the search) and nothing at 2.37 m: the wrist brake is **dropped**. Spin comes from the whole swing, not a wrist the last 100 ms can reverse. The cradle pad grip half of DART-41 was not modelled: it changes the release dynamics (`GRIP_*`, `jaw` contact) with no measurement of a real pad to calibrate it against, so it waits for DART-40.

## Buildable darts and boards (DART-58, 2026-12-25)

Goal from Jian: a real SO-101 throwing a paper or bought dart at a DIY board, with no 3D printer and under 20 EUR. `twin.yaml` now has an `options` section: named darts (`paper_velcro`, `soft_tip`, `foam_tip`) and boards (`loop_fabric`, `foam`, `cork`, `bristle`). Pick one on any command with `--dart NAME` and `--board-option NAME`; without them nothing changes. An option overrides whole keys of the dart, aero or board section. Each carries a sourcing note. All numbers are guesses (ADR-0005) until a real dart is tossed at a real board (DART-65). Next: the Velcro stick rule (DART-59), then the sweep over distance 0.5 to 2 m (DART-60).

### Velcro stick rule (DART-59)

No new rule was needed. A dart sticks when its tip speed along the board normal is at least `stick_min_speed_m_s` and the angle between its tip direction and the normal is at most `stick_max_angle_rad`. The angle runs from the tip axis, so a tail-first hit (over 90 deg) fails. The `loop_fabric` board is that rule with a low speed floor (0.5 m/s) and a tight angle (0.6 rad, a hook tip needs a nearly flat hit). A 1.5 m/s hit from 0.9 m sticks on loop fabric and bounces off cork (tests in `test_sim.py`). Both numbers are guesses until DART-65.
