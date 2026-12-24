# Trained policy results

All runs are local CPU (16 cores, 31 GB), 0.5 m board, stock servos, `twin.yaml` as committed. Run directories are under `runs/` and are not committed.

## PPO correction on the hand throw (DART-14, DART-15)

`darts train --steps 200000 --n-envs 8 --eval-every 10000 --max-seconds 5000 --out runs/dart14` took 1175 s and did not abort. A 2048-step smoke run (`--n-envs 4`) takes about 60 s and is the check to do before a long run.

Held-out seeds 10000-10099 (100 throws), nominal aero:

| | on board | stuck | median tip error | p90 tip error |
|---|---|---|---|---|
| hand throw | 100% | 100% | 7.6 cm | 17.2 cm |
| trained | 100% | 100% | 1.5 cm | 8.5 cm |

At the two extreme aero corners (fin, damping, drag) = (0.5, 0.3, 0.5) and (2, 3, 1.5): 30 throws each, 100% stuck, median 1.3-1.4 cm. The Q13 target (90% on board, median at most 3 cm) is met.

The gain is accuracy, not sticking: the hand throw already sticks everywhere at 0.5 m, and the stick thresholds are still guesses (ADR-0005).

## Artifact check

The policy releases downward (mean -13.5 degrees, worst -38 degrees), which `CLAUDE.md` treats as suspect, so it was checked on 24 held-out throws against the hand throw:

| | release speed (max) | release angle (mean) | collided / diverged / slipped | robust stuck (mean, min of 54 variants) |
|---|---|---|---|---|
| hand throw | 2.5 m/s | +10.6 degrees | 0 / 0 / 0 | 96%, 78% |
| trained | 3.0 m/s | -13.5 degrees | 0 / 0 / 0 | 100%, 100% |

The downward angle is physical here. The dart leaves at 1.80-1.90 m, above the board centre (about 1.73 m), and the flight matches ballistics from the release state to within a few cm at the board plane (drag accounts for the rest). The hand throw is one fixed throw for every target; the policy aims low targets by releasing lower and flatter. The release speed stays under the 6 m/s artifact threshold.

## Replay

`MUJOCO_GL=osmesa uv run darts replay --policy runs/dart14/policy.zip --seed 10000 --out clip.mp4` renders one throw with a trained policy.

## Randomised training (DART-18, V4 against V5)

V5 is the same run as V4 with `--randomise`, which redraws servo gain and torque, dart mass, pad friction and the aero guesses every episode (`darts train --randomise`). It runs at about 35 steps/s against 170 for V4, because the twin is rebuilt each episode, so it hit the 5000 s time budget at 174,488 of 200,000 steps (`ABORT time budget`). One seed each. Held-out seeds 10000-10099:

| | nominal twin: on board, median, p90 | randomised twin: on board, median, p90 |
|---|---|---|
| hand throw | 100%, 7.6 cm, 17.2 cm | 87%, 8.0 cm, n/a |
| V4 (nominal training, 200k steps) | 100%, 1.5 cm, 8.5 cm | 99%, 2.3 cm, 8.6 cm |
| V5 (randomised training, 174k steps) | 100%, 2.5 cm, 8.6 cm | 100%, 2.6 cm, 8.4 cm |

V5 at the two aero corners: 100% stuck, median 2.0-2.1 cm.

Against the card's criteria: under randomisation V5 is far inside "80% on board, median at most 5 cm" (100%, 2.6 cm). The nominal criterion, "no more than 1 cm worse than V4", is missed by a hair: 1.04 cm. V4 also holds up well under randomisation (99%, 2.3 cm), so randomised training buys about 0.3 cm and one more throw on board, and costs about 1 cm on the nominal twin. This is one seed and a shortened V5 run, and the 3-seed spread (DART-55) says how much of the 1.04 cm is noise.
