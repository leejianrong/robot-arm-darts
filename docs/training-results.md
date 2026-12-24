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
