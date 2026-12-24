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

Against the card's criteria: under randomisation V5 is far inside "80% on board, median at most 5 cm" (100%, 2.6 cm). The nominal criterion, "no more than 1 cm worse than V4", is missed by a hair: 1.05 cm. V4 also holds up well under randomisation (99%, 2.3 cm), so randomised training buys about 0.3 cm and one more throw on board, and costs about 1 cm on the nominal twin. This is one seed and a shortened V5 run, and the 3-seed spread (DART-55) says how much of the 1.05 cm is noise.

The full 200,000-step V5 rerun (`runs/dart18b`, 6229 s, no abort) gave a nominal median of 3.0 cm and a randomised median of 2.4 cm (100% on board in both, p90 8.8 and 8.4 cm; aero corners 100% stuck, 2.1 cm). So the nominal gap to V4 is 1.4 cm, not smaller: the two V5 runs differ by 0.5 cm on the same seed set, which is the run-to-run noise to beat, and the "within 1 cm of V4 on the nominal twin" criterion is missed in both. Randomised training did not buy robustness here, because V4 already holds up under randomisation (99%, 2.3 cm).

## Training on the estimator's error (DART-25)

`darts train --obs-noise docs/baselines/estimator_error.json` adds the camera's measured error (about 4-5 mm per axis, 0.7 degrees of board tilt) to what the policy sees in training. 200,000 steps, 8 envs, 864 s, no abort. Held-out seeds 10000-10099, estimator error in the loop:

| | on board, median, p90 |
|---|---|
| hand throw | 100%, 7.7 cm, 17.2 cm |
| V4 (perfect-state training) | 100%, 1.6 cm, 8.5 cm |
| trained on the estimator error | 100%, 1.7 cm, 8.6 cm |

The median is well inside the 4 cm criterion, but training on the noise does not beat V4: 1.7 against 1.6 cm is a tie. That is expected, because the camera error (5 mm) is small next to the policy's own 1.5 cm error, so there is little noise to learn around. What this does not show is the chain from rendered frames: the noise here is the measured error model, not `state_from_frame` on real renders.

## Spread over training seeds (DART-55)

The DART-14 setup (nominal twin, 200,000 steps, 8 envs) with `--seed` 0 to 3, held-out seeds 10000-10099:

| seed | on board | stuck | median | p90 | stuck at both aero corners |
|---|---|---|---|---|---|
| 0 | 100% | 100% | 1.45 cm | 8.5 cm | 100%, 100% |
| 1 | 100% | 100% | 1.45 cm | 8.8 cm | 100%, 100% |
| 2 | 100% | 100% | 1.50 cm | 8.4 cm | 100%, 100% |
| 3 | 100% | 100% | 1.43 cm | 8.8 cm | 100%, 100% |

The nominal result is stable: the median moves by 0.07 cm across seeds, far less than the search results did. That corrects the DART-18 note above: the 1.05 to 1.4 cm gap between V5 and V4 is not training-seed noise (the two V5 runs differ by 0.5 cm, but V4 does not move at all), so randomised training really costs accuracy on the nominal twin at this setting.

## Camera to throw, end to end (DART-25)

`darts estimate --policies runs/dart14/policy.zip runs/dart25/policy.zip hand --n 100 --seed 10000 --shift S` renders the mast camera's frame of the board, degrades it (lighting, blur, noise), reads the state with `state_from_frame`, throws each policy on the true board and scores the dart against the target on that board. The same frames go to every policy. `--shift` scales how far the board is moved from its nominal pose (0 to +10 cm in distance, ±10 cm in height at 1; the detector test range). Detector failures: 0 of 100 in both runs.

| | shift 0 (board in place): stuck, median, p90 | shift 1 (board moved): stuck, median of the stuck |
|---|---|---|
| hand throw | 100%, 7.7 cm, 18.1 cm | 70%, 12.4 cm |
| V4 (perfect-state training) | 100%, 1.9 cm, 8.6 cm | 69%, 5.3 cm |
| trained on the camera error | 100%, 2.0 cm, 8.7 cm | 69%, 5.4 cm |

- **The chain works with the board in place**: real rendered frames give a 1.9-2.0 cm median over 100 throws, inside the 4 cm criterion, but the noise-trained policy ties V4 again (it is 0.1 cm worse).
- **Moving the board is the real problem, not the camera.** A board moved by up to 5 cm nearer or 10 cm farther and 10 cm up or down makes 30% of throws miss even for the hand throw (distance and height were not separated), and none of the policies (trained only with the board at 0.5 m) compensates. The camera error (5 mm) is negligible next to this. A policy that reads the board distance from the camera has to be trained with the board pose varied; none has been.

## Training with the board moved (DART-57)

`darts train --vary-board` moves the board each episode over the detector's test range (-5 to +10 cm in distance, ±10 cm in height; `BOARD_SHIFT_*` in `env.py`), so the policy has to read the board position from its state. Scored through the camera as above (`darts estimate --policies ... --shift S`, 100 throws, seeds 10000-10099):

| | board in place: stuck, median, p90 | board moved: stuck, median, p90 |
|---|---|---|
| hand throw | 100%, 7.7 cm | 70%, 12.4 cm |
| V4 (board at 0.5 m in training) | 100%, 1.9 cm, 8.6 cm | 69%, 5.3 cm |
| `--vary-board`, scale 0.25, 200k steps (923 s) | 100%, 6.4 cm, 13.8 cm | 97%, 7.0 cm, 19.3 cm |
| `--vary-board`, scale 0.5, 400k steps (1752 s) | 100%, 4.0 cm, 9.6 cm | 96%, 5.5 cm, 17.9 cm |
| `--vary-board`, scale 1.0, 800k steps (3994 s) | 100%, 3.4 cm, 8.7 cm | 99%, 4.0 cm, 15.2 cm |

Training on a moved board fixes the misses (69% to 96-97% stuck) but costs accuracy: the best run is 5.5 cm with the board moved and 4.0 cm in place, against V4's 1.9 cm in place. A larger correction scale and more steps helped (7.0 to 5.5 cm), so the policy was still improving. The DART-57 criteria (at least 95% stuck and a median of 4 cm or less with the board moved; no more than 1 cm worse than V4 in place) are met for the stick rate only. One seed per row. What has not been tried: more steps again, scale 1.0, a larger network.

The third run (scale 1.0, 800k steps) gets the board-moved result to 99% stuck and a 4.02 cm median, 0.02 cm over the 4 cm target, and 3.4 cm in place, 1.5 cm worse than V4 (the criterion allows 1 cm). Each doubling of steps and scale has bought about 1.5 cm, so the next move is a larger network (`net_arch` is [64, 64]) or more steps, not a different setup. The p90 with the board moved stays high (15-19 cm): the worst throws are far from the nominal board pose.
