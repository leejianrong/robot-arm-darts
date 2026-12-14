"""The DART-37 stick experiments as a command (DART-42): one robust search per named variant and
seed, each scored by the 54-variant check, so a row of the table in docs/real-darts-range.md can
be rerun or given more seeds.

Each variant changes one thing about the search's release penalties. The fast-wrist variant of
DART-37 is not here: `Power` only covers the shoulder and elbow."""

import dataclasses
from concurrent.futures import ProcessPoolExecutor

from darts.robust import robustness
from darts.sweep import LEAN_M, sweep
from darts.twin import Twin

# Keyword arguments of `sweep.release_penalty`; the baseline is the ladder's search.
VARIANTS: dict[str, dict] = {
    "baseline": {},
    "forward": {"min_x_m": 0.25},  # release at least 0.25 m ahead of the base axis
    "spin_cap": {"spin_cap_rad_s": 8.0, "spin_penalty": 0.05},
    # a steeper slope past 0.3 rad (17 degrees) in every aero variant, so the search keeps the
    # arrival well inside the 0.9 rad stick limit instead of just under 0.7 (DART-46)
    "arrival_margin": {"arrival_margin_rad": 0.3, "arrival_penalty": 1.0},
}


def run_one(
    twin: Twin, distance_m: float, variant: str, seed: int, maxiter: int, popsize: int
) -> dict:
    t = dataclasses.replace(twin, board=dataclasses.replace(twin.board, distance_m=distance_m))
    report, best = sweep(
        t, seed, maxiter, popsize, robust="basic", lean_m=LEAN_M, penalty=VARIANTS[variant]
    )
    check = robustness(t, best)
    return {
        "variant": variant,
        "seed": seed,
        "distance_m": distance_m,
        "stick_rate": check["stuck_rate"],
        "release_x_m": report.best_release_x_m,
        "release_spin_rad_s": report.best_release_spin_rad_s,
        "release_angle_deg": report.best_release_angle_deg,
        "arrival_deg": report.best_arrival_deg,
        "params": dataclasses.asdict(best),  # for rescoring without a new search
    }


def _job(args: tuple) -> dict:
    return run_one(*args)


def stick_table(
    twin: Twin,
    distance_m: float,
    variants: list[str],
    seeds: list[int],
    workers: int,
    maxiter: int = 60,
    popsize: int = 20,
) -> list[dict]:
    unknown = set(variants) - set(VARIANTS)
    if unknown:
        raise ValueError(f"unknown variants {sorted(unknown)}; known: {sorted(VARIANTS)}")
    jobs = [(twin, distance_m, v, s, maxiter, popsize) for v in variants for s in seeds]
    with ProcessPoolExecutor(workers) as pool:
        return list(pool.map(_job, jobs))


__all__ = ["VARIANTS", "run_one", "stick_table"]
