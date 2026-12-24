"""Arrival angle against the fin-torque guess for one throw (DART-44).

DART-37 counted sticks by fin multiplier; this keeps the angle itself, so the band of fin values a
throw survives, and whether the angle oscillates with the fin, can be read off a curve."""

import dataclasses
import math

from darts.robust import aero_variant, robustness
from darts.sim import ThrowParams, ThrowSim
from darts.twin import Twin

FIN_MULTIPLIERS = tuple(round(0.25 * 12 ** (i / 39), 4) for i in range(40))  # 0.25x to 3x


def scan(twin: Twin, params: ThrowParams, mults: tuple[float, ...] = FIN_MULTIPLIERS) -> list[dict]:
    """Throw once per fin multiplier (other aero guesses nominal, release on time)."""
    rows = []
    for m in mults:
        r = ThrowSim(aero_variant(twin, m, 1.0, 1.0)).throw(params)
        rows.append(
            {
                "fin": m,
                "arrival_deg": math.degrees(r.arrival_angle_rad),
                "arrival_speed_m_s": r.arrival_speed_m_s,
                "release_spin_rad_s": r.release_spin_rad_s,
                "stuck": r.stuck,
            }
        )
    return rows


def threshold_scan(twin: Twin, params: ThrowParams, limits_rad: tuple[float, ...]) -> list[dict]:
    """The 54-variant stick rate with the board's stick-angle limit set to each value (DART-45)."""
    rows = []
    for lim in limits_rad:
        t = dataclasses.replace(
            twin, board=dataclasses.replace(twin.board, stick_max_angle_rad=lim)
        )
        rows.append({"limit_rad": lim, "stick_rate": robustness(t, params)["stuck_rate"]})
    return rows


def jitter_scan(twin: Twin, params: ThrowParams, jitters_s: tuple[float, ...]) -> list[dict]:
    """The 54-variant stick rate with the jaw opening up to this early or late (DART-47)."""
    return [
        {
            "jitter_ms": 1000 * j,
            "stick_rate": robustness(twin, params, jitters_s=(-j, 0.0, j))["stuck_rate"],
        }
        for j in jitters_s
    ]


def _brake_cell(args: tuple) -> dict:
    twin, params, lead_s, dq = args
    brake = dataclasses.replace(
        params,
        wrist_brake_t_s=max(0.0, params.t_release_s - lead_s),
        wrist_brake_q=params.q_end[2] + dq,
    )
    r = ThrowSim(twin).throw(brake)
    return {
        "lead_ms": 1000 * lead_s,
        "dq_rad": dq,
        "stick_rate": robustness(twin, brake)["stuck_rate"],
        "release_spin_rad_s": r.release_spin_rad_s,
        "arrival_deg": math.degrees(r.arrival_angle_rad),
        "miss_cm": 100 * r.miss_m,
    }


def brake_scan(
    twin: Twin, params: ThrowParams, leads_s: tuple[float, ...], dqs: tuple[float, ...],
    workers: int = 8,
) -> list[dict]:  # fmt: skip
    """The 54-variant stick rate when the wrist turns toward `q_end + dq` the last `lead` seconds
    before release (DART-41). A lead of 0 with dq of 0 is the original throw."""
    from concurrent.futures import ProcessPoolExecutor

    cells = [(twin, params, lead, dq) for lead in leads_s for dq in dqs]
    with ProcessPoolExecutor(workers) as ex:
        return list(ex.map(_brake_cell, cells))


def to_csv(rows: list[dict]) -> str:
    cols = list(rows[0])
    return "\n".join([",".join(cols)] + [",".join(str(r[c]) for c in cols) for r in rows]) + "\n"


def passing_bands(rows: list[dict]) -> list[tuple[float, float]]:
    """Runs of consecutive fin multipliers that stick, as (first, last)."""
    bands: list[list[float]] = []
    prev = False
    for r in rows:
        if r["stuck"]:
            if prev:
                bands[-1][1] = r["fin"]
            else:
                bands.append([r["fin"], r["fin"]])
        prev = r["stuck"]
    return [(a, b) for a, b in bands]


def to_svg(rows: list[dict], limit_deg: float, w: int = 640, h: int = 360) -> str:
    """Arrival angle against fin multiplier (log x), the stick limit as a dashed line."""
    pad = 50
    xs = [math.log(r["fin"]) for r in rows]
    top = max(max(r["arrival_deg"] for r in rows), limit_deg) * 1.1

    def px(v: float) -> float:
        return pad + (v - xs[0]) / (xs[-1] - xs[0]) * (w - 2 * pad)

    def py(v: float) -> float:
        return h - pad - v / top * (h - 2 * pad)

    pts = " ".join(f"{px(x):.1f},{py(r['arrival_deg']):.1f}" for x, r in zip(xs, rows, strict=True))
    dots = "".join(
        f'<circle cx="{px(x):.1f}" cy="{py(r["arrival_deg"]):.1f}" r="3" '
        f'fill="{"#2a7" if r["stuck"] else "#c33"}"/>'
        for x, r in zip(xs, rows, strict=True)
    )
    ly = py(limit_deg)
    ticks = "".join(
        f'<text x="{px(math.log(t)):.1f}" y="{h - pad + 16}" font-size="11" text-anchor="middle">'
        f"{t}x</text>"
        for t in (0.25, 0.5, 1, 2, 3)
    )
    return (
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" '
        f'font-family="sans-serif">'
        f'<rect width="{w}" height="{h}" fill="white"/>'
        f'<polyline points="{pts}" fill="none" stroke="#468" stroke-width="1.5"/>{dots}'
        f'<line x1="{pad}" x2="{w - pad}" y1="{ly:.1f}" y2="{ly:.1f}" stroke="#888" '
        f'stroke-dasharray="5 4"/>'
        f'<text x="{w - pad}" y="{ly - 4:.1f}" font-size="11" text-anchor="end">'
        f"stick limit {limit_deg:.0f} deg</text>{ticks}"
        f'<text x="{w / 2}" y="{h - 8}" font-size="12" text-anchor="middle">'
        f"fin torque multiplier (log scale)</text>"
        f'<text x="14" y="{h / 2}" font-size="12" text-anchor="middle" '
        f'transform="rotate(-90 14 {h / 2})">arrival angle, deg (green = sticks)</text></svg>'
    )


def throw_params(row: dict) -> ThrowParams:
    """The throw of a `darts stickexp` row (JSON turns the joint tuples into lists)."""
    p = row["params"]
    return ThrowParams(**p | {"q_start": tuple(p["q_start"]), "q_end": tuple(p["q_end"])})


__all__ = [
    "scan",
    "threshold_scan",
    "jitter_scan",
    "brake_scan",
    "to_csv",
    "to_svg",
    "passing_bands",
    "throw_params",
]
