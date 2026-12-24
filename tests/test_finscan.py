import pytest

from darts.finscan import FIN_MULTIPLIERS, passing_bands, throw_params, to_csv, to_svg
from darts.sim import ThrowParams


def rows(stuck):
    return [
        {
            "fin": f,
            "arrival_deg": 10.0 * i,
            "arrival_speed_m_s": 4.0,
            "release_spin_rad_s": 20.0,
            "stuck": s,
        }
        for i, (f, s) in enumerate(zip((0.5, 1.0, 2.0, 3.0), stuck, strict=True))
    ]


def test_multipliers_run_from_a_quarter_to_three_times():
    assert FIN_MULTIPLIERS[0] == 0.25 and FIN_MULTIPLIERS[-1] == 3.0


def test_passing_bands_are_the_runs_of_sticking_multipliers():
    assert passing_bands(rows([True, True, False, True])) == [(0.5, 1.0), (3.0, 3.0)]
    assert passing_bands(rows([False] * 4)) == []


def test_csv_has_a_header_and_one_line_per_row():
    lines = to_csv(rows([True] * 4)).splitlines()
    assert lines[0].startswith("fin,arrival_deg") and len(lines) == 5


def test_svg_draws_the_curve_and_the_limit():
    svg = to_svg(rows([True, True, False, False]), limit_deg=51.6)
    assert svg.startswith("<svg") and "polyline" in svg and "stick limit 52 deg" in svg


def test_a_stickexp_row_gives_back_its_throw_params():
    row = {"params": {"q_start": [0, 0, 0], "q_end": [1, 1, 1], "t_release_s": 0.1, "pan_rad": 0.0}}
    assert throw_params(row) == ThrowParams((0, 0, 0), (1, 1, 1), 0.1)


def test_threshold_scan_sets_the_board_limit_for_each_row(monkeypatch):
    from darts import finscan
    from darts.twin import load_twin

    seen = []

    def fake(twin, params):
        seen.append(twin.board.stick_max_angle_rad)
        return {"stuck_rate": 0.1 * len(seen)}

    monkeypatch.setattr(finscan, "robustness", fake)
    twin = load_twin("twin.yaml")
    table = finscan.threshold_scan(twin, ThrowParams((0, 0, 0), (1, 1, 1), 0.1), (0.5, 1.0))
    assert seen == [0.5, 1.0]
    assert [r["limit_rad"] for r in table] == [0.5, 1.0]
    assert twin.board.stick_max_angle_rad == load_twin("twin.yaml").board.stick_max_angle_rad


def test_jitter_scan_checks_early_and_late_release_at_each_size(monkeypatch):
    from darts import finscan
    from darts.twin import load_twin

    seen = []

    def fake(twin, params, jitters_s):
        seen.append(jitters_s)
        return {"stuck_rate": 1.0}

    monkeypatch.setattr(finscan, "robustness", fake)
    table = finscan.jitter_scan(
        load_twin("twin.yaml"), ThrowParams((0, 0, 0), (1, 1, 1), 0.1), (0.0, 0.02)
    )
    assert seen == [(-0.0, 0.0, 0.0), (-0.02, 0.0, 0.02)]
    assert [r["jitter_ms"] for r in table] == [0.0, 20.0]


def test_brake_cell_turns_the_wrist_toward_q_end_plus_dq_before_release(monkeypatch):
    from types import SimpleNamespace

    from darts import finscan
    from darts.twin import load_twin

    seen = []

    class FakeSim:
        def __init__(self, twin):
            pass

        def throw(self, p):
            seen.append(p)
            return SimpleNamespace(release_spin_rad_s=1.0, arrival_angle_rad=0.5, miss_m=0.02)

    monkeypatch.setattr(finscan, "ThrowSim", FakeSim)
    monkeypatch.setattr(finscan, "robustness", lambda twin, p: {"stuck_rate": 0.5})
    base = ThrowParams((0, 0, 0), (1, 1, 1.0), 0.1)
    row = finscan._brake_cell((load_twin("twin.yaml"), base, 0.03, -0.4))
    assert seen[0].wrist_brake_t_s == pytest.approx(0.07)
    assert seen[0].wrist_brake_q == pytest.approx(0.6)
    assert row["lead_ms"] == pytest.approx(30.0) and row["stick_rate"] == 0.5
    assert base.wrist_brake_t_s is None  # the original throw is untouched
