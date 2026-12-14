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
