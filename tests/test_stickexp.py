import pytest

from darts.stickexp import VARIANTS, stick_table
from darts.sweep import release_penalty


class R:  # the fields release_penalty reads
    release_x_m = 0.1
    release_misalign_rad = 0.0
    release_spin_rad_s = 12.0
    release_speed_m_s = 5.0
    arrival_angle_rad = 0.0


def test_every_variant_only_names_release_penalty_settings():
    names = {
        "spin_cap_rad_s",
        "spin_penalty",
        "min_x_m",
        "min_x_penalty",
        "arrival_margin_rad",
        "arrival_penalty",
    }
    for kw in VARIANTS.values():
        assert set(kw) <= names


def test_baseline_leaves_the_search_penalty_unchanged():
    assert release_penalty(R, **VARIANTS["baseline"]) == release_penalty(R)


def test_forward_floor_penalises_a_short_release_only():
    kw = VARIANTS["forward"]
    assert release_penalty(R, **kw) == pytest.approx(1.0 * (0.25 - 0.1))
    R2 = type("R2", (R,), {"release_x_m": 0.3})
    assert release_penalty(R2, **kw) == 0


def test_spin_cap_variant_penalises_spin_above_8():
    assert release_penalty(R, **VARIANTS["spin_cap"]) == pytest.approx(0.05 * 4)


def test_unknown_variant_is_rejected_before_any_search():
    with pytest.raises(ValueError, match="nope"):
        stick_table(None, 1.8, ["nope"], [1], workers=1)


def test_a_row_keeps_the_throw_params_so_it_can_be_rescored(monkeypatch):
    from darts import stickexp
    from darts.sim import ThrowParams
    from darts.twin import load_twin

    best = ThrowParams(q_start=(0, 0, 0), q_end=(1, 1, 1), t_release_s=0.2)
    report = type(
        "Rep",
        (),
        dict(
            best_release_x_m=0,
            best_release_spin_rad_s=0,
            best_release_angle_deg=0,
            best_arrival_deg=0,
        ),
    )
    monkeypatch.setattr(stickexp, "sweep", lambda *a, **k: (report, best))
    monkeypatch.setattr(stickexp, "robustness", lambda *a, **k: {"stuck_rate": 0.5})
    row = stickexp.run_one(load_twin("twin.yaml"), 1.8, "baseline", 1, 1, 1)
    assert ThrowParams(**row["params"]) == best


def test_arrival_margin_penalises_only_the_angle_past_the_margin():
    kw = VARIANTS["arrival_margin"]
    assert release_penalty(R, **kw) == 0
    R2 = type("R2", (R,), {"arrival_angle_rad": 0.8})
    assert release_penalty(R2, **kw) == pytest.approx(1.0 * (0.8 - 0.3))
