import pytest

from darts.stickexp import VARIANTS, stick_table
from darts.sweep import release_penalty


class R:  # the fields release_penalty reads
    release_x_m = 0.1
    release_misalign_rad = 0.0
    release_spin_rad_s = 12.0
    release_speed_m_s = 5.0


def test_every_variant_only_names_release_penalty_settings():
    names = {"spin_cap_rad_s", "spin_penalty", "min_x_m", "min_x_penalty"}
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
