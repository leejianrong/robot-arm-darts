from pathlib import Path

import pytest
import yaml

from darts.twin import TwinConfigError, load_twin, parse_twin

ROOT = Path(__file__).resolve().parent.parent


def raw():
    return yaml.safe_load((ROOT / "twin.yaml").read_text())


def test_repo_twin_loads():
    t = load_twin(ROOT / "twin.yaml")
    assert t.dart.mass_kg == pytest.approx(0.010)
    assert t.board.distance_m == pytest.approx(0.5)
    assert t.board.centre_height_m == pytest.approx(1.73)


def test_unknown_key_rejected():
    r = raw()
    r["servo"]["mystery"] = 1.0
    with pytest.raises(TwinConfigError, match="unknown keys"):
        parse_twin(r)


def test_missing_key_rejected():
    r = raw()
    del r["servo"]["kp"]
    with pytest.raises(TwinConfigError, match="missing keys"):
        parse_twin(r)


def test_unknown_section_rejected():
    r = raw()
    r["extra"] = {}
    with pytest.raises(TwinConfigError, match="unknown top-level"):
        parse_twin(r)


def test_wrong_schema_version_rejected():
    r = raw()
    r["schema_version"] = 99
    with pytest.raises(TwinConfigError, match="schema_version"):
        parse_twin(r)


def test_non_number_rejected():
    r = raw()
    r["servo"]["kp"] = "high"
    with pytest.raises(TwinConfigError, match="expected a number"):
        parse_twin(r)


def test_named_options_override_only_their_sections():
    r = raw()
    base = parse_twin(r)
    t = parse_twin(r, dart="paper_velcro", board="loop_fabric")
    assert t.dart.mass_kg == pytest.approx(0.006)
    assert t.aero.fin_torque_nm > base.aero.fin_torque_nm
    assert t.board.stick_min_speed_m_s < base.board.stick_min_speed_m_s
    assert t.board.distance_m == base.board.distance_m
    assert t.servo == base.servo


def test_every_option_loads():
    r = raw()
    for kind, names in r["options"].items():
        for name in names:
            parse_twin(r, **{kind: name})


def test_unknown_option_rejected():
    with pytest.raises(TwinConfigError, match="unknown dart option"):
        parse_twin(raw(), dart="gold")
