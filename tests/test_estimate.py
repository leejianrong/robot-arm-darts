import cv2
import numpy as np
import pytest

from darts.board import DOUBLE_IN, DOUBLE_OUT
from darts.camera import project
from darts.estimate import state_from_frame
from darts.interface import target_state
from darts.twin import load_twin


@pytest.fixture(scope="module")
def twin():
    return load_twin("twin.yaml")


def drawn_board(twin):
    r = twin.board.radius_m * DOUBLE_IN / DOUBLE_OUT
    centre = np.array([twin.board.distance_m, 0.0, twin.board.centre_height_m])
    pts = [
        project(twin, centre + r * np.array([0.0, np.cos(t), np.sin(t)]))
        for t in np.linspace(0, 2 * np.pi, 360)
    ]
    img = np.full((480, 640, 3), 20, np.uint8)
    cv2.fillPoly(img, [np.round(np.array(pts) - 0.5).astype(np.int32)], (250, 245, 220))
    return img


def test_a_frame_round_trips_to_the_state_the_game_would_have_given(twin):
    """Pixels to base frame: the estimated state matches `target_state` for the same target."""
    got = state_from_frame(drawn_board(twin), twin, y=0.05, z=-0.08)
    want = target_state(twin, 0.05, -0.08)
    assert got is not None
    assert got.target_in_base == pytest.approx(want.target_in_base, abs=0.01)
    assert got.board_normal_in_base == pytest.approx(want.board_normal_in_base, abs=0.02)


def test_no_board_in_the_frame_gives_no_state(twin):
    assert state_from_frame(np.full((480, 640, 3), 20, np.uint8), twin) is None


def test_end_to_end_throws_each_policy_on_the_same_frames(twin, monkeypatch):
    from types import SimpleNamespace

    from darts import estimate
    from darts.policies import hand_tuned_policy

    thrown = []

    class FakeSim:
        def __init__(self, truth):
            thrown.append(truth.board.distance_m)

        def throw(self, params):
            return SimpleNamespace(stuck=True, board_yz=(0.0, 0.0))

    monkeypatch.setattr(estimate, "render_frame", lambda truth, nominal: drawn_board(truth))
    monkeypatch.setattr(estimate, "ThrowSim", FakeSim)
    m = estimate.end_to_end(twin, {"a": hand_tuned_policy, "b": hand_tuned_policy}, n=2, shift=0.0)
    assert m["failure_rate"] == 0.0 and set(m["policies"]) == {"a", "b"}
    assert m["policies"]["a"]["stuck_rate"] == 1.0
    assert thrown == [twin.board.distance_m] * 4  # shift 0: the board stays where it was
