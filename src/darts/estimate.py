# pyright: reportAttributeAccessIssue=false
"""From a camera frame to the policy's state, and how wrong that is (DART-24, ADR-0003)."""

import dataclasses

import cv2
import mujoco
import numpy as np

from darts.camera import pose
from darts.detect import detect_board
from darts.env import BOARD_SHIFT_X_M, BOARD_SHIFT_Z_M
from darts.interface import BOARD_NORMAL, REST_JOINTS, State, decode_action
from darts.sim import ThrowSim, build_model
from darts.twin import Twin


def state_from_frame(rgb: np.ndarray, twin: Twin, y: float = 0.0, z: float = 0.0) -> State | None:
    """The policy state for a target `y` to the side and `z` above the board centre (the game
    names the target; the camera finds the board). None when the board is not in view."""
    found = detect_board(rgb, twin)
    if found is None:
        return None
    base = found.centre_m - np.array([0.0, 0.0, twin.mount.height_m])  # the base is on the stand
    return State(base + np.array([0.0, y, z]), found.normal, np.array(REST_JOINTS))


def render_frame(truth: Twin, nominal: Twin) -> np.ndarray:
    """The mast camera's frame with the board where `truth` puts it, the camera where `nominal`
    puts it (the estimator is told the nominal setup, as it would be on hardware)."""
    sim = ThrowSim(truth, build_model(truth, visual=True))
    m, cam = sim.model, sim.model.camera("board_cam").id
    pos, axes = pose(nominal)
    m.cam_pos[cam] = pos
    mujoco.mju_mat2Quat(m.cam_quat[cam], axes.ravel())
    mujoco.mj_forward(m, sim.data)
    r = mujoco.Renderer(m, int(nominal.camera.height_px), int(nominal.camera.width_px))
    r.update_scene(sim.data, camera="board_cam")
    frame = r.render()
    r.close()
    return frame


def degrade(rgb: np.ndarray, rng: np.random.Generator) -> np.ndarray:
    """Image trouble a real camera has: lighting gain and offset, blur, sensor noise."""
    img = rgb.astype(np.float32) * rng.uniform(0.7, 1.3) + rng.uniform(-15, 15)
    blur = rng.uniform(0.0, 1.5)
    if blur > 0.1:
        img = cv2.GaussianBlur(img, (0, 0), blur)
    img += rng.normal(0.0, rng.uniform(0.0, 4.0), img.shape)
    return np.clip(img, 0, 255).astype(np.uint8)


def end_to_end(twin: Twin, policies: dict, n: int = 100, seed: int = 0, shift: float = 1.0) -> dict:
    """camera -> state -> policy -> throw (DART-25). Per seed the board sits somewhere near its
    nominal pose (as in `measure`), the mast camera's degraded frame gives the state, each policy
    throws on the true board, and the dart is judged against the target on that true board.
    `shift` scales how far the board is moved from nominal (0 keeps it in place, so only the
    camera error remains). A frame the detector cannot read counts as a miss. Every policy sees
    the same frames."""
    rng = np.random.default_rng(seed)
    errs: dict[str, list[float]] = {k: [] for k in policies}
    failed = 0
    for _ in range(n):
        dx, dz = shift * rng.uniform(*BOARD_SHIFT_X_M), shift * rng.uniform(*BOARD_SHIFT_Z_M)
        board = dataclasses.replace(
            twin.board,
            distance_m=twin.board.distance_m + dx,
            centre_height_m=twin.board.centre_height_m + dz,
        )
        truth = dataclasses.replace(twin, board=board)
        r, a = twin.board.radius_m * np.sqrt(rng.uniform()), rng.uniform(0.0, 2.0 * np.pi)
        y, z = float(r * np.sin(a)), float(r * np.cos(a))
        state = state_from_frame(degrade(render_frame(truth, twin), rng), twin, y, z)
        failed += state is None
        for name, policy in policies.items():
            miss = np.inf
            if state is not None:
                params, _ = decode_action(policy(state, rng))
                res = ThrowSim(truth).throw(params)
                if res.stuck:
                    miss = float(np.hypot(res.board_yz[0] - y, res.board_yz[1] - z))
            errs[name].append(miss)
    return {
        "n": n,
        "shift": shift,
        "failure_rate": failed / n,
        "policies": {
            k: {
                "stuck_rate": float(np.mean(np.isfinite(e))),
                "median_tip_error_m": _finite(np.percentile(e, 50, method="higher")),
                "p90_tip_error_m": _finite(np.percentile(e, 90, method="higher")),
            }
            for k, e in errs.items()
        },
    }


def _finite(x: float) -> float | None:
    return float(x) if np.isfinite(x) else None


def measure(twin: Twin, n: int = 100, seed: int = 0, noisy: bool = True) -> dict:
    """Detector error over `n` random board poses (distance -5 to +10 cm, height +-10 cm from the
    twin's), each frame optionally degraded. Errors are in the arm base frame."""
    rng = np.random.default_rng(seed)
    errs, tilts, failed = [], [], 0
    for _ in range(n):
        dx, dz = rng.uniform(*BOARD_SHIFT_X_M), rng.uniform(*BOARD_SHIFT_Z_M)
        board = dataclasses.replace(
            twin.board,
            distance_m=twin.board.distance_m + dx,
            centre_height_m=twin.board.centre_height_m + dz,
        )
        truth = dataclasses.replace(twin, board=board)
        frame = render_frame(truth, twin)
        s = state_from_frame(degrade(frame, rng) if noisy else frame, twin)
        if s is None:
            failed += 1
            continue
        want = np.array([board.distance_m, 0.0, board.centre_height_m - twin.mount.height_m])
        errs.append(s.target_in_base - want)
        cos = np.clip(s.board_normal_in_base @ np.array(BOARD_NORMAL), -1.0, 1.0)
        tilts.append(np.arccos(cos))
    e, norm = np.array(errs), np.linalg.norm(errs, axis=1)
    plane = np.linalg.norm(e[:, 1:], axis=1)
    return {
        "n": n,
        "noisy": noisy,
        "failure_rate": failed / n,
        "target_std_m": e.std(axis=0).tolist(),  # x (towards the board), y, z
        "target_error_m": {"median": float(np.median(norm)), "p95": float(np.percentile(norm, 95))},
        "board_plane_error_m": {
            "median": float(np.median(plane)),
            "p95": float(np.percentile(plane, 95)),
        },
        "normal_error_rad": {
            "median": float(np.median(tilts)),
            "p95": float(np.percentile(tilts, 95)),
        },
    }
