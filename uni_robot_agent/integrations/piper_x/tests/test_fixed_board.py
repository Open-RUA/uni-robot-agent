"""Verify the offline fixed-board solver without cameras or robot access."""
import json
from pathlib import Path

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")
if not hasattr(cv2, "calibrateHandEye"):
    pytest.skip("OpenCV hand-eye API unavailable", allow_module_level=True)

from uni_robot_agent.integrations.piper_x.offline import fixed_board as solver


def pose(rotation, translation):
    return solver.transform(cv2.Rodrigues(np.asarray(rotation, dtype=float))[0], translation)


def captures():
    wrist = pose([.1, -.2, .15], [.025, -.015, .05])
    top = pose([.3, -.15, .2], [.4, .1, .7])
    board = pose([-.1, .2, .05], [.35, .1, .05])
    rng = np.random.default_rng(71)
    views = []
    for index in range(12):
        flange = pose(rng.uniform(-.7, .7, 3), rng.uniform(-.2, .2, 3))
        views.append({"name": str(index), "base_flange": flange,
            "cam_board": np.linalg.inv(flange @ wrist) @ board,
            "top_board": np.linalg.inv(top) @ board,
            "wrist_px": 0., "top_px": 0.,
            "obj": np.array([[0., 0., 0.], [.04, 0., 0.], [0., .04, 0.]])})
    return wrist, top, views


def test_recovers_known_wrist_and_fixed_camera_frames(monkeypatch):
    wrist, top, views = captures()
    monkeypatch.setattr(solver, "load_views", lambda *args, **kwargs: views)
    result = solver.solve_arm("left", Path("unused"))
    np.testing.assert_allclose(result["T_flange_wrist"], wrist, atol=1e-7)
    np.testing.assert_allclose(result["T_base_top"], top, atol=1e-7)
    assert result["wrist_rms_mm"] < 1e-6
    assert result["top_rms_mm"] < 1e-6


def test_rejects_nonfinite_solutions_and_insufficient_captures(monkeypatch):
    _, _, views = captures()
    monkeypatch.setattr(solver, "load_views", lambda *args, **kwargs: views)
    monkeypatch.setattr(cv2, "calibrateHandEye", lambda *args, **kwargs:
                        (np.full((3, 3), np.nan), np.zeros((3, 1))))
    with pytest.raises(SystemExit, match="hand-eye failed"):
        solver.solve_arm("right", Path("unused"))
    monkeypatch.setattr(solver, "load_views", lambda *args, **kwargs: views[:2])
    with pytest.raises(SystemExit, match="too few"):
        solver.solve_arm("right", Path("unused"))


def test_residual_is_spread_not_absolute_accuracy():
    shifted = pose([.1, .2, .3], [10., 20., 30.])
    # Identical wrong poses have zero scatter.
    rms, peak, angle = solver.scatter([shifted, shifted.copy()])
    assert rms < 1e-8 and peak < 1e-8 and angle < 1e-5


def test_rejects_single_axis_flange_poses(monkeypatch):
    _, _, views = captures()
    for index, view in enumerate(views):
        view["base_flange"] = pose([0, 0, index * .1], [0, 0, .2])
    monkeypatch.setattr(solver, "load_views", lambda *args, **kwargs: views)
    with pytest.raises(SystemExit, match="two independent axes"):
        solver.solve_arm("left", Path("unused"))


def test_decodes_saved_view_and_refuses_invalid_quaternion(tmp_path):
    folder = tmp_path / "view-01"
    folder.mkdir()
    board, _ = solver.detector()
    image = board.generateImage((640, 800), marginSize=40)
    for name in ("top", "left"):
        assert cv2.imwrite(str(folder / f"{name}.png"), image)
    k = np.array([[700., 0., 320.], [0., 700., 400.], [0., 0., 1.]])
    flange = np.array([.1, .2, .3, 0., 0., 0., 1.])
    np.savez(folder / "capture.npz", K_wrist=k, K_top=k, flange=flange)
    view, = solver.load_views(tmp_path, "left")
    np.testing.assert_allclose(view["base_flange"], pose([0., 0., 0.], flange[:3]))
    assert view["cam_board"][2, 3] == pytest.approx(.2, abs=.002)
    np.savez(folder / "capture.npz", K_left=k, K_top=k, flange=np.zeros(7))
    with pytest.raises(ValueError, match="unit xyzw"):
        solver.load_views(tmp_path, "left")


def test_report_right_to_left_direction_and_no_overwrite(monkeypatch, tmp_path):
    _, _, left = captures()
    _, _, right = captures()
    left_from_right = pose([0., .4, .1], [.72, -.01, .02])
    for view in right:
        view["base_flange"] = np.linalg.inv(left_from_right) @ view["base_flange"]
    monkeypatch.setattr(solver, "load_views",
                        lambda path, arm, **kwargs: left if arm == "left" else right)
    out = tmp_path / "report.json"
    argv = ["--left", str(tmp_path / "left"), "--right", "right", "--out", str(out)]
    solver.main(argv)
    raw = out.read_text()
    report = json.loads(raw)
    assert str(tmp_path) not in raw
    assert report["offline_only"] and not report["independent_accuracy_validated"]
    np.testing.assert_allclose(report["T_left_from_right"], left_from_right, atol=1e-7)
    with pytest.raises(SystemExit):
        solver.main(argv)
    assert out.read_text() == raw


def test_invalid_board_and_camera_parameters():
    with pytest.raises(ValueError, match="corners"):
        solver.detector((3, 3))
    with pytest.raises(ValueError, match="lengths"):
        solver.detector(marker_m=.050)
    with pytest.raises(ValueError, match="camera matrix"):
        solver.board_pose(None, np.zeros((3, 3)), *solver.detector())
