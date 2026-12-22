"""Review saved Piper-X hand-eye captures with a fixed ChArUco target.

The board stays on the table. Each kept view has the flange pose in that
arm's base and a picture of the same ChArUco board from the wrist and from
the fixed top camera. Residuals describe in-sample consistency, not independent
calibration accuracy. This module only reads saved captures and writes a report.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

SQUARES = (4, 5)
SQUARE_M = 0.040
MARKER_M = 0.030
METHODS = {
    "TSAI": cv2.CALIB_HAND_EYE_TSAI,
    "PARK": cv2.CALIB_HAND_EYE_PARK,
    "HORAUD": cv2.CALIB_HAND_EYE_HORAUD,
    "ANDREFF": cv2.CALIB_HAND_EYE_ANDREFF,
    "DANIILIDIS": cv2.CALIB_HAND_EYE_DANIILIDIS,
}


def transform(rotation: np.ndarray, translation: np.ndarray) -> np.ndarray:
    out = np.eye(4)
    out[:3, :3] = rotation
    out[:3, 3] = np.asarray(translation, dtype=np.float64).reshape(3)
    return out


def average_transforms(poses: list[np.ndarray]) -> np.ndarray:
    rotation_sum = sum(pose[:3, :3] for pose in poses)
    left, _, right = np.linalg.svd(rotation_sum)
    mean_rotation = left @ right
    if np.linalg.det(mean_rotation) < 0:
        left[:, -1] *= -1
        mean_rotation = left @ right
    out = np.eye(4)
    out[:3, :3] = mean_rotation
    out[:3, 3] = np.mean([pose[:3, 3] for pose in poses], axis=0)
    return out


def rotation_error_deg(left: np.ndarray, right: np.ndarray) -> float:
    cosine = (np.trace(left[:3, :3].T @ right[:3, :3]) - 1.0) / 2.0
    return float(np.degrees(np.arccos(np.clip(cosine, -1.0, 1.0))))


def detector(squares=SQUARES, square_m=SQUARE_M, marker_m=MARKER_M):
    columns, rows = squares
    if min(squares) < 3 or (columns - 1) * (rows - 1) < 12 or not 10 <= columns * rows // 2 <= 50:
        raise ValueError("Board must support 12 ChArUco corners and 10 to 50 markers")
    if not np.isfinite([square_m, marker_m]).all() or not 0 < marker_m < square_m:
        raise ValueError("Expected finite lengths with 0 < marker_m < square_m")
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    board = cv2.aruco.CharucoBoard(squares, square_m, marker_m, dictionary)
    params = cv2.aruco.DetectorParameters()
    params.adaptiveThreshConstant = 5
    params.minMarkerPerimeterRate = 0.01
    return board, cv2.aruco.CharucoDetector(board, cv2.aruco.CharucoParameters(), params)


def board_pose(image: np.ndarray, intrinsics: np.ndarray, board, charuco) -> tuple[np.ndarray, float, int, int] | None:
    if (intrinsics.shape != (3, 3) or not np.isfinite(intrinsics).all()
            or min(intrinsics[0, 0], intrinsics[1, 1]) <= 0
            or not np.allclose(intrinsics[2], [0., 0., 1.])):
        raise ValueError("Expected a finite 3x3 camera matrix with positive focal lengths")
    if image is None:
        return None
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    corners, ids, _marker_corners, marker_ids = charuco.detectBoard(gray)
    markers = 0 if marker_ids is None else len(marker_ids)
    count = 0 if ids is None else len(ids)
    if markers < 10 or count < 12:
        return None
    obj, img = board.matchImagePoints(corners, ids)
    obj = np.asarray(obj, dtype=np.float64).reshape(-1, 3)
    img = np.asarray(img, dtype=np.float64).reshape(-1, 2)
    ok, rvec, tvec = cv2.solvePnP(obj, img, intrinsics, np.zeros(5))
    if not ok or not np.isfinite(rvec).all() or not np.isfinite(tvec).all() or tvec.item(2) <= 0:
        return None
    projected, _ = cv2.projectPoints(obj, rvec, tvec, intrinsics, np.zeros(5))
    error = np.linalg.norm(projected.reshape(-1, 2) - img, axis=1)
    rotation, _ = cv2.Rodrigues(rvec)
    return transform(rotation, tvec), float(np.median(error)), markers, count


def load_views(directory: Path, wrist_name: str, *, board_options=None) -> list[dict]:
    board, charuco = detector(**(board_options or {}))
    views = []
    for folder in sorted(path for path in directory.iterdir() if path.is_dir()):
        with np.load(folder / "capture.npz", allow_pickle=False) as archive:
            data = {key: archive[key] for key in archive.files
                    if key in {"K_left", "K_right", "K_wrist", "K_top", "flange"}}
        preferred = "K_left" if wrist_name == "left" else "K_right"
        intrinsics_key = preferred if preferred in data else "K_wrist"
        if intrinsics_key not in data or "K_top" not in data:
            print(f"skip {folder.name}: missing intrinsics {list(data)}")
            continue
        wrist = cv2.imread(str(folder / f"{wrist_name}.png"))
        top = cv2.imread(str(folder / "top.png"))
        wrist_pose = board_pose(wrist, np.asarray(data[intrinsics_key], dtype=np.float64), board, charuco)
        top_pose = board_pose(top, np.asarray(data["K_top"], dtype=np.float64), board, charuco)
        if wrist_pose is None or top_pose is None:
            why = []
            if wrist_pose is None:
                why.append(wrist_name)
            if top_pose is None:
                why.append("top")
            print(f"skip {folder.name}: incomplete {', '.join(why)}")
            continue
        flange = np.asarray(data["flange"], dtype=np.float64).reshape(-1)
        if (flange.shape != (7,) or not np.isfinite(flange).all()
                or not np.isclose(np.linalg.norm(flange[3:7]), 1., atol=1e-3)):
            raise ValueError(f"{folder.name}: expected finite xyz and unit xyzw flange quaternion")
        views.append(
            {
                "name": folder.name,
                "base_flange": transform(Rotation.from_quat(flange[3:]).as_matrix(), flange[:3]),
                "cam_board": wrist_pose[0],
                "top_board": top_pose[0],
                "wrist_px": wrist_pose[1],
                "top_px": top_pose[1],
                "obj": board.getChessboardCorners().reshape(-1, 3),
            }
        )
    return views


def scatter(poses: list[np.ndarray]) -> tuple[float, float, float]:
    mean = average_transforms(poses)
    translation = np.array([np.linalg.norm(pose[:3, 3] - mean[:3, 3]) for pose in poses])
    rotation = np.array([rotation_error_deg(pose, mean) for pose in poses])
    rms = float(np.sqrt(np.mean(translation**2)) * 1000.0)
    return rms, float(translation.max() * 1000.0), float(rotation.max())


def solve_arm(arm: str, directory: Path, *, board_options=None) -> dict:
    views = load_views(directory, arm, board_options=board_options)
    print(f"\n== {arm} views {len(views)} ==")
    if len(views) < 3:
        raise SystemExit(f"{arm} has too few complete views")
    print(
        "reproj median px  wrist",
        round(float(np.median([view["wrist_px"] for view in views])), 2),
        "top",
        round(float(np.median([view["top_px"] for view in views])), 2),
    )
    gripper_rotation = [view["base_flange"][:3, :3] for view in views]
    relative = Rotation.from_matrix([r @ gripper_rotation[0].T for r in gripper_rotation])
    if np.linalg.matrix_rank(relative.as_rotvec(), tol=1e-8) < 2:
        raise SystemExit(f"{arm} requires flange rotation about at least two independent axes")
    gripper_translation = [view["base_flange"][:3, 3].reshape(3, 1) for view in views]
    target_rotation = [view["cam_board"][:3, :3] for view in views]
    target_translation = [view["cam_board"][:3, 3].reshape(3, 1) for view in views]
    best = None
    for name, method in METHODS.items():
        try:
            rotation, translation = cv2.calibrateHandEye(
                gripper_rotation, gripper_translation, target_rotation, target_translation, method=method
            )
        except cv2.error as exc:
            print(f"{name} failed {exc}")
            continue
        flange_cam = transform(rotation, translation)
        if (not np.isfinite(flange_cam).all() or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6)
                or not np.isclose(np.linalg.det(rotation), 1.)):
            print(f"{name} returned an invalid rigid transform")
            continue
        boards = [view["base_flange"] @ flange_cam @ view["cam_board"] for view in views]
        rms, peak, angle = scatter(boards)
        print(f"{name:10} board origin rms {rms:.2f} mm  max {peak:.2f} mm  max rot {angle:.2f} deg")
        if best is None or rms < best["rms"]:
            best = {"method": name, "flange_cam": flange_cam, "boards": boards, "rms": rms, "peak": peak, "angle": angle}
    if best is None:
        raise SystemExit(f"{arm} hand-eye failed")
    base_top_views = [board @ np.linalg.inv(view["top_board"]) for board, view in zip(best["boards"], views)]
    base_top = average_transforms(base_top_views)
    corner_errors = []
    for board_pose, view in zip(best["boards"], views):
        predicted = base_top @ view["top_board"]
        for point in view["obj"]:
            chain = board_pose @ np.array([*point, 1.0])
            camera = predicted @ np.array([*point, 1.0])
            corner_errors.append(float(np.linalg.norm(chain[:3] - camera[:3])))
    errors = np.asarray(corner_errors)
    top_rms = float(np.sqrt(np.mean(errors**2)) * 1000.0)
    print(
        f"selected {best['method']}  wrist-chain rms {best['rms']:.2f} mm  "
        f"top-camera corner rms {top_rms:.2f} mm  max {errors.max() * 1000:.2f} mm"
    )
    print("camera origin in base m", np.round(base_top[:3, 3], 4).tolist())
    return {
        "views": [view["name"] for view in views],
        "method": best["method"],
        "wrist_rms_mm": best["rms"],
        "wrist_max_mm": best["peak"],
        "wrist_max_deg": best["angle"],
        "top_rms_mm": top_rms,
        "top_max_mm": float(errors.max() * 1000.0),
        "T_base_top": base_top,
        "T_flange_wrist": best["flange_cam"],
        "top_board": [view["top_board"] for view in views],
    }


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--left", type=Path, required=True)
    parser.add_argument("--right", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--squares", type=int, nargs=2, default=SQUARES, metavar=("COLS", "ROWS"))
    parser.add_argument("--square-m", type=float, default=SQUARE_M)
    parser.add_argument("--marker-m", type=float, default=MARKER_M)
    args = parser.parse_args(argv)
    if args.out.exists():
        parser.error("Output already exists. Choose a fresh report path.")
    board_options = {"squares": tuple(args.squares), "square_m": args.square_m, "marker_m": args.marker_m}
    try:
        solved = {arm: solve_arm(arm, path, board_options=board_options)
                  for arm, path in (("left", args.left), ("right", args.right))}
    except (OSError, ValueError, KeyError, cv2.error) as exc:
        parser.error(str(exc))
    left_top = np.mean([pose[:3, 3] for pose in solved["left"]["top_board"]], axis=0)
    right_top = np.mean([pose[:3, 3] for pose in solved["right"]["top_board"]], axis=0)
    shift = float(np.linalg.norm(left_top - right_top) * 1000.0)
    print(f"\nboard origin moved between the two sessions by {shift:.1f} mm in the top camera")
    left_from_right = solved["left"]["T_base_top"] @ np.linalg.inv(solved["right"]["T_base_top"])
    print("right base origin in the left base m", np.round(left_from_right[:3, 3], 4).tolist())
    report = {
        "format": "piper-x-fixed-board-review-v1",
        "offline_only": True,
        "independent_accuracy_validated": False,
        "board": {**board_options, "dictionary": "DICT_4X4_50"},
        "left": {key: value for key, value in solved["left"].items() if key not in {"T_base_top", "T_flange_wrist", "top_board"}},
        "right": {key: value for key, value in solved["right"].items() if key not in {"T_base_top", "T_flange_wrist", "top_board"}},
        "board_shift_between_sessions_mm": shift,
        "T_left_top": solved["left"]["T_base_top"].tolist(),
        "T_right_top": solved["right"]["T_base_top"].tolist(),
        "T_left_flange_wrist": solved["left"]["T_flange_wrist"].tolist(),
        "T_right_flange_wrist": solved["right"]["T_flange_wrist"].tolist(),
        "T_left_from_right": left_from_right.tolist(),
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    serialized = json.dumps(report, indent=2, allow_nan=False) + "\n"
    with args.out.open("x") as stream:
        stream.write(serialized)
    print("wrote", args.out)


if __name__ == "__main__":
    main()
