import numpy as np
import pytest

from uni_robot_agent.services.environment.snapshots import CameraFrame
from uni_robot_agent.tools.scene.geometry import project_mask, project_pixels


def _frame(transform, intrinsic=None):
    return CameraFrame(
        rgb=np.zeros((3, 3, 3), dtype=np.uint8),
        depth_m=np.ones((3, 3), dtype=np.float32),
        intrinsic_K=(intrinsic if intrinsic is not None else
                     np.array([[1.0, 0.0, 1.0], [0.0, 1.0, 1.0], [0.0, 0.0, 1.0]])),
        T_world_from_optical=transform,
    ).freeze()


@pytest.mark.parametrize("mutation", ["scale", "shear", "reflection", "projective"])
def test_depth_projection_rejects_nonrigid_extrinsics(mutation):
    transform = np.eye(4)
    if mutation == "scale":
        transform[0, 0] = 2.0
    elif mutation == "shear":
        transform[0, 1] = 0.25
    elif mutation == "reflection":
        transform[0, 0] = -1.0
    else:
        transform[3, 0] = 0.1
    frame = _frame(transform)

    with pytest.raises(ValueError, match="rigid optical-to-world"):
        project_pixels(frame, [[1, 2]])


def test_depth_projection_accepts_valid_rigid_extrinsics():
    transform = np.eye(4)
    transform[:3, :3] = [[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]]
    transform[:3, 3] = [0.1, 0.2, 0.3]
    result = project_pixels(_frame(transform), [[1, 2]])

    assert result["points_xyz"] == [[0.1, 1.2, 1.3]]


def test_depth_projection_rejects_noncanonical_intrinsic_bottom_row():
    transform = np.eye(4)
    intrinsic = np.array([[1.0, 0.0, 1.0], [0.0, 1.0, 1.0], [0.1, 0.0, 1.0]])

    with pytest.raises(ValueError, match="pinhole camera intrinsic"):
        project_pixels(_frame(transform, intrinsic), [[1, 2]])


def test_depth_projection_rejects_singular_intrinsics():
    transform = np.eye(4)
    intrinsic = np.array([[1.0, 1.0, 1.0], [1.0, 1.0, 1.0], [0.0, 0.0, 1.0]])

    with pytest.raises(ValueError, match="pinhole camera intrinsic"):
        project_pixels(_frame(transform, intrinsic), [[1, 2]])


def test_depth_projection_accounts_for_intrinsic_skew():
    transform = np.eye(4)
    intrinsic = np.array([[2.0, 0.5, 1.0], [0.0, 2.0, 1.0], [0.0, 0.0, 1.0]])

    result = project_pixels(_frame(transform, intrinsic), [[2, 2]])

    assert result["points_xyz"] == [[0.375, 0.5, 1.0]]


def test_mask_projection_uses_the_same_rigid_extrinsic_validation():
    transform = np.eye(4)
    transform[0, 0] = 2.0

    with pytest.raises(ValueError, match="rigid optical-to-world"):
        project_mask(_frame(transform), [[False, False, False],
                                         [False, False, True],
                                         [False, False, False]])
