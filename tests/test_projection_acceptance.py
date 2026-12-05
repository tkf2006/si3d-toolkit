"""W2 hand-calculation acceptance: backprojection and z-buffer enabled."""

import numpy as np
import pytest

from si3d.core.models import CameraIntrinsics, DataSource, RigidTransform, SpatialData
from si3d.transforms import backproject_rgbd, project_to_image

pytestmark = pytest.mark.acceptance


def test_backprojection_matches_hand_calculation():
    depth = np.zeros((480, 640), dtype=np.uint16)
    depth[290, 420] = 2000
    camera = CameraIntrinsics(640, 480, np.array([[500, 0, 320], [0, 500, 240], [0, 0, 1]]), "PINHOLE", "synthetic")
    frame = SpatialData(
        source=DataSource("synthetic", "pinhole", "unit_test", "0"),
        coordinate_frame="camera", unit="m", depth=depth,
        depth_to_m=0.001, depth_semantics="z", intrinsics=camera,
    )
    cloud = backproject_rgbd(frame)
    np.testing.assert_allclose(cloud.points, [[0.4, 0.2, 2.0]], atol=1e-9)
    np.testing.assert_array_equal(cloud.metadata["pixel_uv"], [[420, 290]])
    assert cloud.metadata["pixel_to_point"][290, 420] == 0


def test_z_buffer_keeps_nearest_valid_point():
    camera = CameraIntrinsics(3, 3, np.array([[1, 0, 1], [0, 1, 1], [0, 0, 1]]), "PINHOLE", "synthetic")
    data = SpatialData(
        source=DataSource("synthetic", "points", "unit_test", "0"),
        coordinate_frame="camera", unit="m",
        points=np.array([[0, 0, 2], [0, 0, 1], [0, 0, -1], [10, 0, 1]], dtype=float),
    )
    identity = RigidTransform(np.eye(4), "camera", "camera", "m", "explicit synthetic identity")
    result = project_to_image(data, camera, identity)
    assert result.depth_m[1, 1] == 1
    assert result.point_indices[1, 1] == 1
    assert result.valid_mask.sum() == 1
