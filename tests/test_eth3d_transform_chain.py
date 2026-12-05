"""Check the local/global branch against an independent synthetic coordinate chain."""

from copy import deepcopy

import numpy as np
import pytest

from si3d.core.errors import DataValidationError
from si3d.core.models import DataSource, RigidTransform, SpatialData
from si3d.transforms import compose_transform_chain, eth3d_camera_chain, invert_transform, transform_points


def sample(space="scan_local"):
    scan_matrix = np.eye(4)
    scan_matrix[:3, 3] = [0.1, 0.2, 0.3]
    camera_matrix = np.array([[0, -1, 0, 0.4], [1, 0, 0, 0.5], [0, 0, 1, 0.6], [0, 0, 0, 1]])
    return SpatialData(
        source=DataSource("eth3d", "synthetic", "unit_test", "1"),
        coordinate_frame="scan" if space == "scan_local" else "world", unit="m",
        points=np.array([[1, 2, 3]] if space == "scan_local" else [[1.1, 2.2, 3.3]]),
        transforms=[
            RigidTransform(scan_matrix, "scan", "world", "m", "synthetic MLMatrix44"),
            RigidTransform(camera_matrix, "world", "camera1", "m", "synthetic images.txt world-to-camera"),
        ],
        metadata={
            "point_cloud_coordinate_space": space, "scan_frame": "scan", "world_frame": "world",
            "image_frame": "camera1", "scan_alignment_applied": space == "world",
            "extrinsic_direction": "world_to_camera", "quaternion_order": ["qw", "qx", "qy", "qz"],
        },
    )


def test_local_scan_requires_both_steps_in_the_correct_order():
    data = sample()
    steps = eth3d_camera_chain(data)
    assert [(item.source_frame, item.target_frame) for item in steps] == [("scan", "world"), ("world", "camera1")]
    combined = compose_transform_chain(steps)
    result = transform_points(data.points, combined, source_frame="scan", unit="m")
    np.testing.assert_allclose(result, [[-1.8, 1.6, 3.9]], rtol=0, atol=1e-12)
    assert data.metadata["scan_alignment_applied"] is False
    steps[0].matrix[0, 3] = 99
    assert data.transforms[0].matrix[0, 3] == 0.1


def test_already_global_cloud_does_not_apply_scan_alignment_twice():
    data = sample("world")
    steps = eth3d_camera_chain(data)
    assert len(steps) == 1 and steps[0].source_frame == "world"
    result = transform_points(data.points, compose_transform_chain(steps), source_frame="world", unit="m")
    np.testing.assert_allclose(result, [[-1.8, 1.6, 3.9]], rtol=0, atol=1e-12)


def test_camera_center_is_negative_rotated_translation_not_extrinsic_translation():
    camera_from_world = sample().transforms[-1]
    center = invert_transform(camera_from_world).matrix[:3, 3]
    np.testing.assert_allclose(center, [-0.5, 0.4, -0.6], rtol=0, atol=1e-12)
    np.testing.assert_allclose(
        transform_points(center, camera_from_world, source_frame="world", unit="m"), [0, 0, 0], atol=1e-12
    )


@pytest.mark.parametrize("key,value", [
    ("point_cloud_coordinate_space", None), ("quaternion_order", ["qx", "qy", "qz", "qw"]),
    ("extrinsic_direction", "camera_to_world"), ("scan_alignment_applied", True),
    ("scan_frame", "wrong_scan"), ("world_frame", None), ("image_frame", "scan"),
])
def test_inconsistent_coordinate_declarations_fail(key, value):
    data = sample()
    data.metadata[key] = value
    with pytest.raises(DataValidationError):
        eth3d_camera_chain(data)


def test_missing_duplicate_and_reverse_calibrations_fail_instead_of_guessing():
    data = sample()
    data.transforms.pop()
    with pytest.raises(DataValidationError, match="exactly one"):
        eth3d_camera_chain(data)
    data = sample()
    data.transforms.append(deepcopy(data.transforms[-1]))
    with pytest.raises(DataValidationError, match="exactly one"):
        eth3d_camera_chain(data)
    data = sample()
    data.transforms[-1] = invert_transform(data.transforms[-1])
    with pytest.raises(DataValidationError, match="exactly one"):
        eth3d_camera_chain(data)
