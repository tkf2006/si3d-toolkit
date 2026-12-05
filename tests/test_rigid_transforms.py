"""Known rigid motions, frame/unit boundaries, attributes and RGB-D detachment."""

from copy import deepcopy

import numpy as np
import pytest

from si3d.core.errors import DataValidationError
from si3d.core.models import CameraIntrinsics, DataSource, RigidTransform, SpatialData
from si3d.transforms import (
    backproject_rgbd, compose_transform_chain, compose_transforms, invert_transform,
    transform_point_cloud, transform_points,
)


def motion(source="a", target="b"):
    matrix = np.array([[0, -1, 0, 1], [1, 0, 0, 2], [0, 0, 1, 3], [0, 0, 0, 1]], dtype=float)
    return RigidTransform(matrix, source, target, "m", "Synthetic +90 Z and [1,2,3] m")


def cloud(**overrides):
    fields = dict(
        source=DataSource("synthetic"), coordinate_frame="a", unit="m",
        points=np.array([[1, 0, 0], [0, 0, 1]], dtype=float),
    )
    fields.update(overrides)
    return SpatialData(**fields)


def test_single_point_and_cloud_match_independent_hand_calculation():
    transform = motion()
    one = transform_points([1, 0, 0], transform, source_frame="a", unit="m")
    many = transform_points([[1, 0, 0], [0, 0, 1]], transform, source_frame="a", unit="m")
    assert one.shape == (3,) and many.shape == (2, 3)
    np.testing.assert_array_equal(one, [1, 3, 3])
    np.testing.assert_array_equal(many, [[1, 3, 3], [1, 2, 4]])


def test_empty_point_array_remains_well_shaped():
    result = transform_points(np.empty((0, 3)), motion(), source_frame="a", unit="m")
    assert result.shape == (0, 3) and result.dtype == np.float64


def test_large_cloud_uses_all_rows_across_chunk_boundaries():
    points = np.zeros((200_003, 3), dtype=np.float32)
    points[-1] = [1, 0, 0]
    output = transform_points(points, motion(), source_frame="a", unit="m")
    assert len(output) == len(points)
    np.testing.assert_array_equal(output[199_999:200_001], [[1, 2, 3], [1, 2, 3]])
    np.testing.assert_array_equal(output[-1], [1, 3, 3])
    np.testing.assert_array_equal(points[-1], [1, 0, 0])


def test_inverse_swaps_frames_and_uses_rotated_negative_translation():
    transform = motion()
    inverse = invert_transform(transform)
    assert (inverse.source_frame, inverse.target_frame) == ("b", "a")
    np.testing.assert_array_equal(inverse.matrix[:3, 3], [-2, 1, -3])
    np.testing.assert_allclose(inverse.matrix @ transform.matrix, np.eye(4), atol=1e-12)
    restored = transform_points([1, 3, 3], inverse, source_frame="b", unit="m")
    np.testing.assert_array_equal(restored, [1, 0, 0])


def test_composition_applies_first_then_second_and_rotation_translation_do_not_commute():
    rotation = np.eye(4)
    rotation[:3, :3] = motion().matrix[:3, :3]
    translation = np.eye(4)
    translation[:3, 3] = [1, 2, 3]
    first = RigidTransform(rotation, "a", "middle", "m", "synthetic rotation")
    second = RigidTransform(translation, "middle", "b", "m", "synthetic translation")
    combined = compose_transforms(first, second)
    np.testing.assert_array_equal(combined.matrix, motion().matrix)
    np.testing.assert_array_equal(
        transform_points([1, 0, 0], combined, source_frame="a", unit="m"), [1, 3, 3]
    )
    reversed_motion = RigidTransform(rotation @ translation, "a", "b", "m", "translation then rotation")
    np.testing.assert_array_equal(
        transform_points([1, 0, 0], reversed_motion, source_frame="a", unit="m"), [-2, 2, 3]
    )


def test_multi_step_chain_and_empty_chain_boundary():
    first, second, third = motion("a", "b"), motion("b", "c"), motion("c", "d")
    total = compose_transform_chain([first, second, third])
    points = np.array([[1, 0, 0]], dtype=float)
    sequential = points
    for item in (first, second, third):
        sequential = transform_points(sequential, item, source_frame=item.source_frame, unit="m")
    np.testing.assert_allclose(transform_points(points, total, source_frame="a", unit="m"), sequential)
    assert (total.source_frame, total.target_frame) == ("a", "d")
    one = compose_transform_chain([first])
    one.matrix[0, 3] = 99
    assert first.matrix[0, 3] == 1
    with pytest.raises(DataValidationError, match="at least one"):
        compose_transform_chain([])
    with pytest.raises(DataValidationError, match="frame mismatch"):
        compose_transforms(second, first)


@pytest.mark.parametrize("points", [np.zeros((3, 1)), [1, 2], [[1, 2]], [True, False, True], [1j, 0, 0], [np.nan, 0, 0], [np.inf, 0, 0]])
def test_bad_single_point_shapes_types_and_values_are_rejected(points):
    with pytest.raises(DataValidationError):
        transform_points(points, motion(), source_frame="a", unit="m")


def test_units_and_source_frames_are_explicit_and_checked_again_on_use():
    with pytest.raises(DataValidationError, match="frame mismatch"):
        transform_points([1, 0, 0], motion(), source_frame="wrong", unit="m")
    with pytest.raises(DataValidationError, match="metres"):
        transform_points([1000, 0, 0], motion(), source_frame="a", unit="mm")
    transform = motion()
    transform.unit = "mm"
    with pytest.raises(DataValidationError, match="metres"):
        invert_transform(transform)
    data = cloud()
    data.unit = "mm"
    with pytest.raises(DataValidationError, match="metres"):
        transform_point_cloud(data, motion())


@pytest.mark.parametrize("bad_matrix", [
    np.eye(3), np.diag([2, 1, 1, 1]), np.diag([-1, 1, 1, 1]),
    np.array([[1, 0, 0, np.nan], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]),
    np.diag([1, 1, 1, 2]),
])
def test_mutated_nonrigid_or_malformed_matrices_are_rejected(bad_matrix):
    transform = motion()
    transform.matrix = bad_matrix
    with pytest.raises(DataValidationError):
        transform_points([1, 0, 0], transform, source_frame="a", unit="m")


def test_cloud_attributes_frames_history_and_original_buffers_are_preserved():
    data = cloud(
        point_colors=np.array([[1, 0, 0], [0, 0, 1]], dtype=float),
        normals=np.array([[1, 0, 0], [0, 0, 1]], dtype=float),
        intensity=np.array([5, 9]), confidence=np.array([0.8, 0.5]),
        valid_mask=np.array([True, False]),
    )
    original = deepcopy(data)
    moved = transform_point_cloud(data, motion())
    np.testing.assert_array_equal(moved.points, [[1, 3, 3], [1, 2, 4]])
    np.testing.assert_array_equal(moved.normals, [[0, 1, 0], [0, 0, 1]])
    for name in ("point_colors", "intensity", "confidence", "valid_mask"):
        np.testing.assert_array_equal(getattr(moved, name), getattr(data, name))
    assert moved.coordinate_frame == "b" and moved.transforms[-1].target_frame == "b"
    assert moved.metadata["transform_history"][0]["source_frame"] == "a"
    assert "transform_history" not in data.metadata
    moved.points[0, 0] = 99
    moved.point_colors[0, 0] = 0
    np.testing.assert_array_equal(data.points, original.points)
    np.testing.assert_array_equal(data.point_colors, original.point_colors)


def test_invalid_rows_keep_indices_and_are_marked_invalid():
    data = cloud(points=np.array([[1, 0, 0], [np.nan, 2, 3], [np.inf, 0, 1]]))
    moved = transform_point_cloud(data, motion())
    assert moved.points.shape == (3, 3)
    np.testing.assert_array_equal(moved.points[0], [1, 3, 3])
    assert np.isnan(moved.points[1:]).all()
    np.testing.assert_array_equal(moved.valid_mask, [True, False, False])


def test_registered_rgbd_depth_stays_in_original_camera_and_confidence_becomes_per_point():
    frame = SpatialData(
        source=DataSource("synthetic"), coordinate_frame="a", unit="m",
        depth=np.array([[1000, 2000]], dtype=np.uint16), depth_to_m=0.001, depth_semantics="z",
        color_image=np.array([[[255, 0, 0], [0, 0, 255]]], dtype=np.uint8),
        gray_image=np.array([[10, 20]]), rgb_depth_registered=True,
        confidence=np.array([[0.8, 0.6]]),
        intrinsics=CameraIntrinsics(2, 1, np.eye(3), "PINHOLE", "synthetic"),
        metadata={"image_frame": "a", "gray_depth_registered": True},
    )
    source = backproject_rgbd(frame)
    moved = transform_point_cloud(source, motion())
    assert moved.coordinate_frame == "b" and moved.depth is None
    assert moved.depth_to_m is None and moved.depth_semantics is None
    assert moved.rgb_depth_registered is None
    assert moved.metadata["image_frame"] == moved.metadata["intrinsics_frame"] == "a"
    assert moved.metadata["detached_depth_context"]["coordinate_frame"] == "a"
    assert moved.metadata["gray_depth_registered"] is None
    np.testing.assert_array_equal(moved.valid_mask, [True, True])
    np.testing.assert_array_equal(moved.confidence, [0.8, 0.6])
    np.testing.assert_array_equal(moved.metadata["pixel_uv"], [[0, 0], [1, 0]])
    np.testing.assert_array_equal(source.depth, [[1000, 2000]])
    assert source.rgb_depth_registered is True


def test_depth_mask_without_correspondence_cannot_be_silently_attached_to_points():
    data = cloud(depth=np.array([[1000]]), depth_to_m=0.001, depth_semantics="z", valid_mask=np.array([[True]]))
    with pytest.raises(DataValidationError, match="pixel_uv"):
        transform_point_cloud(data, motion())


def test_cloud_source_mismatch_and_depth_only_input_fail_explicitly():
    with pytest.raises(DataValidationError, match="frame mismatch"):
        transform_point_cloud(cloud(), motion("different_source", "b"))
    depth_only = SpatialData(
        source=DataSource("synthetic"), coordinate_frame="a", unit="m",
        depth=np.array([[1000]]), depth_to_m=0.001, depth_semantics="z",
    )
    with pytest.raises(DataValidationError, match="backproject"):
        transform_point_cloud(depth_only, motion())


def test_available_calibration_is_distinct_from_executed_history():
    transform = motion()
    data = cloud(transforms=[deepcopy(transform)])
    moved = transform_point_cloud(data, transform)
    assert len(moved.transforms) == 1  # the existing calibration is not duplicated
    assert len(moved.metadata["transform_history"]) == 1
    recovered = transform_point_cloud(moved, invert_transform(transform))
    assert len(recovered.metadata["transform_history"]) == 2
    np.testing.assert_allclose(recovered.points, data.points)
