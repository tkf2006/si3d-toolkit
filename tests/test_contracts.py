"""Creation-time validation of the v0.1 data contracts; no geometry algorithms."""

import numpy as np
import pytest

from si3d import CameraIntrinsics, DataSource, RigidTransform, SCHEMA_VERSION, SpatialData
from si3d.core.errors import DataValidationError


def make_frame(**overrides):
    fields = dict(
        source=DataSource("synthetic", "pinhole", "unit_test", "0"),
        coordinate_frame="camera", unit="m", points=np.zeros((2, 3)),
    )
    fields.update(overrides)
    return SpatialData(**fields)


def make_depth(**overrides):
    fields = dict(points=None, depth=np.array([[1000, 0], [1500, 2000]], dtype=np.uint16),
                  depth_to_m=0.001, depth_semantics="z")
    fields.update(overrides)
    return make_frame(**fields)


def camera(width=2, height=2):
    return CameraIntrinsics(width, height, np.eye(3), "PINHOLE", "synthetic calibration")


def test_raw_depth_encoding_and_scale_are_preserved():
    data = make_depth()
    assert SCHEMA_VERSION == "0.1"
    assert data.depth.dtype == np.uint16
    assert data.depth[0, 0] == 1000
    assert data.depth[0, 0] * data.depth_to_m == 1.0
    assert data.points is None
    assert data.transforms == []
    assert data.missing_fields["transforms"]
    assert data.metadata["original_depth_unit"] is None
    assert data.missing_fields["metadata.original_depth_unit"]


@pytest.mark.parametrize("scale", [None, 0, -0.001, np.nan, np.inf, True, "0.001"])
def test_raw_depth_requires_explicit_positive_numeric_scale(scale):
    with pytest.raises(DataValidationError, match="depth_to_m"):
        make_depth(depth_to_m=scale)


@pytest.mark.parametrize("semantics", [None, "unknown", "euclidean"])
def test_raw_depth_requires_explicit_semantics(semantics):
    with pytest.raises(DataValidationError, match="z or range"):
        make_depth(depth_semantics=semantics)


def test_range_semantics_is_recorded_without_conversion():
    data = make_depth(depth_semantics="range")
    assert data.depth_semantics == "range"
    assert data.depth[0, 0] == 1000


def test_missing_source_fields_are_explicit_and_caller_reasons_survive():
    source = DataSource("synthetic", sensor=None, scene="unit_test",
                        missing_fields={"sensor": "Sensor identity absent in the supplied file."})
    data = make_frame(source=source, missing_fields={"intrinsics": "No camera for these points."})
    assert source.sensor is None and source.frame_id is None
    assert data.timestamp_s is None and data.intrinsics is None
    assert data.missing_fields["source.sensor"] == source.missing_fields["sensor"]
    assert data.missing_fields["source.frame_id"]
    assert data.missing_fields["timestamp_s"]
    assert data.missing_fields["intrinsics"] == "No camera for these points."


@pytest.mark.parametrize("kwargs, message", [
    ({"points": None}, "Provide points or depth"),
    ({"unit": "mm"}, "metres"),
    ({"coordinate_frame": ""}, "Coordinate frame"),
    ({"points": np.zeros((2, 4))}, "Points"),
    ({"points": np.array([["x", "y", "z"]])}, "numeric"),
    ({"point_colors": np.zeros((1, 3))}, "Point colors"),
    ({"point_colors": np.full((2, 3), 255, dtype=np.uint8)}, "floating RGB"),
    ({"point_colors": np.full((2, 3), 1.1)}, "floating RGB"),
    ({"intensity": np.zeros((2, 1))}, "Intensity"),
    ({"normals": np.zeros((1, 3))}, "Normals"),
    ({"valid_mask": np.ones(2, dtype=np.uint8)}, "Mask"),
    ({"confidence": np.zeros(3)}, "Confidence"),
    ({"confidence": np.array([1.0, np.inf])}, "Confidence"),
    ({"timestamp_s": np.nan}, "Timestamp"),
    ({"missing_fields": {"confidence": ""}}, "Reason"),
    ({"metadata": {"original_to_m": 0}}, "original_to_m"),
])
def test_malformed_point_objects_fail_at_construction(kwargs, message):
    with pytest.raises(DataValidationError, match=message):
        make_frame(**kwargs)


def test_empty_cloud_is_a_valid_explicit_empty_geometry():
    data = make_frame(points=np.empty((0, 3)), point_colors=np.empty((0, 3)))
    assert data.points.shape == (0, 3)


def test_valid_mask_cannot_claim_invalid_geometry_is_valid():
    with pytest.raises(DataValidationError, match="Mask marks"):
        make_depth(valid_mask=np.ones((2, 2), dtype=bool))
    with pytest.raises(DataValidationError, match="Mask marks"):
        make_frame(points=np.array([[np.nan, 0, 1], [0, 0, 1]]),
                   valid_mask=np.array([True, True]))
    data = make_depth(valid_mask=np.array([[True, False], [True, True]]))
    assert not data.valid_mask[0, 1]


def test_confidence_keeps_source_scale_and_allows_missing_at_invalid_samples():
    data = make_depth(valid_mask=np.array([[True, False], [True, True]]),
                      confidence=np.array([[255.0, np.nan], [128.0, 200.0]]))
    assert data.confidence[0, 0] == 255.0
    assert np.isnan(data.confidence[0, 1])


@pytest.mark.parametrize("kwargs, message", [
    ({"depth": np.zeros((2, 2, 1))}, "Depth"),
    ({"intrinsics": camera(3, 2)}, "Depth and intrinsics"),
    ({"color_image": np.zeros((2, 2))}, "Color image"),
    ({"gray_image": np.zeros((2, 2, 1))}, "Gray image"),
    ({"valid_mask": np.ones(4, dtype=bool)}, "Mask"),
    ({"color_image": np.zeros((3, 2, 3)), "rgb_depth_registered": True}, "Registered RGB"),
    ({"gray_image": np.zeros((3, 2)), "metadata": {"gray_depth_registered": True}}, "Registered gray"),
    ({"rgb_depth_registered": True}, "requires both"),
])
def test_depth_image_and_camera_shape_constraints(kwargs, message):
    with pytest.raises(DataValidationError, match=message):
        make_depth(**kwargs)


def test_unknown_rgb_alignment_is_not_inferred_from_matching_sizes():
    data = make_depth(color_image=np.zeros((2, 2, 3), dtype=np.uint8))
    assert data.rgb_depth_registered is None
    assert "not been verified" in data.missing_fields["rgb_depth_registered"]


def test_independent_image_needs_frame_and_matching_camera_size():
    with pytest.raises(DataValidationError, match="image_frame"):
        make_frame(color_image=np.zeros((2, 2, 3)))
    with pytest.raises(DataValidationError, match="Image and intrinsics"):
        make_frame(color_image=np.zeros((2, 2, 3)), intrinsics=camera(3, 2),
                   metadata={"image_frame": "separate_camera"})


def test_combined_geometry_masks_explicitly_follow_depth():
    data = make_depth(points=np.zeros((3, 3)), point_colors=np.zeros((3, 3)),
                      valid_mask=np.array([[True, False], [True, True]]))
    assert data.points.shape == (3, 3)
    assert data.valid_mask.shape == (2, 2)


@pytest.mark.parametrize("kwargs, message", [
    ({"width": 2.5}, "positive integer"),
    ({"height": True}, "positive integer"),
    ({"matrix": np.diag([0.0, 1.0, 1.0])}, "Focal"),
    ({"matrix": np.eye(4)}, "3x3"),
    ({"model": "OPENCV"}, "PINHOLE"),
    ({"distortion": np.array([0.01])}, "Undistort"),
])
def test_bad_intrinsics_fail_at_construction(kwargs, message):
    fields = dict(width=2, height=2, matrix=np.eye(3), model="PINHOLE", source="synthetic")
    fields.update(kwargs)
    with pytest.raises(DataValidationError, match=message):
        CameraIntrinsics(**fields)


def test_rigid_transform_checks_rotation_direction_and_units():
    transform = RigidTransform(np.eye(4), "source", "target", "m", "synthetic identity")
    assert transform.source_frame == "source" and transform.target_frame == "target"
    reflection = np.eye(4)
    reflection[0, 0] = -1
    with pytest.raises(DataValidationError, match="determinant"):
        RigidTransform(reflection, "a", "b", "m", "synthetic reflection")
    with pytest.raises(DataValidationError, match="metres"):
        RigidTransform(np.eye(4), "a", "b", "mm", "wrong unit")
    with pytest.raises(DataValidationError, match="provenance"):
        RigidTransform(np.eye(4), "a", "b", "m", "")


def test_nested_object_mutations_are_caught_on_revalidation():
    data = make_depth(intrinsics=camera())
    data.intrinsics.matrix[0, 0] = -1.0
    with pytest.raises(DataValidationError, match="Focal"):
        data.validate()


def test_optional_dicts_and_lists_are_not_shared_between_instances():
    first, second = make_frame(), make_frame()
    first.metadata["example"] = "first"
    first.missing_fields["custom"] = "Only on first object."
    first.transforms.append(RigidTransform(np.eye(4), "a", "b", "m", "synthetic"))
    assert "example" not in second.metadata and "custom" not in second.missing_fields
    assert second.transforms == []
