"""Independent checks for units, pixel correspondence and RGB-D input boundaries."""

from copy import deepcopy

import numpy as np
import pytest

from si3d.core.errors import DataValidationError
from si3d.core.models import CameraIntrinsics, DataSource, SpatialData
from si3d.transforms import backproject_rgbd


def make_frame(depth=None, **overrides):
    depth = np.asarray(
        [[1000, 0, 2000], [1500, 3000, 4000]] if depth is None else depth
    )
    height, width = depth.shape
    fields = {
        "source": DataSource("synthetic", "pinhole", "unit_test", "0"),
        "coordinate_frame": "camera_0",
        "unit": "m",
        "depth": depth,
        "depth_to_m": 0.001,
        "depth_semantics": "z",
        "intrinsics": CameraIntrinsics(
            width, height, np.array([[500, 0, 1], [0, 400, 0.5], [0, 0, 1]]),
            "PINHOLE", "Explicit synthetic calibration",
        ),
        "color_image": np.arange(height * width * 3, dtype=np.uint8).reshape(height, width, 3),
        "rgb_depth_registered": True,
        "metadata": {"depth_invalid_values": [0], "registration_basis": "synthetic paired pixels"},
    }
    fields.update(overrides)
    return SpatialData(**fields)


def test_unequal_focal_lengths_and_principal_point_match_known_coordinates():
    cloud = backproject_rgbd(make_frame())
    np.testing.assert_allclose(cloud.points[:3], [
        [-0.002, -0.00125, 1.0],
        [0.004, -0.0025, 2.0],
        [-0.003, 0.001875, 1.5],
    ], rtol=0, atol=1e-12)
    assert cloud.points.dtype == np.float64
    assert cloud.coordinate_frame == "camera_0" and cloud.unit == "m"


def test_bidirectional_pixel_maps_and_rgb_are_in_the_same_order():
    frame = make_frame()
    cloud = backproject_rgbd(frame)
    expected_uv = np.array([[0, 0], [2, 0], [0, 1], [1, 1], [2, 1]])
    np.testing.assert_array_equal(cloud.metadata["pixel_uv"], expected_uv)
    np.testing.assert_array_equal(cloud.metadata["pixel_to_point"], [[0, -1, 1], [2, 3, 4]])
    expected_rgb = frame.color_image[expected_uv[:, 1], expected_uv[:, 0]] / 255.0
    np.testing.assert_array_equal(cloud.point_colors, expected_rgb)
    assert int(cloud.valid_mask.sum()) == len(cloud.points) == 5


def test_invalid_depth_and_only_explicitly_declared_special_codes_are_filtered():
    frame = make_frame(
        [[0, -1, np.nan, np.inf], [1000, 65535, 2000, -np.inf]],
        metadata={"depth_invalid_values": [0, 65535]},
    )
    cloud = backproject_rgbd(frame)
    np.testing.assert_array_equal(cloud.metadata["pixel_uv"], [[0, 1], [2, 1]])
    np.testing.assert_allclose(cloud.points[:, 2], [1.0, 2.0])
    # 65535 is not a universal invalid code; retain it when the source does not declare it.
    high = backproject_rgbd(make_frame([[65535]]))
    np.testing.assert_allclose(high.points[:, 2], [65.535])


def test_reader_mask_is_combined_with_an_inclusive_depth_limit():
    frame = make_frame(valid_mask=np.array([[True, False, True], [False, True, True]]))
    cloud = backproject_rgbd(frame, max_depth_m=2.0)
    np.testing.assert_array_equal(cloud.metadata["pixel_uv"], [[0, 0], [2, 0]])
    np.testing.assert_array_equal(cloud.valid_mask, [[True, False, True], [False, False, False]])
    np.testing.assert_array_equal(cloud.metadata["pixel_to_point"], [[0, -1, 1], [-1, -1, -1]])


def test_millimetre_and_metre_inputs_generate_the_same_geometry():
    millimetres = make_frame()
    metres = make_frame(millimetres.depth.astype(float) * 0.001, depth_to_m=1.0)
    np.testing.assert_allclose(
        backproject_rgbd(millimetres).points, backproject_rgbd(metres).points, rtol=0, atol=1e-12
    )


def test_input_arrays_and_nested_provenance_remain_independent():
    frame = make_frame(np.array([[1000, 0, 2000]], dtype=np.uint16))
    original = deepcopy(frame)
    cloud = backproject_rgbd(frame)
    assert frame.points is None
    np.testing.assert_array_equal(frame.depth, original.depth)
    assert frame.depth.dtype == np.uint16
    assert "pixel_uv" not in frame.metadata
    assert cloud.source == frame.source and cloud.source is not frame.source
    assert cloud.metadata["registration_basis"] == "synthetic paired pixels"
    cloud.depth[0, 0] = 42
    cloud.metadata["depth_invalid_values"].append(99)
    assert frame.depth[0, 0] == 1000
    assert frame.metadata["depth_invalid_values"] == [0]


def test_all_invalid_input_has_empty_but_well_shaped_results():
    cloud = backproject_rgbd(make_frame([[0, 0]]))
    assert cloud.points.shape == cloud.point_colors.shape == (0, 3)
    assert cloud.metadata["pixel_uv"].shape == (0, 2)
    assert not cloud.valid_mask.any()
    np.testing.assert_array_equal(cloud.metadata["pixel_to_point"], [[-1, -1]])


def test_depth_only_input_is_supported():
    cloud = backproject_rgbd(make_frame(color_image=None, rgb_depth_registered=None))
    assert len(cloud.points) == 5
    assert cloud.point_colors is None


@pytest.mark.parametrize("value", [0, -1, np.nan, np.inf, True, np.bool_(True), "2", [2], 2j])
def test_bad_max_depth_is_rejected(value):
    with pytest.raises(DataValidationError, match="max_depth_m"):
        backproject_rgbd(make_frame(), max_depth_m=value)


@pytest.mark.parametrize("registered", [None, False])
def test_rgb_requires_verified_registration(registered):
    with pytest.raises(DataValidationError, match="registration"):
        backproject_rgbd(make_frame(rgb_depth_registered=registered))


def test_range_missing_calibration_and_unsupported_rgb_encoding_are_rejected():
    with pytest.raises(DataValidationError, match="Z depth"):
        backproject_rgbd(make_frame(depth_semantics="range"))
    with pytest.raises(DataValidationError, match="intrinsics"):
        backproject_rgbd(make_frame(intrinsics=None))
    frame = make_frame()
    frame.color_image = frame.color_image.astype(float) / 255.0
    with pytest.raises(DataValidationError, match="uint8 RGB"):
        backproject_rgbd(frame)


def test_old_point_attributes_are_not_attached_to_new_depth_points():
    frame = make_frame(points=np.ones((2, 3)), normals=np.ones((2, 3)), intensity=np.ones(2))
    cloud = backproject_rgbd(frame)
    assert len(cloud.points) == 5
    assert cloud.normals is None and cloud.intensity is None
    assert frame.normals.shape == (2, 3) and frame.intensity.shape == (2,)
