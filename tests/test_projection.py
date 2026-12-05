"""Independent pinhole, raster boundary, global-index and z-buffer checks."""

from math import floor, isfinite

import numpy as np
import pytest

from si3d.core.errors import DataValidationError
from si3d.core.models import CameraIntrinsics, DataSource, ProjectionResult, RigidTransform, SpatialData
from si3d.transforms import backproject_rgbd, project_to_image


def camera(width=3, height=3, matrix=None):
    return CameraIntrinsics(width, height, np.eye(3) if matrix is None else np.array(matrix), "PINHOLE", "synthetic")


def cloud(points, **overrides):
    fields = dict(source=DataSource("synthetic"), coordinate_frame="source", unit="m", points=np.asarray(points, dtype=float))
    fields.update(overrides)
    return SpatialData(**fields)


def identity():
    return RigidTransform(np.eye(4), "source", "camera", "m", "Explicit synthetic identity with frame mapping")


@pytest.mark.parametrize("chunk_size", [1, 2, 3, 200_000])
def test_zbuffer_exact_ties_and_original_indices_survive_chunking(chunk_size):
    data = cloud([[0, 0, 3], [0, 0, 1], [0, 0, 2], [0, 0, 1], [1, 0, 1]])
    result = project_to_image(data, camera(), identity(), chunk_size=chunk_size)
    assert result.depth_m[0, 0] == 1 and result.point_indices[0, 0] == 1
    assert result.depth_m[0, 1] == 1 and result.point_indices[0, 1] == 4
    assert result.valid_mask.sum() == 2
    assert result.metadata["stats"]["raster_candidates"] == 5
    assert result.metadata["stats"]["zbuffer_discarded_points"] == 3
    assert np.isnan(result.depth_m[1:]).all()
    assert (result.point_indices[1:] == -1).all()


def test_nonfinite_masked_behind_zero_and_outside_points_do_not_change_original_ids():
    data = cloud(
        [[np.nan, 0, 1], [10, 0, 1], [0, 0, 2], [0, 0, 1], [0, 0, 0.1], [0, 0, -1], [0, 0, 0], [np.inf, 0, 1]],
        valid_mask=np.array([False, True, True, True, False, True, False, False]),
    )
    result = project_to_image(data, camera(), identity(), chunk_size=2)
    assert result.point_indices[0, 0] == 3 and result.depth_m[0, 0] == 1
    stats = result.metadata["stats"]
    assert stats["nonfinite_input_points"] == 2
    assert stats["masked_points"] == 2
    assert stats["nonpositive_camera_z_points"] == 1
    assert stats["outside_image_points"] == 1
    assert stats["raster_candidates"] == 2


@pytest.mark.parametrize("u,v,expected", [
    (-0.5, 0, (0, 0)), (-0.499, 0, (0, 0)), (-0.501, 0, None),
    (0.5, 0, (0, 1)), (1.5, 0, (0, 2)), (2.499, 0, (0, 2)), (2.5, 0, None),
    (0, -0.5, (0, 0)), (0, -0.501, None), (0, 1.5, (2, 0)), (0, 2.5, None),
])
def test_floor_plus_half_and_continuous_image_domain(u, v, expected):
    result = project_to_image(cloud([[u, v, 1]]), camera(), identity())
    if expected is None:
        assert not result.valid_mask.any()
    else:
        assert result.valid_mask.sum() == 1
        assert result.point_indices[expected] == 0


def test_points_are_transformed_before_testing_camera_depth_and_projection():
    matrix = np.array([[0, -1, 0, 1], [1, 0, 0, 2], [0, 0, 1, 3], [0, 0, 0, 1]], dtype=float)
    transform = RigidTransform(matrix, "source", "camera", "m", "Synthetic known transform")
    result = project_to_image(cloud([[1, 0, 0]]), camera(7, 7, [[3, 0, 2], [0, 3, 2], [0, 0, 1]]), transform)
    assert result.depth_m[5, 3] == 3 and result.point_indices[5, 3] == 0
    matrix = np.eye(4)
    matrix[2, 3] = 3
    result = project_to_image(cloud([[0, 0, -2]]), camera(), RigidTransform(matrix, "source", "camera", "m", "Move in front"))
    assert result.depth_m[0, 0] == 1


def test_nonfinite_projected_pixels_are_excluded_before_integer_conversion():
    result = project_to_image(cloud([[1e308, 0, 1e-308]]), camera(), identity())
    assert not result.valid_mask.any()
    assert result.metadata["stats"]["nonfinite_pixel_points"] == 1


def test_nonfinite_transformed_coordinates_are_excluded():
    angle = np.pi / 4
    matrix = np.eye(4)
    matrix[:2, :2] = [[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]]
    transform = RigidTransform(matrix, "source", "camera", "m", "Synthetic rotation with extreme coordinates")
    result = project_to_image(cloud([[1.7e308, 1.7e308, 1]]), camera(), transform)
    assert not result.valid_mask.any()
    assert result.metadata["stats"]["nonfinite_camera_points"] == 1


def test_zbuffer_uses_camera_z_instead_of_euclidean_range():
    # Both rasterize to (0,0). The second has smaller Z but larger Euclidean range.
    result = project_to_image(cloud([[0, 0, 1.1], [0.49, 0.49, 1]]), camera(), identity(), chunk_size=1)
    assert result.depth_m[0, 0] == 1 and result.point_indices[0, 0] == 1


def test_empty_input_and_all_invalid_input_return_missing_rasters():
    for points in (np.empty((0, 3)), [[0, 0, 0], [0, 0, -1], [np.inf, 0, 1]]):
        result = project_to_image(cloud(points), camera(), identity())
        assert result.depth_m.dtype == np.float64 and result.point_indices.dtype == np.int64
        assert np.isnan(result.depth_m).all() and not result.valid_mask.any()
        assert (result.point_indices == -1).all()


def test_rgbd_backprojection_round_trip_and_millimetre_metre_equivalence():
    k = camera(640, 480, [[500, 0, 320], [0, 500, 240], [0, 0, 1]])
    depth = np.zeros((480, 640), dtype=np.uint16)
    depth[290, 420] = 2000
    outputs = []
    for raw, scale in ((depth, 0.001), (depth.astype(float) * 0.001, 1.0)):
        frame = SpatialData(source=DataSource("synthetic"), coordinate_frame="source", unit="m", depth=raw,
                            depth_to_m=scale, depth_semantics="z", valid_mask=raw > 0, intrinsics=k)
        points = backproject_rgbd(frame)
        np.testing.assert_allclose(points.points, [[0.4, 0.2, 2]], rtol=0, atol=1e-12)
        result = project_to_image(points, k, identity())
        assert result.valid_mask[290, 420] and result.valid_mask.sum() == 1
        assert result.depth_m[290, 420] == 2 and result.point_indices[290, 420] == 0
        outputs.append(result)
    np.testing.assert_array_equal(outputs[0].depth_m, outputs[1].depth_m)


def test_random_points_agree_with_a_scalar_reference_zbuffer():
    rng = np.random.default_rng(12)
    points = rng.uniform([-3, -2, -1], [3, 2, 4], size=(300, 3))
    points = np.vstack([points, points[:10], [[np.nan, 0, 1], [0, 0, 0]]])
    k = camera(7, 5, [[2, 0, 3], [0, 3, 2], [0, 0, 1]])
    expected_depth = np.full((5, 7), np.nan)
    expected_indices = np.full((5, 7), -1, dtype=np.int64)
    for index, (x, y, z) in enumerate(points):
        if not all(isfinite(value) for value in (x, y, z)) or z <= 0:
            continue
        u, v = 2 * x / z + 3, 3 * y / z + 2
        if not (-0.5 <= u < 6.5 and -0.5 <= v < 4.5):
            continue
        column, row = floor(u + 0.5), floor(v + 0.5)
        if np.isnan(expected_depth[row, column]) or z < expected_depth[row, column]:
            expected_depth[row, column], expected_indices[row, column] = z, index
    for chunk_size in (1, 17, 200_000):
        actual = project_to_image(cloud(points), k, identity(), chunk_size=chunk_size)
        np.testing.assert_array_equal(actual.point_indices, expected_indices)
        np.testing.assert_allclose(actual.depth_m, expected_depth, rtol=0, atol=1e-12, equal_nan=True)


@pytest.mark.parametrize("chunk_size", [0, -1, True, 1.5, np.nan])
def test_bad_chunk_size_fails(chunk_size):
    with pytest.raises(DataValidationError, match="chunk_size"):
        project_to_image(cloud([[0, 0, 1]]), camera(), identity(), chunk_size=chunk_size)


def test_frame_units_calibration_and_missing_geometry_are_checked():
    data = cloud([[0, 0, 1]])
    transform = identity()
    transform.source_frame = "wrong"
    with pytest.raises(DataValidationError, match="frame mismatch"):
        project_to_image(data, camera(), transform)
    data.unit = "mm"
    with pytest.raises(DataValidationError, match="metres"):
        project_to_image(data, camera(), identity())
    k = camera()
    k.matrix[0, 1] = 0.1
    with pytest.raises(DataValidationError, match="skew"):
        project_to_image(cloud([[0, 0, 1]]), k, identity())
    depth_only = SpatialData(source=DataSource("synthetic"), coordinate_frame="source", unit="m",
                             depth=np.ones((1, 1)), depth_to_m=1, depth_semantics="z")
    with pytest.raises(DataValidationError, match="requires points"):
        project_to_image(depth_only, camera(), identity())


@pytest.mark.parametrize("depth,mask,indices", [
    ([[0.0]], [[True]], [[0]]), ([[np.inf]], [[True]], [[0]]),
    ([[0.0]], [[False]], [[-1]]), ([[np.nan]], [[False]], [[0]]),
    ([[1.0]], [[True]], [[-1]]),
])
def test_projection_result_rejects_inconsistent_missing_value_conventions(depth, mask, indices):
    with pytest.raises(DataValidationError):
        ProjectionResult(np.array(depth), np.array(mask), np.array(indices), "camera")
