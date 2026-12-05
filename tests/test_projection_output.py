"""Check independent laser colors, alpha blending and lossless depth archives."""

import numpy as np
from PIL import Image
import pytest

from si3d.core.errors import DataValidationError
from si3d.core.models import ProjectionResult
from si3d.visualization import (
    colorize_depth, make_projection_overlay, projected_rgb_image,
    save_projection_outputs, save_projection_overlay,
)


@pytest.fixture
def projection():
    depth = np.array([[np.nan, 1.23456789012345], [2.0, np.nan]], dtype=np.float64)
    return ProjectionResult(depth, np.isfinite(depth), np.array([[-1, 2], [0, -1]], dtype=np.int64), "camera")


@pytest.fixture
def colors():
    return np.array([[1, 0, 0], [0, 0, 1], [0, 1, 0]], dtype=float)


def test_projected_colors_use_winning_original_indices(projection, colors):
    actual = projected_rgb_image(projection, colors)
    np.testing.assert_array_equal(actual, [[[0, 0, 0], [0, 255, 0]], [[255, 0, 0], [0, 0, 0]]])


def test_alpha_blending_changes_only_valid_pixels_and_never_input(projection, colors):
    rgb = np.full((2, 2, 3), [10, 20, 30], dtype=np.uint8)
    before = rgb.copy()
    actual = make_projection_overlay(rgb, projection, point_colors=colors, alpha=1)
    np.testing.assert_array_equal(actual[0, 1], [0, 255, 0])
    np.testing.assert_array_equal(actual[1, 0], [255, 0, 0])
    np.testing.assert_array_equal(actual[~projection.valid_mask], before[~projection.valid_mask])
    np.testing.assert_array_equal(rgb, before)
    np.testing.assert_array_equal(make_projection_overlay(rgb, projection, point_colors=colors, alpha=0), rgb)


def test_all_invalid_projection_has_black_depth_and_unchanged_rgb():
    pytest.importorskip("matplotlib")
    projection = ProjectionResult(np.full((2, 2), np.nan), np.zeros((2, 2), dtype=bool), np.full((2, 2), -1), "camera")
    rgb = np.full((2, 2, 3), 30, dtype=np.uint8)
    assert not colorize_depth(projection).any()
    np.testing.assert_array_equal(make_projection_overlay(rgb, projection), rgb)


def test_full_output_round_trip_preserves_precision_and_sentinels(tmp_path, projection, colors):
    pytest.importorskip("matplotlib")
    rgb = np.full((2, 2, 3), 90, dtype=np.uint8)
    before = projection.depth_m.copy()
    display = save_projection_outputs(rgb, projection, tmp_path / "saved", point_colors=colors, alpha=1)
    for name in display["files"]:
        assert (tmp_path / "saved" / name).is_file()
    with np.load(tmp_path / "saved/projection.npz", allow_pickle=False) as archive:
        np.testing.assert_array_equal(archive["depth_m"], before)
        assert archive["depth_m"].dtype == np.float64
        assert archive["point_indices"].dtype == np.int64
        assert archive["valid_mask"].dtype == np.bool_
        assert np.isnan(archive["depth_m"][0, 0]) and archive["point_indices"][0, 0] == -1
    with Image.open(tmp_path / "saved/projected_rgb.png") as image:
        np.testing.assert_array_equal(np.asarray(image)[0, 1], [0, 255, 0])
        assert image.size == (2, 2)
    with Image.open(tmp_path / "saved/valid_mask.png") as image:
        np.testing.assert_array_equal(np.asarray(image), [[0, 255], [255, 0]])
    np.testing.assert_array_equal(projection.depth_m, before)


def test_standalone_overlay_saves_without_a_gui(tmp_path, projection, colors):
    path = tmp_path / "nested/overlay.png"
    rgb = np.zeros((2, 2, 3), dtype=np.uint8)
    save_projection_overlay(rgb, projection, path, point_colors=colors, alpha=1)
    with Image.open(path) as image:
        np.testing.assert_array_equal(np.asarray(image)[0, 1], [0, 255, 0])


@pytest.mark.parametrize("alpha", [-1, 2, np.nan, True])
def test_bad_overlay_alpha_fails(projection, colors, alpha):
    with pytest.raises(DataValidationError, match="alpha"):
        make_projection_overlay(np.zeros((2, 2, 3), dtype=np.uint8), projection, point_colors=colors, alpha=alpha)


def test_bad_image_and_color_index_mapping_fail(projection):
    with pytest.raises(DataValidationError, match="RGB"):
        make_projection_overlay(np.zeros((3, 3, 3), dtype=np.uint8), projection)
    with pytest.raises(DataValidationError, match="outside"):
        projected_rgb_image(projection, np.zeros((1, 3), dtype=float))
    with pytest.raises(DataValidationError, match="floating"):
        projected_rgb_image(projection, np.zeros((3, 3), dtype=np.uint8))
