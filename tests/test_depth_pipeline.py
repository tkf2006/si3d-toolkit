"""XYZ-IBD files -> per-frame metric geometry -> lossless saved cloud and previews."""

import json

import numpy as np
from PIL import Image
import pytest
import yaml

from si3d.cli import main as cli_main
from si3d.config import load_config
from si3d.core.errors import DataValidationError
from si3d.pipelines import run_depth_to_cloud


@pytest.fixture
def config(tmp_path):
    for name in ("depth_photoneo", "gray_photoneo"):
        (tmp_path / name).mkdir()
    depth = np.array([[10000, 0, 20000], [0, 65535, 5000]], dtype=np.uint16)
    gray = np.array([[10, 20, 30], [40, 50, 60]], dtype=np.uint8)
    records = {}
    for index in (0, 1):
        fid = f"{index:06d}"
        Image.fromarray(depth).save(tmp_path / "depth_photoneo" / f"{fid}.png")
        Image.fromarray(np.repeat(gray[..., None], 3, axis=2)).save(tmp_path / "gray_photoneo" / f"{fid}.png")
        factor = index + 1
        records[str(index)] = {
            "cam_K": [500 * factor, 0, 1, 0, 400 * factor, 0.5, 0, 0, 1],
            "depth_scale": 0.1 * factor,
            "R_w2c": np.eye(3).ravel().tolist(), "t_w2c": [100, 200, 300],
        }
    (tmp_path / "scene_camera_photoneo.json").write_text(json.dumps(records), encoding="utf-8")
    values = {
        "project_root": ".", "task": "depth_to_cloud",
        "dataset": {"name": "xyzibd", "scene": "000000", "subset": "val", "sensor": "photoneo",
                    "frame_id": "000000", "capture_type": "synthetic_test_fixture"},
        "inputs": {"depth": "depth_photoneo/000000.png", "image": "gray_photoneo/000000.png",
                   "scene_camera": "scene_camera_photoneo.json"},
        "camera": {"image_kind": "gray", "depth_semantics": "z", "K": np.eye(3).tolist(),
                   "depth_to_m": 999},  # Stale snapshots must not override per-frame records.
        "geometry": {"coordinate_frame": "camera", "coordinate_frame_template": "camera_{frame_id}", "unit": "m"},
        "output_dir": "outputs/depth",
    }
    path = tmp_path / "fixture.yaml"
    path.write_text(yaml.safe_dump(values), encoding="utf-8")
    return load_config(path)


@pytest.mark.parametrize("frame_id,factor", [("000000", 1), ("000001", 2)])
def test_xyzibd_pipeline_uses_selected_frame_calibration_without_assuming_gray_registration(config, frame_id, factor):
    o3d = pytest.importorskip("open3d")
    pytest.importorskip("matplotlib")
    result = run_depth_to_cloud(config, frame_id=frame_id, max_display_points=3)
    cloud, summary = result["cloud"], result["summary"]
    expected = np.array([
        [-0.002, -0.00125, 1 * factor], [0.004, -0.0025, 2 * factor],
        [0, 0.008191875, 6.5535 * factor], [0.001, 0.000625, 0.5 * factor],
    ])
    np.testing.assert_allclose(cloud.points, expected, rtol=0, atol=1e-12)
    assert cloud.coordinate_frame == f"camera_{frame_id}"
    assert cloud.point_colors is None and cloud.gray_image.shape == (2, 3)
    assert cloud.metadata["gray_depth_registered"] is None
    assert summary["point_count"] == 4 and summary["all_valid_pixels_backprojected"] is True
    assert summary["source"]["files"] == list(cloud.source.files)
    assert summary["display"]["displayed_points"] == 3
    assert summary["validation"]["max_reprojection_error_px"] < 1e-9
    assert summary["validation"]["max_depth_error_m"] < 1e-12
    assert summary["validation"]["independent_calibration_verified"] is False
    output = config.project_root / f"outputs/depth/frame_{frame_id}"
    restored = o3d.io.read_point_cloud(str(output / "cloud.ply"))
    np.testing.assert_allclose(np.asarray(restored.points), expected, rtol=0, atol=1e-12)
    assert not restored.has_colors()
    with np.load(output / "cloud.npz", allow_pickle=False) as saved:
        np.testing.assert_array_equal(saved["points_m"], cloud.points)
        np.testing.assert_array_equal(saved["depth_raw"], [[10000, 0, 20000], [0, 65535, 5000]])
        assert saved["depth_raw"].dtype == np.uint16
        np.testing.assert_array_equal(saved["pixel_uv"], [[0, 0], [2, 0], [1, 1], [2, 1]])
        np.testing.assert_array_equal(saved["pixel_to_point"], [[0, -1, 1], [-1, 2, 3]])
        assert "colors_rgb" not in saved
    for name in ("input_preview.png", "point_cloud.png"):
        with Image.open(output / name) as preview:
            assert preview.width > 0 and preview.height > 0
    recorded = json.loads((output / "summary.json").read_text(encoding="utf-8"))
    assert recorded == summary


def test_depth_limit_filters_saved_geometry_but_display_limit_does_not(config):
    pytest.importorskip("open3d")
    pytest.importorskip("matplotlib")
    result = run_depth_to_cloud(config, max_depth_m=2, max_display_points=1)
    cloud = result["cloud"]
    np.testing.assert_allclose(cloud.points[:, 2], [1, 2, 0.5], rtol=0, atol=1e-12)
    assert result["summary"]["point_count"] == 3
    assert result["summary"]["display"]["displayed_points"] == 1
    np.testing.assert_array_equal(cloud.metadata["pixel_to_point"], [[0, -1, 1], [-1, -1, 2]])


def test_empty_cloud_is_rejected_before_writing_outputs(config):
    with pytest.raises(DataValidationError, match="No valid depth"):
        run_depth_to_cloud(config, max_depth_m=0.1)
    assert not (config.project_root / "outputs").exists()


def test_cli_run_dispatches_depth_backprojection(config):
    pytest.importorskip("open3d")
    pytest.importorskip("matplotlib")
    assert cli_main(["run", "--config", str(config.source)]) == 0
    assert (config.project_root / "outputs/depth/frame_000000/point_cloud.png").is_file()
