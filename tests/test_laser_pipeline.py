"""Tiny real-file ETH3D fixture: reader -> chain -> raster -> saved RGB/NPZ."""

import json

import numpy as np
from PIL import Image
import pytest
import yaml

from si3d.cli import main as cli_main
from si3d.config import load_config
from si3d.pipelines import run_laser_to_rgb


@pytest.fixture
def config(tmp_path):
    (tmp_path / "images").mkdir()
    rgb = np.full((3, 4, 3), [50, 100, 150], dtype=np.uint8)
    Image.fromarray(rgb).save(tmp_path / "images/one.png")
    Image.fromarray(rgb).save(tmp_path / "images/two.png")
    (tmp_path / "scan.ply").write_text(
        "ply\nformat ascii 1.0\nelement vertex 4\nproperty float x\nproperty float y\nproperty float z\n"
        "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n"
        "0 0 2 255 0 0\n0 0 1 0 255 0\n0 -0.5 1 0 0 255\n0 0 -1 255 255 255\n", encoding="ascii"
    )
    (tmp_path / "scan.mlp").write_text(
        '<MeshLabProject><MeshGroup><MLMesh filename="scan.ply"><MLMatrix44>'
        '1 0 0 1 0 1 0 0 0 0 1 0 0 0 0 1'
        '</MLMatrix44></MLMesh></MeshGroup></MeshLabProject>', encoding="utf-8"
    )
    (tmp_path / "cameras.txt").write_text("0 PINHOLE 4 3 2 2 1.5 1.5\n", encoding="utf-8")
    q = np.sqrt(0.5)
    (tmp_path / "images.txt").write_text(
        f"1 {q} 0 0 {q} 0 -1 0 0 one.png\n\n2 1 0 0 0 -1 0 0 0 two.png\n\n", encoding="utf-8"
    )
    values = {
        "project_root": ".", "task": "laser_to_rgb",
        "dataset": {"name": "eth3d", "scene": "test", "sensor": "synthetic", "frame_id": "1"},
        "inputs": {"point_cloud": "scan.ply", "scan_alignment": "scan.mlp", "image": "images/one.png",
                   "cameras": "cameras.txt", "images": "images.txt"},
        "calibration": {"image_root": "images", "image_version": "undistorted", "world_frame": "world"},
        "geometry": {"coordinate_frame": "scan", "point_cloud_coordinate_space": "scan_local",
                     "unit": "m", "original_length_unit": "m", "original_to_m": 1.0},
        "parameters": {"projection_chunk_size": 1, "overlay_alpha": 1.0},
        "output_dir": "outputs/projection",
    }
    path = tmp_path / "fixture.yaml"
    path.write_text(yaml.safe_dump(values), encoding="utf-8")
    return load_config(path)


@pytest.mark.parametrize("frame_id,expected_other_pixel", [("1", (1, 2)), ("2", (0, 1))])
def test_complete_pipeline_uses_all_source_rows_and_the_requested_image(config, frame_id, expected_other_pixel):
    pytest.importorskip("matplotlib")
    result = run_laser_to_rgb(config, frame_id=frame_id)
    report = result["summary"]
    assert report["source_point_count"] == 4 and report["all_input_points_processed"] is True
    assert report["image_id"] == frame_id and report["image_size_wh"] == [4, 3]
    assert report["valid_pixel_count"] == 2
    assert report["projection"]["stats"]["zbuffer_discarded_points"] == 1
    output = config.project_root / f"outputs/projection/view_{frame_id}"
    with np.load(output / "projection.npz", allow_pickle=False) as saved:
        assert saved["point_indices"][1, 1] == 1 and saved["depth_m"][1, 1] == 1
        assert saved["point_indices"][expected_other_pixel] == 2
    with Image.open(output / "projected_rgb.png") as image:
        np.testing.assert_array_equal(np.asarray(image)[1, 1], [0, 255, 0])
    recorded = json.loads((output / "summary.json").read_text(encoding="utf-8"))
    assert recorded["projection"]["camera_from_data"]["source_frame"] == "scan"
    assert recorded["projection"]["camera_from_data"]["target_frame"].endswith(f"_{frame_id}")


def test_cli_run_dispatches_the_implemented_laser_workflow(config):
    pytest.importorskip("matplotlib")
    assert cli_main(["run", "--config", str(config.source)]) == 0
    assert (config.project_root / "outputs/projection/view_1/comparison.png").is_file()
