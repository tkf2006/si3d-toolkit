"""Adapter boundary tests with independent, small local format fixtures."""

from __future__ import annotations

from copy import deepcopy
from dataclasses import replace
import json
from pathlib import Path

import numpy as np
from PIL import Image
import pytest
import yaml

from si3d.config import load_config
from si3d.core.errors import ConfigurationError, DataValidationError
from si3d.data import load_spatial_data
from si3d.data.inspection import summarize
from si3d.data._ply import read_ply
from si3d.data.eth3d import quaternion_rotation


def write_json(path, value):
    path.write_text(json.dumps(value), encoding="utf-8")


def configured(tmp_path, values):
    values = {"project_root": ".", "task": "inspect_dataset", **values}
    path = tmp_path / "fixture.yaml"
    path.write_text(yaml.safe_dump(values), encoding="utf-8")
    return load_config(path)


@pytest.fixture
def redwood(tmp_path):
    (tmp_path / "color").mkdir()
    (tmp_path / "depth").mkdir()
    depth = np.array([[1000, 0], [65535, 32001]], dtype=np.uint16)
    rgb = np.array([[[255, 0, 0], [0, 255, 0]], [[0, 0, 255], [10, 20, 30]]], dtype=np.uint8)
    for fid in ("00000", "00001"):
        Image.fromarray(depth).save(tmp_path / "depth" / f"{fid}.png")
        Image.fromarray(rgb).save(tmp_path / "color" / f"{fid}.png")
    write_json(tmp_path / "camera.json", {"width": 2, "height": 2,
        "intrinsic_matrix": [500, 0, 0, 0, 501, 0, 0.5, 0.5, 1]})
    (tmp_path / "rgbd.match").write_text("depth/00000.png color/00000.png\ndepth/00001.png color/00001.png\n")
    return configured(tmp_path, {
        "dataset": {"name": "redwood", "scene": "test", "sensor": "synthetic", "frame_id": "00000"},
        "inputs": {"rgb": "color/00000.png", "depth": "depth/00000.png",
                   "intrinsics": "camera.json", "pairing": "rgbd.match"},
        "camera": {"depth_to_m": 0.001, "depth_semantics": "z", "rgb_depth_registered": True,
                   "original_depth_unit": "mm", "depth_scale_source": "synthetic mm"},
        "geometry": {"coordinate_frame": "redwood_camera", "unit": "m"},
    })


@pytest.fixture
def eth3d(tmp_path):
    header = ("ply\nformat binary_little_endian 1.0\nelement vertex 2\n"
              "property float x\nproperty float y\nproperty float z\n"
              "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n")
    dtype = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"),
                      ("red", "u1"), ("green", "u1"), ("blue", "u1")])
    vertices = np.array([(1, 2, 3, 255, 0, 0), (4, 5, 6, 0, 128, 255)], dtype=dtype)
    (tmp_path / "scan.ply").write_bytes(header.encode() + vertices.tobytes())
    (tmp_path / "scan.mlp").write_text(
        '<MeshLabProject><MeshGroup><MLMesh filename="scan.ply"><MLMatrix44>'
        '1 0 0 0.1 0 1 0 0.2 0 0 1 0.3 0 0 0 1'
        '</MLMatrix44></MLMesh></MeshGroup></MeshLabProject>')
    (tmp_path / "cameras.txt").write_text("# fixture\n0 PINHOLE 2 2 500 501 1 1\n")
    # 90 degree rotation around Z. Empty observations test the two-line parser.
    q = np.sqrt(0.5)
    (tmp_path / "images.txt").write_text(
        f"# fixture\n1 {q} 0 0 {q} 0.4 0.5 0.6 0 one.png\n\n"
        "2 1 0 0 0 0 0 1 0 two.png\n\n")
    (tmp_path / "images").mkdir()
    for name in ("one.png", "two.png"):
        Image.fromarray(np.full((2, 2, 3), [255, 0, 0], dtype=np.uint8)).save(tmp_path / "images" / name)
    return configured(tmp_path, {
        "dataset": {"name": "eth3d", "scene": "test", "sensor": "synthetic_laser", "frame_id": "1"},
        "inputs": {"point_cloud": "scan.ply", "scan_alignment": "scan.mlp", "image": "images/one.png",
                   "cameras": "cameras.txt", "images": "images.txt"},
        "calibration": {"image_version": "undistorted", "image_root": "images", "world_frame": "world"},
        "geometry": {"coordinate_frame": "scan", "point_cloud_coordinate_space": "scan_local",
                     "unit": "m", "original_length_unit": "m", "original_to_m": 1.0},
    })


@pytest.fixture
def xyzibd(tmp_path):
    (tmp_path / "depth_photoneo").mkdir()
    (tmp_path / "gray_photoneo").mkdir()
    for fid in ("000000", "000001"):
        Image.fromarray(np.array([[10000, 0], [65535, 20000]], dtype=np.uint16)).save(
            tmp_path / "depth_photoneo" / f"{fid}.png")
        gray = np.array([[10, 20], [30, 40]], dtype=np.uint8)
        Image.fromarray(np.repeat(gray[..., None], 3, axis=2)).save(tmp_path / "gray_photoneo" / f"{fid}.png")
    first = {"cam_K": [500, 0, 0.5, 0, 501, 0.5, 0, 0, 1], "depth_scale": 0.1,
             "R_w2c": np.eye(3).ravel().tolist(), "t_w2c": [100, 200, 300]}
    second = {**first, "cam_K": [600, 0, 0.5, 0, 601, 0.5, 0, 0, 1], "depth_scale": 0.2}
    write_json(tmp_path / "scene_camera_photoneo.json", {"0": first, "1": second})
    return configured(tmp_path, {
        "dataset": {"name": "xyzibd", "scene": "000000", "subset": "val", "sensor": "photoneo",
                    "frame_id": "000000", "capture_type": "synthetic_test_fixture"},
        "inputs": {"depth": "depth_photoneo/000000.png", "image": "gray_photoneo/000000.png",
                   "scene_camera": "scene_camera_photoneo.json"},
        "camera": {"image_kind": "gray", "depth_semantics": "z",
                   "K": np.eye(3).tolist(), "depth_scale": 999},  # deliberately stale snapshots
        "geometry": {"coordinate_frame": "camera", "unit": "m"},
    })


def test_redwood_preserves_high_depth_codes_rgb_and_frame_id(redwood):
    data = load_spatial_data(redwood, frame_id="00001")
    np.testing.assert_array_equal(data.depth, [[1000, 0], [65535, 32001]])
    assert data.depth.dtype == np.uint16
    np.testing.assert_array_equal(data.color_image[0, 0], [255, 0, 0])
    np.testing.assert_array_equal(data.color_image[1, 0], [0, 0, 255])
    np.testing.assert_array_equal(data.intrinsics.matrix, [[500, 0, 0.5], [0, 501, 0.5], [0, 0, 1]])
    assert data.source.frame_id == "00001" and data.depth_to_m == 0.001
    assert data.valid_mask.sum() == 3 and data.transforms == []
    assert summarize(data)["valid_depth_ratio"] == 0.75


def test_eth3d_preserves_original_points_colors_and_transform_direction(eth3d):
    data = load_spatial_data(eth3d)
    np.testing.assert_array_equal(data.points, [[1, 2, 3], [4, 5, 6]])
    np.testing.assert_array_equal(np.rint(data.point_colors * 255).astype(np.uint8), [[255, 0, 0], [0, 128, 255]])
    assert data.points.dtype == np.float32
    assert data.intrinsics.matrix[0, 2] == 0.5  # exactly one half-pixel conversion
    assert data.metadata["source_K"][0][2] == 1.0
    assert data.coordinate_frame == "scan" and data.metadata["scan_alignment_applied"] is False
    scan_to_world, world_to_camera = data.transforms
    assert (scan_to_world.source_frame, scan_to_world.target_frame) == ("scan", "world")
    np.testing.assert_allclose(scan_to_world.matrix[:3, 3], [0.1, 0.2, 0.3])
    np.testing.assert_allclose(world_to_camera.matrix[:3, :3], [[0, -1, 0], [1, 0, 0], [0, 0, 1]], atol=1e-15)
    np.testing.assert_allclose(world_to_camera.matrix[:3, 3], [0.4, 0.5, 0.6])
    assert world_to_camera.source_frame == "world"
    second = load_spatial_data(eth3d, frame_id="2")
    assert second.source.frame_id == "2"
    assert second.metadata["image_name"] == "two.png"
    assert second.transforms[1].target_frame.endswith("_2")


def test_xyzibd_uses_each_frame_record_instead_of_config_snapshot(xyzibd):
    first = load_spatial_data(xyzibd)
    second = load_spatial_data(xyzibd, frame_id="000001")
    assert first.depth.dtype == np.uint16 and first.depth[1, 0] == 65535
    assert first.depth_to_m == 0.0001 and second.depth_to_m == 0.0002
    assert first.intrinsics.matrix[0, 0] == 500 and second.intrinsics.matrix[0, 0] == 600
    assert first.gray_image.shape == (2, 2) and first.color_image is None
    np.testing.assert_array_equal(first.gray_image, [[10, 20], [30, 40]])
    np.testing.assert_allclose(first.transforms[0].matrix[:3, 3], [0.1, 0.2, 0.3])
    assert first.transforms[0].target_frame == first.coordinate_frame
    assert first.rgb_depth_registered is None
    assert first.metadata["gray_depth_registered"] is None
    assert first.metadata["appearance_storage"]["storage_shape"] == [2, 2, 3]


@pytest.mark.parametrize("fixture_name", ["redwood", "eth3d", "xyzibd"])
def test_readers_do_not_depend_on_current_directory(fixture_name, request, tmp_path, monkeypatch):
    config = request.getfixturevalue(fixture_name)
    elsewhere = tmp_path / "elsewhere"
    elsewhere.mkdir()
    monkeypatch.chdir(elsewhere)
    assert load_spatial_data(config).unit == "m"


@pytest.mark.parametrize("fixture_name, input_name", [
    ("redwood", "rgb"), ("redwood", "depth"), ("redwood", "intrinsics"),
    ("eth3d", "point_cloud"), ("eth3d", "cameras"), ("eth3d", "scan_alignment"),
    ("xyzibd", "scene_camera"), ("xyzibd", "depth"),
])
def test_missing_files_raise_contextual_errors(fixture_name, input_name, request):
    config = request.getfixturevalue(fixture_name)
    config.path(config.get(f"inputs.{input_name}")).unlink()
    with pytest.raises(DataValidationError, match="file not found"):
        load_spatial_data(config)


def test_redwood_missing_scale_or_pairing_fails(redwood):
    values = deepcopy(redwood.values)
    del values["camera"]["depth_to_m"]
    with pytest.raises(ConfigurationError, match="depth_to_m"):
        load_spatial_data(replace(redwood, values=values))
    (redwood.project_root / "rgbd.match").write_text("depth/00000.png color/00001.png\n")
    with pytest.raises(DataValidationError, match="pair not declared"):
        load_spatial_data(redwood)


def test_redwood_depth_camera_size_mismatch_fails(redwood):
    path = redwood.project_root / "camera.json"
    raw = json.loads(path.read_text())
    raw["width"] = 3
    write_json(path, raw)
    with pytest.raises(DataValidationError, match="Depth and intrinsics"):
        load_spatial_data(redwood)


def test_eth3d_mismatched_image_or_unsupported_calibration_fails(eth3d):
    values = deepcopy(eth3d.values)
    values["inputs"]["image"] = "images/two.png"
    with pytest.raises(DataValidationError, match="does not match"):
        load_spatial_data(replace(eth3d, values=values))
    (eth3d.project_root / "cameras.txt").write_text("0 OPENCV 2 2 500 501 1 1\n")
    with pytest.raises(DataValidationError, match="PINHOLE"):
        load_spatial_data(eth3d)


def test_eth3d_selects_intrinsics_by_each_images_camera_id(eth3d):
    (eth3d.project_root / "cameras.txt").write_text(
        "0 PINHOLE 2 2 500 501 1 1\n7 PINHOLE 2 2 777 778 0.75 0.8\n"
    )
    (eth3d.project_root / "images.txt").write_text(
        "1 1 0 0 0 0.1 0.2 0.3 0 one.png\n\n2 1 0 0 0 0.4 0.5 0.6 7 two.png\n\n"
    )
    first = load_spatial_data(eth3d, frame_id="1")
    second = load_spatial_data(eth3d, frame_id="2")
    assert first.intrinsics.matrix[0, 0] == 500
    assert second.intrinsics.matrix[0, 0] == 777
    assert second.metadata["camera_id"] == "7" and second.metadata["image_name"] == "two.png"
    np.testing.assert_allclose(second.intrinsics.matrix[:2, 2], [0.25, 0.3])


def test_eth3d_image_size_must_match_the_associated_camera(eth3d):
    Image.fromarray(np.zeros((3, 2, 3), dtype=np.uint8)).save(eth3d.project_root / "images/one.png")
    with pytest.raises(DataValidationError, match="dimensions disagree"):
        load_spatial_data(eth3d)


def test_eth3d_already_global_input_skips_the_mlp_file(eth3d):
    values = deepcopy(eth3d.values)
    values["geometry"].update(point_cloud_coordinate_space="world", coordinate_frame="world")
    values["inputs"].pop("scan_alignment")
    data = load_spatial_data(replace(eth3d, values=values))
    assert data.coordinate_frame == "world"
    assert data.metadata["scan_alignment_applied"] is True
    assert len(data.transforms) == 1 and data.transforms[0].source_frame == "world"


@pytest.mark.parametrize("section,key,value", [
    ("geometry", "point_cloud_coordinate_space", "unknown"),
    ("geometry", "scan_alignment_status", "already_aligned_global"),
    ("calibration", "quaternion_order", ["qx", "qy", "qz", "qw"]),
    ("calibration", "extrinsic_direction", "camera_to_world"),
])
def test_eth3d_rejects_ambiguous_or_contradictory_coordinate_configuration(eth3d, section, key, value):
    values = deepcopy(eth3d.values)
    values[section][key] = value
    with pytest.raises(DataValidationError):
        load_spatial_data(replace(eth3d, values=values))


def test_eth3d_requires_an_explicit_input_coordinate_space(eth3d):
    values = deepcopy(eth3d.values)
    values["geometry"].pop("point_cloud_coordinate_space")
    with pytest.raises(ConfigurationError, match="point_cloud_coordinate_space"):
        load_spatial_data(replace(eth3d, values=values))


def test_hamilton_wxyz_quaternion_sign_and_near_unit_normalization():
    q = np.array([np.sqrt(0.5), 0, 0, np.sqrt(0.5)]) * 1.00005
    expected = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]])
    rotation, norm = quaternion_rotation(q)
    np.testing.assert_allclose(rotation, expected, rtol=0, atol=1e-15)
    np.testing.assert_allclose(quaternion_rotation(-q)[0], expected, rtol=0, atol=1e-15)
    assert norm == pytest.approx(1.00005)


@pytest.mark.parametrize("q", [[0, 0, 0, 0], [2, 0, 0, 0], [np.nan, 0, 0, 1], [1, 0, 0], [[1, 0], [0, 0]]])
def test_invalid_hamilton_camera_quaternions_fail(q):
    with pytest.raises(DataValidationError):
        quaternion_rotation(np.asarray(q))


@pytest.mark.parametrize("change, message", [
    (lambda record: record.pop("depth_scale"), "depth_scale"),
    (lambda record: record.update(depth_scale=0), "depth_scale"),
    (lambda record: record.pop("cam_K"), "cam_K"),
    (lambda record: record.pop("t_w2c"), "Incomplete"),
])
def test_xyzibd_missing_frame_calibration_fields_fail(xyzibd, change, message):
    path = xyzibd.path(xyzibd.get("inputs.scene_camera"))
    records = json.loads(path.read_text())
    change(records["0"])
    write_json(path, records)
    with pytest.raises(DataValidationError, match=message):
        load_spatial_data(xyzibd)


def test_xyzibd_absent_record_fails(xyzibd):
    path = xyzibd.path(xyzibd.get("inputs.scene_camera"))
    records = json.loads(path.read_text())
    del records["0"]
    write_json(path, records)
    with pytest.raises(DataValidationError, match="Missing camera record 0"):
        load_spatial_data(xyzibd)


def test_xyzibd_color_disguised_as_gray_is_rejected(xyzibd):
    path = xyzibd.path(xyzibd.get("inputs.image"))
    Image.fromarray(np.full((2, 2, 3), [255, 0, 0], dtype=np.uint8)).save(path)
    with pytest.raises(DataValidationError, match="identical RGB planes"):
        load_spatial_data(xyzibd)


def test_xyzibd_image_depth_size_mismatch_fails(xyzibd):
    Image.fromarray(np.zeros((3, 2), dtype=np.uint8)).save(xyzibd.path(xyzibd.get("inputs.image")))
    with pytest.raises(DataValidationError, match="dimensions disagree"):
        load_spatial_data(xyzibd)


def test_truncated_ply_is_rejected_before_returning_partial_cloud(eth3d):
    path = eth3d.path(eth3d.get("inputs.point_cloud"))
    path.write_bytes(path.read_bytes()[:-1])
    with pytest.raises(DataValidationError, match="payload size"):
        load_spatial_data(eth3d)


@pytest.mark.parametrize("encoding", ["ascii", "binary_big_endian"])
def test_additional_scalar_ply_encodings_preserve_double_precision(tmp_path, encoding):
    path = tmp_path / "double.ply"
    header = f"ply\nformat {encoding} 1.0\nelement vertex 1\nproperty double x\nproperty double y\nproperty double z\nend_header\n"
    values = np.array([[1.23456789012345, 2.0, 3.0]], dtype=">f8")
    payload = (" ".join(map(str, values[0])) + "\n").encode() if encoding == "ascii" else values.tobytes()
    path.write_bytes(header.encode() + payload)
    points, colors, intensity, info = read_ply(path)
    assert points.dtype.itemsize == 8 and points[0, 0] == values[0, 0]
    assert colors is None and intensity is None and info["all_vertices_loaded"]


def test_frame_templates_prevent_confusing_different_camera_instances(redwood):
    values = deepcopy(redwood.values)
    values["geometry"]["coordinate_frame_template"] = "redwood_camera_{frame_id}"
    config = replace(redwood, values=values)
    first, second = load_spatial_data(config), load_spatial_data(config, frame_id="00001")
    assert first.coordinate_frame == "redwood_camera_00000"
    assert second.coordinate_frame == "redwood_camera_00001"


def test_inspect_cli_reads_override_without_requiring_default_frame_file(redwood, capsys):
    from si3d.cli import main
    redwood.path(redwood.get("inputs.rgb")).unlink()
    assert main(["inspect", "--config", str(redwood.source), "--frame-id", "00001"]) == 0
    assert json.loads(capsys.readouterr().out)["source"]["frame_id"] == "00001"


def test_inspect_cli_reports_input_errors_as_exit_two(redwood, capsys):
    from si3d.cli import main
    redwood.path(redwood.get("inputs.intrinsics")).unlink()
    assert main(["inspect", "--config", str(redwood.source)]) == 2
    assert "intrinsics: file not found" in capsys.readouterr().out


def test_reading_log_matches_combined_sensor_rows_without_marking_other_sensors(tmp_path):
    import csv
    import runpy
    entry = Path(__file__).resolve().parents[1] / "examples/read_minimal_samples.py"
    update_log = runpy.run_path(str(entry), run_name="week1_example")["update_data_log"]
    (tmp_path / "docs").mkdir()
    log = tmp_path / "docs/data_log.csv"
    with log.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=["dataset", "scene", "sensor", "status"])
        writer.writeheader()
        writer.writerows([
            {"dataset": "eth3d", "scene": "pipes", "sensor": "Faro Focus X 330;DSLR", "status": "old"},
            {"dataset": "xyzibd", "scene": "000000", "sensor": "photoneo", "status": "old"},
            {"dataset": "xyzibd", "scene": "000000", "sensor": "realsense", "status": "old"},
        ])
    report = {"checked_at": "2026-11-25T20:00:00+08:00", "samples": [
        {"source": {"dataset": "eth3d", "scene": "pipes", "sensor": "Faro Focus X 330"}, "coordinate_frame": "scan"},
        {"source": {"dataset": "eth3d", "scene": "pipes", "sensor": "Faro Focus X 330"}, "coordinate_frame": "scan"},
        {"source": {"dataset": "xyzibd", "scene": "000000", "sensor": "photoneo"}, "coordinate_frame": "camera_0"},
    ]}
    update_log(tmp_path, tmp_path / "outputs", report)
    with log.open(encoding="utf-8", newline="") as handle:
        rows = list(csv.DictReader(handle))
    assert rows[0]["unified_read_status"] == "passed"
    assert rows[0]["unified_read_sample_count"] == "2"
    assert rows[1]["unified_read_status"] == "passed"
    assert rows[2]["unified_read_status"] == "" and rows[2]["status"] == "old"
