"""Exercise real PLY/NPZ/JSON round trips without opening graphical windows."""

import json

import numpy as np
import pytest

from si3d.core.errors import DataValidationError
from si3d.core.models import CameraIntrinsics, DataSource, RigidTransform, SpatialData
from si3d.transforms import backproject_rgbd, transform_point_cloud
from si3d.visualization import save_point_cloud, show_coordinate_frames, show_point_cloud, to_open3d

o3d = pytest.importorskip("open3d", reason="Point cloud I/O requires the optional full dependencies.")


@pytest.fixture
def cloud():
    frame = SpatialData(
        source=DataSource("synthetic", "pinhole", "unit_test", "0"),
        coordinate_frame="camera_0", unit="m",
        depth=np.array([[1000, 0], [1500, 2000]], dtype=np.uint16),
        depth_to_m=0.001, depth_semantics="z",
        intrinsics=CameraIntrinsics(
            2, 2, np.array([[500, 0, 0.5], [0, 500, 0.5], [0, 0, 1]]), "PINHOLE", "synthetic"
        ),
        color_image=np.array([[[255, 0, 0], [0, 255, 0]], [[0, 0, 255], [12, 34, 56]]], dtype=np.uint8),
        rgb_depth_registered=True,
        metadata={"depth_invalid_values": [0], "rgb_depth_registration_basis": "synthetic paired pixels"},
    )
    return backproject_rgbd(frame)


def test_ply_npz_and_json_round_trip_keep_geometry_color_and_correspondence(tmp_path, cloud):
    path = tmp_path / "nested" / "cloud.ply"
    save_point_cloud(cloud, path)

    restored = o3d.io.read_point_cloud(str(path))
    np.testing.assert_allclose(np.asarray(restored.points), cloud.points, rtol=0, atol=1e-12)
    np.testing.assert_allclose(np.asarray(restored.colors), cloud.point_colors, rtol=0, atol=1e-12)
    with np.load(path.with_suffix(".npz"), allow_pickle=False) as archive:
        np.testing.assert_array_equal(archive["points_m"], cloud.points)
        np.testing.assert_array_equal(archive["colors_rgb"], cloud.point_colors)
        np.testing.assert_array_equal(archive["depth_raw"], cloud.depth)
        assert archive["depth_raw"].dtype == np.uint16
        assert archive["depth_to_m"].item() == 0.001
        np.testing.assert_array_equal(archive["valid_mask"], cloud.valid_mask)
        np.testing.assert_array_equal(archive["pixel_uv"], [[0, 0], [0, 1], [1, 1]])
        np.testing.assert_array_equal(archive["pixel_to_point"], [[0, -1], [1, 2]])

    info = json.loads(path.with_suffix(".json").read_text(encoding="utf-8"))
    assert info["unit"] == "m" and info["coordinate_frame"] == "camera_0"
    assert info["point_count"] == 3 and info["source"]["frame_id"] == "0"
    assert info["rgb_depth_registered"] is True
    assert info["metadata"]["rgb_depth_registration_basis"] == "synthetic paired pixels"
    assert info["metadata"]["backprojection"]["max_depth_m"] is None
    assert "pixel_uv" not in info["metadata"]
    assert "pixel_to_point" in info["array_keys"]
    np.testing.assert_array_equal(info["intrinsics"]["matrix"], cloud.intrinsics.matrix)
    assert info["open3d_version"] == o3d.__version__


def test_numpy_scalars_in_provenance_can_be_saved(tmp_path, cloud):
    cloud.metadata["source_numeric_value"] = np.float32(1.5)
    path = tmp_path / "cloud.ply"
    save_point_cloud(cloud, path)
    info = json.loads(path.with_suffix(".json").read_text(encoding="utf-8"))
    assert info["metadata"]["source_numeric_value"] == 1.5


def test_depth_only_cloud_can_be_saved(tmp_path, cloud):
    cloud.point_colors = None
    path = tmp_path / "depth_only.ply"
    save_point_cloud(cloud, path)
    restored = o3d.io.read_point_cloud(str(path))
    assert len(restored.points) == 3 and not restored.has_colors()
    with np.load(path.with_suffix(".npz"), allow_pickle=False) as archive:
        assert "colors_rgb" not in archive


def test_empty_and_nonfinite_clouds_are_rejected_before_creating_outputs(tmp_path):
    for points in (np.empty((0, 3)), np.array([[0, np.nan, 1]])):
        data = SpatialData(source=DataSource("synthetic"), coordinate_frame="camera", unit="m", points=points)
        path = tmp_path / "bad.ply"
        with pytest.raises(DataValidationError):
            save_point_cloud(data, path)
        assert not path.exists()


def test_backend_write_failure_is_reported_and_sidecars_are_not_written(tmp_path, cloud, monkeypatch):
    monkeypatch.setattr(o3d.io, "write_point_cloud", lambda *args, **kwargs: False)
    path = tmp_path / "cloud.ply"
    with pytest.raises(OSError, match="Failed to save"):
        save_point_cloud(cloud, path)
    assert not path.with_suffix(".npz").exists()
    assert not path.with_suffix(".json").exists()


def test_conversion_does_not_share_or_flip_scientific_point_coordinates(cloud):
    before = cloud.points.copy()
    pcd = to_open3d(cloud)
    np.testing.assert_array_equal(np.asarray(pcd.points), before)
    np.asarray(pcd.points)[0, 0] += 10
    np.testing.assert_array_equal(cloud.points, before)


def test_display_passes_original_coordinates_and_axes_to_backend(cloud, monkeypatch):
    captured = {}

    def capture(geometries, **kwargs):
        captured["geometries"] = geometries
        captured["kwargs"] = kwargs

    monkeypatch.setattr(o3d.visualization, "draw_geometries", capture)
    before = cloud.points.copy()
    show_point_cloud(cloud, axis_size_m=0.25)
    pcd, axes = captured["geometries"]
    assert isinstance(axes, o3d.geometry.TriangleMesh)
    np.testing.assert_array_equal(np.asarray(pcd.points), before)
    np.testing.assert_array_equal(cloud.points, before)
    assert captured["kwargs"]["up"] == [0, -1, 0]


def test_unsupported_file_extension_is_rejected(tmp_path, cloud):
    with pytest.raises(DataValidationError, match=".ply"):
        save_point_cloud(cloud, tmp_path / "cloud.xyz")


def test_transformed_normals_and_point_attributes_survive_saving(tmp_path, cloud):
    cloud.normals = np.tile([1.0, 0.0, 0.0], (len(cloud.points), 1))
    cloud.intensity = np.arange(len(cloud.points))
    matrix = np.array([[0, -1, 0, 1], [1, 0, 0, 2], [0, 0, 1, 3], [0, 0, 0, 1]])
    moved = transform_point_cloud(cloud, RigidTransform(matrix, cloud.coordinate_frame, "world", "m", "synthetic"))
    path = tmp_path / "moved.ply"
    save_point_cloud(moved, path)
    restored = o3d.io.read_point_cloud(str(path))
    np.testing.assert_allclose(np.asarray(restored.normals), np.tile([0, 1, 0], (3, 1)), atol=1e-12)
    with np.load(path.with_suffix(".npz"), allow_pickle=False) as archive:
        np.testing.assert_array_equal(archive["normals"], moved.normals)
        np.testing.assert_array_equal(archive["intensity"], cloud.intensity)
        assert "depth_raw" not in archive
    info = json.loads(path.with_suffix(".json").read_text(encoding="utf-8"))
    assert info["coordinate_frame"] == "world"
    assert info["metadata"]["detached_depth_context"]["coordinate_frame"] == "camera_0"


def test_coordinate_axes_require_a_common_reference_frame(cloud, monkeypatch):
    captured = {}
    monkeypatch.setattr(o3d.visualization, "draw_geometries", lambda geometries, **kwargs: captured.update(geometries=geometries))
    matrix = np.eye(4)
    matrix[:3, 3] = [1, 2, 3]
    pose = RigidTransform(matrix, "other_sensor", cloud.coordinate_frame, "m", "synthetic pose in reference")
    before = cloud.points.copy()
    show_coordinate_frames(cloud, [pose])
    assert len(captured["geometries"]) == 3
    np.testing.assert_array_equal(np.asarray(captured["geometries"][0].points), before)
    np.testing.assert_array_equal(cloud.points, before)
    wrong = RigidTransform(matrix, "other_sensor", "different_reference", "m", "synthetic wrong frame")
    with pytest.raises(DataValidationError, match="target"):
        show_coordinate_frames(cloud, [wrong])
