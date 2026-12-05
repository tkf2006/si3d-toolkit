"""ETH3D undistorted PINHOLE calibration and original laser scan adapter."""

from __future__ import annotations

from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from ..config import RunConfig
from ..core.errors import DataValidationError
from ..core.models import CameraIntrinsics, RigidTransform, SpatialData
from ._common import (image, input_path, label, metric_context, numeric, positive_scale,
                      require, required, selected_id, source)
from ._ply import read_ply


def read_cameras(path: Path) -> dict[str, CameraIntrinsics]:
    cameras = {}
    try:
        for line in path.read_text(encoding="utf-8-sig").splitlines():
            if not line.strip() or line.lstrip().startswith("#"):
                continue
            values = line.split()
            require(len(values) == 8 and values[1] == "PINHOLE",
                    f"Expected undistorted PINHOLE calibration: {path}: {line}")
            identifier, _, width, height, fx, fy, cx, cy = values
            require(identifier not in cameras, f"Duplicate camera ID {identifier}: {path}")
            # ETH3D's corner-origin K -> internal integer pixel-centre origin.
            matrix = np.array([[float(fx), 0, float(cx) - 0.5], [0, float(fy), float(cy) - 0.5], [0, 0, 1]])
            cameras[identifier] = CameraIntrinsics(int(width), int(height), matrix, "PINHOLE",
                                                   f"{path.as_posix()}: CAMERA_ID={identifier}")
    except (OSError, ValueError) as exc:
        if isinstance(exc, DataValidationError):
            raise
        raise DataValidationError(f"Cannot parse cameras {path}: {exc}") from exc
    require(bool(cameras), f"No camera intrinsics: {path}")
    return cameras


def read_views(path: Path) -> dict[str, dict]:
    views = {}
    try:
        lines = iter(path.read_text(encoding="utf-8-sig").splitlines())
        for line in lines:
            if not line.strip() or line.lstrip().startswith("#"):
                continue
            values = line.split(maxsplit=9)
            require(len(values) == 10, f"Invalid COLMAP image record: {path}: {line}")
            identifier = values[0]
            require(identifier not in views, f"Duplicate image ID {identifier}: {path}")
            views[identifier] = {"quaternion": numeric(values[1:5], (4,), "quaternion_wxyz"),
                                 "translation": numeric(values[5:8], (3,), "translation_m"),
                                 "camera_id": values[8], "image_name": values[9]}
            # An observation line can be empty. Consume it exactly once rather
            # than dropping all blank lines and accidentally skipping a pose.
            observations = next(lines, None)
            require(observations is not None, f"Missing COLMAP observation line after image {identifier}")
            require(len(observations.split()) % 3 == 0, f"Invalid observation line after image {identifier}")
    except OSError as exc:
        raise DataValidationError(f"Cannot read views {path}: {exc}") from exc
    return views


def quaternion_rotation(quaternion: np.ndarray) -> tuple[np.ndarray, float]:
    """Hamilton (qw,qx,qy,qz) -> world-to-camera R; retain the source norm."""
    quaternion = np.asarray(quaternion)
    require(quaternion.shape == (4,), "Camera quaternion must have shape (4,) in qw,qx,qy,qz order.")
    require(quaternion.dtype.kind in "iuf", "Camera quaternion must contain real numeric components.")
    quaternion = numeric(quaternion, (4,), "quaternion_wxyz")
    norm = float(np.linalg.norm(quaternion))
    require(norm > 0 and abs(norm - 1) <= 1e-3, "Invalid/non-unit camera quaternion.")
    w, x, y, z = quaternion / norm
    matrix = np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
        [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)],
        [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)],
    ])
    return matrix, norm


def read_alignment(path: Path, cloud_path: Path, source_frame: str, world_frame: str) -> RigidTransform:
    try:
        root = ET.parse(path).getroot()
    except (ET.ParseError, OSError) as exc:
        raise DataValidationError(f"Cannot read scan alignment {path}: {exc}") from exc
    matches = [mesh for mesh in root.findall(".//MLMesh")
               if (path.parent / mesh.get("filename", "")).resolve() == cloud_path.resolve()]
    require(len(matches) == 1, f"MLP must identify the selected scan exactly once: {cloud_path}")
    matrix_text = matches[0].findtext("MLMatrix44")
    require(matrix_text is not None, f"Missing MLMatrix44 in {path}")
    matrix = numeric(matrix_text.split(), (4, 4), "MLMatrix44")
    return RigidTransform(matrix, source_frame, world_frame, "m", f"{path.as_posix()}: MLMatrix44")


def load_eth3d(config: RunConfig, *, frame_id: str | None = None) -> SpatialData:
    fid = selected_id(config, frame_id)
    cloud_path = input_path(config, "point_cloud")
    cameras_path = input_path(config, "cameras")
    views_path = input_path(config, "images")
    space = required(config, "geometry.point_cloud_coordinate_space")
    require(space in ("scan_local", "world"), "geometry.point_cloud_coordinate_space must be scan_local or world.")
    # 不能从文件名或数值范围判断是否已经对齐；由配置明确声明。
    alignment_path = input_path(config, "scan_alignment") if space == "scan_local" else None
    require(required(config, "calibration.image_version") == "undistorted",
            "ETH3D v0.1 requires undistorted images and matching PINHOLE calibration.")
    if config.get("calibration.quaternion_order") is not None:
        require(config.get("calibration.quaternion_order") == ["qw", "qx", "qy", "qz"],
                "ETH3D quaternion_order must be [qw, qx, qy, qz].")
    if config.get("calibration.extrinsic_direction") is not None:
        require(config.get("calibration.extrinsic_direction") == "world_to_camera",
                "ETH3D extrinsic_direction must be world_to_camera.")
    cameras, views = read_cameras(cameras_path), read_views(views_path)
    require(fid in views, f"Image ID {fid} absent from {views_path}")
    view = views[fid]
    require(view["camera_id"] in cameras, f"Camera ID {view['camera_id']} absent from {cameras_path}")
    camera = cameras[view["camera_id"]]
    image_root = config.path(required(config, "calibration.image_root"))
    image_path = (image_root / view["image_name"]).resolve()
    require(image_path.is_relative_to(image_root) and image_path.is_file(),
            f"Calibrated image not found below image_root: {image_path}")
    if frame_id is None:
        require(input_path(config, "image") == image_path, "Configured image does not match the selected image ID.")
        if config.get("calibration.image_name") is not None:
            require(config.get("calibration.image_name") == view["image_name"], "Configured image/calibration name mismatch.")
    color, image_info = image(image_path, "rgb")
    require(color.shape[:2] == (camera.height, camera.width), "ETH3D image/intrinsics dimensions disagree.")
    frame = required(config, "geometry.coordinate_frame")
    world = required(config, "calibration.world_frame")
    camera_frame = (config.get("calibration.camera_frame") if fid == config.get("dataset.frame_id") else None
                    ) or f"eth3d_{required(config, 'dataset.scene')}_camera_{fid}"
    if space == "scan_local":
        require(frame != world, "A local scan frame must differ from world_frame.")
        alignment = read_alignment(alignment_path, cloud_path, frame, world)
    else:
        require(frame == world, "An already-global cloud must use world_frame as geometry.coordinate_frame.")
        alignment = None
    require(camera_frame not in (frame, world), "The image camera needs a distinct coordinate frame.")
    status = config.get("geometry.scan_alignment_status")
    if status is not None:
        expected_status = "supplied_in_mlp_not_applied" if space == "scan_local" else "already_aligned_global"
        require(status == expected_status, "scan_alignment_status contradicts point_cloud_coordinate_space.")
    rotation, qnorm = quaternion_rotation(view["quaternion"])
    extrinsic = np.eye(4)
    extrinsic[:3, :3] = rotation
    extrinsic[:3, 3] = view["translation"]
    camera_pose = RigidTransform(extrinsic, world, camera_frame, "m",
                                f"{label(config, views_path)}: IMAGE_ID={fid}; world-to-camera")
    points, colors, intensity, ply_info = read_ply(cloud_path)
    scale = positive_scale(required(config, "geometry.original_to_m"), "geometry.original_to_m")
    if scale != 1:
        points = points.astype(np.float64) * scale
    metadata = metric_context(config)
    raw_k = camera.matrix.copy()
    raw_k[:2, 2] += 0.5
    metadata.update({
        "original_length_unit": required(config, "geometry.original_length_unit"), "original_to_m": scale,
        "unit_conversion_source": "ETH3D metric laser scan and COLMAP extrinsic convention",
        "image_frame": camera_frame, "image_name": view["image_name"], "image_id": fid,
        "camera_id": view["camera_id"], "color_image_storage": image_info, "ply_storage": ply_info,
        "source_K": raw_k.tolist(), "source_pixel_origin": "top_left_image_corner",
        "pixel_offset_to_internal": [-0.5, -0.5],
        "source_quaternion_wxyz": view["quaternion"].tolist(), "source_quaternion_norm": qnorm,
        "original_translation_unit": "m", "translation_to_m": 1.0,
        "point_cloud_coordinate_space": space,
        "point_cloud_coordinate_basis": (
            "Declared scan_local; ETH3D original raw/clean scan convention and matching MLMesh."
            if space == "scan_local" else "Caller explicitly declares an already-aligned global point cloud."
        ),
        "scan_frame": frame if space == "scan_local" else None, "world_frame": world,
        "quaternion_order": ["qw", "qx", "qy", "qz"], "extrinsic_direction": "world_to_camera",
        "scan_alignment_applied": space == "world",
        "transform_chain": ([f"{world}_from_{frame}"] if space == "scan_local" else []) + [f"{camera_frame}_from_{world}"],
        "calibration_reference": "https://www.eth3d.net/documentation",
        "image_dimensions_verified": True,
        "validity_basis": "Finite XYZ; original points are retained without filtering.",
    })
    metadata["normalizations_applied"].extend([
        "Camera K: cx -= 0.5, cy -= 0.5 once (image corner -> pixel centre).",
        "Normalized near-unit Hamilton quaternion before forming R; norm retained.",
    ])
    if colors is not None:
        metadata["normalizations_applied"].append("PLY uint8 RGB / 255 -> float32 point_colors; original PLY preserved.")
    if scale != 1:
        metadata["normalizations_applied"].append(f"Point coordinates * {scale} -> m.")
    return SpatialData(
        source=source(config, "eth3d", fid,
                      [cloud_path, image_path, cameras_path, views_path] + ([alignment_path] if alignment_path is not None else [])),
        coordinate_frame=frame, unit="m", points=points, point_colors=colors, intensity=intensity,
        color_image=color, intrinsics=camera, transforms=([alignment] if alignment is not None else []) + [camera_pose],
        valid_mask=np.isfinite(points).all(axis=1), metadata=metadata,
        missing_fields={"confidence": "The selected PLY has no confidence property.",
                        "timestamp_s": "No timestamp supplied; frame_id stores the COLMAP image ID."},
    )
