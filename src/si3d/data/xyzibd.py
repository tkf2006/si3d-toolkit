"""Sensor-specific XYZ-IBD/BOP adapter, with per-frame scale and camera metadata."""

from __future__ import annotations

import numpy as np

from ..config import RunConfig
from ..core.models import CameraIntrinsics, RigidTransform, SpatialData
from ._common import (frame_path, geometry_frame, image, input_path, label, metric_context,
                      numeric, positive_scale, read_json, require, required, selected_id, source)


def load_xyzibd(config: RunConfig, *, frame_id: str | None = None) -> SpatialData:
    fid = selected_id(config, frame_id)
    sensor = required(config, "dataset.sensor")
    calibration_path = input_path(config, "scene_camera")
    require(calibration_path.name == f"scene_camera_{sensor}.json",
            f"Sensor/calibration file mismatch: {sensor}, {calibration_path.name}")
    depth_path = frame_path(config, "depth", fid, frame_id is not None)
    require(depth_path.parent.name == f"depth_{sensor}", "Depth directory does not match dataset.sensor.")
    require(depth_path.parent.parent == calibration_path.parent, "Depth and calibration belong to different scene directories.")
    records = read_json(calibration_path)
    key = str(int(fid))
    require(key in records, f"Missing camera record {key} for frame {fid}: {calibration_path}")
    record = records[key]
    require(isinstance(record, dict) and "cam_K" in record, f"Missing cam_K in {calibration_path}, record {key}")
    scale_mm = positive_scale(record.get("depth_scale"), f"{calibration_path.name}[{key}].depth_scale")
    depth, depth_info = image(depth_path, "depth")
    # The calibration is per-frame. Config K/depth_scale are only the default
    # sample snapshot and must not override later frames' camera records.
    k = numeric(record["cam_K"], (3, 3), f"cam_K[{key}]")
    camera = CameraIntrinsics(depth.shape[1], depth.shape[0], k, "PINHOLE",
                              f"{label(config, calibration_path)}: record {key}.cam_K")
    color = gray = None
    image_info = None
    paths = [depth_path, calibration_path]
    metadata = metric_context(config)
    if config.get("inputs.image") is not None:
        image_path = frame_path(config, "image", fid, frame_id is not None)
        require(image_path.parent.parent == calibration_path.parent, "Image and calibration belong to different scene directories.")
        kind = required(config, "camera.image_kind")
        require(image_path.parent.name == f"{kind}_{sensor}", "Image directory does not match image_kind/sensor.")
        appearance, image_info = image(image_path, kind)
        require(appearance.shape[:2] == depth.shape, "XYZ-IBD image/depth dimensions disagree.")
        if kind == "gray":
            gray = appearance
        else:
            color = appearance
        paths.append(image_path)
        if image_info.get("normalization"):
            metadata["normalizations_applied"].append(image_info["normalization"])
    coordinate_frame = geometry_frame(config, fid)
    transforms = []
    pose_pair = None
    for rotation_key, translation_key in (("R_w2c", "t_w2c"), ("cam_R_w2c", "cam_t_w2c")):
        present = [rotation_key in record, translation_key in record]
        require(all(present) or not any(present), f"Incomplete world-to-camera pose in record {key}")
        if all(present):
            require(pose_pair is None, f"Ambiguous duplicate pose key pairs in record {key}")
            pose_pair = (rotation_key, translation_key)
    if pose_pair is not None:
        rotation_key, translation_key = pose_pair
        matrix = np.eye(4)
        matrix[:3, :3] = numeric(record[rotation_key], (3, 3), rotation_key)
        raw_t = numeric(record[translation_key], (3,), translation_key)
        matrix[:3, 3] = raw_t * 0.001
        world_frame = f"xyzibd_{required(config, 'dataset.subset')}_{required(config, 'dataset.scene')}_{sensor}_world"
        transforms.append(RigidTransform(matrix, world_frame, coordinate_frame, "m",
            f"{label(config, calibration_path)}[{key}].{rotation_key}/{translation_key}; t_mm * 0.001"))
        metadata.update({"pose_keys": list(pose_pair), "source_translation": raw_t.tolist(),
                         "original_translation_unit": "mm", "translation_to_m": 0.001})
        metadata["normalizations_applied"].append("World-to-camera translation: mm * 0.001 -> m; rotation unchanged.")
    metadata.update({
        "capture_type": required(config, "dataset.capture_type"),
        "sensor": sensor, "camera_record_key": key, "source_K": k.tolist(),
        "source_pixel_origin": "top_left_pixel_center_0", "pixel_offset_to_internal": [0, 0],
        "original_length_unit": "mm", "original_to_m": 0.001,
        "original_depth_unit": f"{scale_mm:g} mm per raw count",
        "unit_conversion_source": "BOP dataset format: depth_scale yields millimetres; translations in millimetres.",
        "depth_scale_source": f"{label(config, calibration_path)}[{key}].depth_scale",
        "depth_scale_to_mm": scale_mm, "depth_invalid_values": [0],
        "depth_storage": depth_info, "appearance_storage": image_info,
        "image_frame": f"xyzibd_{sensor}_appearance_{fid}",
        "gray_depth_registered": config.get("camera.image_depth_registered") if gray is not None else None,
        "cross_sensor_pixel_alignment": "not assumed",
        "validity_basis": "Finite, positive raw depth; zero is the declared invalid code.",
    })
    return SpatialData(
        source=source(config, "xyzibd", fid, paths), coordinate_frame=coordinate_frame, unit="m",
        depth=depth, color_image=color, gray_image=gray, intrinsics=camera, transforms=transforms,
        valid_mask=np.isfinite(depth) & (depth > 0), depth_to_m=scale_mm / 1000,
        depth_semantics=required(config, "camera.depth_semantics"),
        rgb_depth_registered=config.get("camera.rgb_depth_registered") if color is not None else None,
        metadata=metadata,
        missing_fields={"confidence": "No confidence map is supplied by the selected sensor files.",
                        "metadata.gray_depth_registered": "Pixel registration has not been independently verified."}
                        if gray is not None and metadata["gray_depth_registered"] is None else {},
    )
