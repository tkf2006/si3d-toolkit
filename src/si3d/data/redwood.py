"""Open3D SampleRedwoodRGBDImages adapter; native depth is never resampled."""

from __future__ import annotations

import numpy as np

from ..config import RunConfig
from ..core.models import CameraIntrinsics, SpatialData
from ._common import (frame_path, geometry_frame, image, input_path, label, metric_context,
                      numeric, positive_scale, read_json, require, required, selected_id, source)


def load_redwood(config: RunConfig, *, frame_id: str | None = None) -> SpatialData:
    fid = selected_id(config, frame_id)
    overridden = frame_id is not None
    rgb_path = frame_path(config, "rgb", fid, overridden)
    depth_path = frame_path(config, "depth", fid, overridden)
    calibration_path = input_path(config, "intrinsics")
    pairing_path = input_path(config, "pairing")
    matches = []
    for line in pairing_path.read_text(encoding="utf-8-sig").splitlines():
        if not line.strip() or line.lstrip().startswith("#"):
            continue
        parts = line.split()
        require(len(parts) == 2, f"Invalid Redwood pairing row: {line}")
        matches.append(tuple((pairing_path.parent / item).resolve() for item in parts))
    require((depth_path, rgb_path) in matches, f"RGB/depth pair not declared by {pairing_path}: frame {fid}")
    raw = read_json(calibration_path)
    require(all(key in raw for key in ("width", "height", "intrinsic_matrix")),
            f"Missing intrinsics fields: {calibration_path}")
    # Open3D's intrinsic_matrix flat array is column-major.
    k = numeric(raw["intrinsic_matrix"], (9,), "intrinsic_matrix").reshape(3, 3, order="F")
    camera = CameraIntrinsics(raw["width"], raw["height"], k, "PINHOLE", label(config, calibration_path))
    if config.get("camera.K") is not None:
        require(bool(np.allclose(k, numeric(config.get("camera.K"), (3, 3), "camera.K"), rtol=0, atol=1e-8)),
                "Redwood file/config intrinsics disagree.")
    color, color_info = image(rgb_path, "rgb")
    depth, depth_info = image(depth_path, "depth")
    scale = positive_scale(required(config, "camera.depth_to_m"), "camera.depth_to_m")
    semantics = required(config, "camera.depth_semantics")
    registered = required(config, "camera.rgb_depth_registered")
    coordinate_frame = geometry_frame(config, fid)
    metadata = metric_context(config)
    metadata.update({
        "source_K": k.tolist(), "source_intrinsic_array_order": "column_major",
        "source_pixel_origin": "top_left_pixel_center_0", "pixel_offset_to_internal": [0, 0],
        "image_frame": coordinate_frame,
        "color_image_storage": color_info, "depth_storage": depth_info,
        "original_length_unit": "mm", "original_to_m": 0.001,
        "original_depth_unit": required(config, "camera.original_depth_unit"),
        "unit_conversion_source": required(config, "camera.depth_scale_source"),
        "depth_scale_source": required(config, "camera.depth_scale_source"),
        "depth_invalid_values": [0], "rgb_depth_registration_basis": config.get("camera.registration_basis"),
        "validity_basis": "Finite, positive raw depth; zero is the declared invalid code.",
    })
    return SpatialData(
        source=source(config, "redwood", fid, [rgb_path, depth_path, calibration_path, pairing_path]),
        coordinate_frame=coordinate_frame, unit="m",
        depth=depth, color_image=color, intrinsics=camera,
        valid_mask=np.isfinite(depth) & (depth > 0), depth_to_m=scale,
        depth_semantics=semantics, rgb_depth_registered=registered, metadata=metadata,
        missing_fields={
            "transforms": "Trajectory logs exist, but their direction/reference has not been verified; no pose assumed.",
            "confidence": "No per-pixel confidence is supplied in this sample.",
        },
    )
