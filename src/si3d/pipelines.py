"""Explicit end-to-end workflows. No downloads or execution happen on import."""

from __future__ import annotations

from dataclasses import asdict
import json
from pathlib import Path

from .config import RunConfig
from .core.errors import ConfigurationError, DataValidationError, PendingImplementationError

WORKFLOWS = {
    "depth_to_cloud": "data.load_spatial_data -> transforms.backproject_rgbd -> PLY/NPZ/JSON and 3D preview",
    "rgbd_to_cloud": "registered RGB-D -> metric colored cloud -> PLY/NPZ/JSON and previews",
    "laser_to_rgb": "week 2: data.load_eth3d -> transform chain -> project_to_image -> overlay/depth",
    "inspect_dataset": "week 1: selected data reader -> validate -> source/shape/units summary",
    "geometry_measurement": "week 4: load -> preprocess -> fit -> refine -> distances -> CSV",
    "registration": "week 5: load views -> normals -> ICP -> metrics -> visualization",
    "benchmark": "week 6: perturbation grid -> repetitions -> profiling -> CSV/trends",
    "global_registration": "week 7: FPFH/RANSAC -> ICP -> compare",
    "tsdf": "week 7: verified RGB-D and poses -> TSDF -> surface",
    "profile_adapter": "week 8: verified profile format -> unified object",
    "abc_reference": "week 8: selected CAD -> sampling -> known-geometry checks",
}


def run_workflow(config: RunConfig) -> None:
    """Connect the documented modules here as each milestone is implemented.

    Depth backprojection and ETH3D projection are connected; reserved workflows stop explicitly.
    """
    task = config.values["task"]
    if task not in WORKFLOWS:
        raise ConfigurationError(f"Unknown task: {task!r}")
    if task == "laser_to_rgb":
        run_laser_to_rgb(config)
        return
    if task in ("depth_to_cloud", "rgbd_to_cloud"):
        run_depth_to_cloud(config)
        return
    raise PendingImplementationError(f"pipeline.{task}", WORKFLOWS[task])


def run_depth_to_cloud(
    config: RunConfig, *, frame_id: str | None = None, output_dir: str | Path | None = None,
    max_depth_m: float | None = None, max_display_points: int = 100_000,
) -> dict:
    """Read a depth frame, backproject all valid pixels, check and save it.

    XYZ-IBD supplies the per-frame K and depth scale through its reader; no
    dataset-specific backprojection formula is needed. Gray appearance stays
    separate when its registration is unknown. Validation measures algebraic
    consistency, not independent calibration or physical measurement accuracy.
    """
    import numpy as np

    from .data import load_spatial_data
    from .data.inspection import save_preview
    from .transforms import backproject_rgbd
    from .visualization import save_point_cloud, save_point_cloud_preview

    if (isinstance(max_display_points, (bool, np.bool_))
            or not isinstance(max_display_points, (int, np.integer)) or max_display_points <= 0):
        raise DataValidationError("max_display_points must be a positive integer.")
    if max_depth_m is None:
        max_depth_m = config.get("parameters.max_depth_m")
    print("Reading depth and per-frame camera parameters...", flush=True)
    frame = load_spatial_data(config, frame_id=frame_id)
    cloud = backproject_rgbd(frame, max_depth_m=max_depth_m)
    if len(cloud.points) == 0:
        raise DataValidationError("No valid depth remains after filtering.")

    uv = cloud.metadata["pixel_uv"]
    u, v = uv[:, 0], uv[:, 1]
    expected_depth_m = frame.depth.astype(np.float64) * frame.depth_to_m
    expected_mask = np.isfinite(expected_depth_m) & (expected_depth_m > 0)
    if frame.valid_mask is not None:
        expected_mask &= frame.valid_mask
    invalid_codes = frame.metadata.get("depth_invalid_values")
    if invalid_codes is not None:
        expected_mask &= ~np.isin(frame.depth, invalid_codes)
    if max_depth_m is not None:
        expected_mask &= expected_depth_m <= max_depth_m
    expected_uv = np.column_stack(np.nonzero(expected_mask))[:, ::-1]
    indices = cloud.metadata["pixel_to_point"]
    if frame.color_image is not None:
        expected_colors = frame.color_image[v, u].astype(np.float64) / 255.0
        if not np.array_equal(cloud.point_colors, expected_colors):
            raise DataValidationError("Point RGB does not match the registered source pixels.")
    maps_valid = (
        np.array_equal(cloud.valid_mask, expected_mask)
        and len(cloud.points) == int(expected_mask.sum())
        and np.array_equal(uv, expected_uv)
        and np.array_equal(indices[v, u], np.arange(len(cloud.points)))
        and np.all(indices[~cloud.valid_mask] == -1)
    )
    x, y, z = cloud.points.T
    k = frame.intrinsics.matrix
    recovered = np.column_stack((k[0, 0] * x / z + k[0, 2], k[1, 1] * y / z + k[1, 2]))
    error_px = float(np.max(np.abs(recovered - uv)))
    error_z = float(np.max(np.abs(z - expected_depth_m[v, u])))
    if (not maps_valid or not np.isfinite(error_px) or error_px > 1e-9
            or not np.isfinite(error_z) or error_z > 1e-12):
        raise DataValidationError("Depth backprojection failed its pixel/depth consistency checks.")

    if output_dir is None:
        output_dir = config.path(config.get("output_dir") or "outputs/depth_to_cloud")
    output = Path(output_dir).expanduser().resolve() / f"frame_{cloud.source.frame_id}"
    print(f"Saving {len(cloud.points):,} full points and display previews...", flush=True)
    save_point_cloud(cloud, output / "cloud.ply")
    save_preview(frame, output / "input_preview.png")
    display = save_point_cloud_preview(cloud, output / "point_cloud.png", max_display_points=max_display_points)
    report = {
        "status": "numerically_checked_pending_visual_review",
        # JSON 将 tuple 读回为 list；返回的摘要也使用同一表示。
        "source": asdict(cloud.source) | {"files": list(cloud.source.files)},
        "config_source": str(config.source),
        "coordinate_frame": cloud.coordinate_frame, "unit": cloud.unit,
        "image_size_wh": [int(frame.intrinsics.width), int(frame.intrinsics.height)],
        "intrinsics": k.tolist(), "depth_to_m": frame.depth_to_m,
        "depth_semantics": frame.depth_semantics, "max_depth_m": max_depth_m,
        "point_count": len(cloud.points), "all_valid_pixels_backprojected": True,
        "valid_pixel_ratio": float(cloud.valid_mask.mean()),
        "camera_z_range_m": [float(z.min()), float(z.max())],
        "point_bounds_m": [cloud.points.min(axis=0).tolist(), cloud.points.max(axis=0).tolist()],
        "point_color_source": "registered RGB" if cloud.point_colors is not None else None,
        "gray_depth_registered": cloud.metadata.get("gray_depth_registered"),
        "validation": {
            "pixel_maps_consistent": bool(maps_valid), "max_reprojection_error_px": error_px,
            "max_depth_error_m": error_z, "independent_calibration_verified": False,
            "scope": "pixel/index/depth algebraic consistency; no physical accuracy claim",
        },
        "display": display,
        "files": ["cloud.ply", "cloud.npz", "cloud.json", "input_preview.png", "point_cloud.png", "summary.json"],
    }
    (output / "summary.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8"
    )
    print(f"Point count: {len(cloud.points):,}; valid pixels: {cloud.valid_mask.mean():.2%}")
    print(f"Camera Z range: {z.min():.6f} - {z.max():.6f} m")
    print(f"Max pixel round-trip error: {error_px:.3e} px; max depth difference: {error_z:.3e} m")
    print(f"Coordinate frame: {cloud.coordinate_frame}")
    print(f"Saved: {output}")
    return {"output_dir": str(output), "summary": report, "cloud": cloud}


def run_laser_to_rgb(
    config: RunConfig, *, frame_id: str | None = None, output_dir: str | Path | None = None,
    chunk_size: int | None = None, overlay_alpha: float | None = None,
) -> dict:
    """Project the complete ETH3D PLY onto its associated undistorted image.

    Input-row indices remain original PLY vertex indices. Coordinate conversion
    happens inside the chunked projector; no full transformed cloud is copied.
    Output generation does not assert independent physical calibration accuracy.
    """
    import numpy as np

    from .data import load_spatial_data
    from .transforms import compose_transform_chain, eth3d_camera_chain, project_to_image
    from .visualization import save_projection_outputs

    if config.get("dataset.name") != "eth3d":
        raise ConfigurationError("laser_to_rgb currently requires the ETH3D adapter.")
    if config.get("parameters.pixel_rounding") not in (None, "floor_uv_plus_half"):
        raise ConfigurationError("Supported pixel_rounding is floor_uv_plus_half.")
    if config.get("parameters.same_pixel_policy") not in (None, "nearest_z"):
        raise ConfigurationError("Supported same_pixel_policy is nearest_z.")
    if chunk_size is None:
        chunk_size = config.get("parameters.projection_chunk_size")
    if chunk_size is None:
        chunk_size = 200_000
    if overlay_alpha is None:
        overlay_alpha = config.get("parameters.overlay_alpha")
    if overlay_alpha is None:
        overlay_alpha = 0.65

    print("Reading the complete ETH3D scan and associated RGB/calibration...", flush=True)
    data = load_spatial_data(config, frame_id=frame_id)
    steps = eth3d_camera_chain(data)
    camera_from_scan = compose_transform_chain(steps)
    if data.color_image is None or data.intrinsics is None:
        raise DataValidationError("ETH3D projection requires an associated RGB image and intrinsics.")
    if camera_from_scan.target_frame != data.metadata.get("image_frame"):
        raise DataValidationError("Projection target frame does not match the associated image frame.")
    print(f"Projecting all {len(data.points):,} points into {data.intrinsics.width}x{data.intrinsics.height} pixels...", flush=True)
    projection = project_to_image(data, data.intrinsics, camera_from_scan, chunk_size=chunk_size)
    if not projection.valid_mask.any():
        raise DataValidationError("No points project into this image; inspect the calibration and input coordinates.")

    if output_dir is None:
        configured_output = config.get("output_dir")
        root = config.path(configured_output if configured_output is not None else "outputs/eth3d")
        output = root / f"view_{data.source.frame_id}"
    else:
        output = Path(output_dir).expanduser().resolve()
    print("Saving full-resolution numerical arrays, overlays and comparison preview...", flush=True)
    display = save_projection_outputs(
        data.color_image, projection, output, point_colors=data.point_colors, alpha=overlay_alpha
    )
    values = projection.depth_m[projection.valid_mask]
    report = {
        "status": "generated_pending_visual_review", "source": asdict(data.source),
        "config_source": str(config.source), "source_point_count": len(data.points),
        "all_input_points_processed": True,
        "image_id": data.metadata["image_id"], "image_name": data.metadata["image_name"],
        "camera_id": data.metadata["camera_id"],
        "image_size_wh": [int(data.intrinsics.width), int(data.intrinsics.height)],
        "source_K": data.metadata["source_K"], "internal_K": data.intrinsics.matrix.tolist(),
        "source_quaternion_wxyz": data.metadata["source_quaternion_wxyz"],
        "source_quaternion_norm": data.metadata["source_quaternion_norm"],
        "transform_chain": [asdict(item) | {"matrix": item.matrix.tolist()} for item in steps],
        "projection": projection.metadata, "display": display,
        "valid_pixel_count": int(projection.valid_mask.sum()),
        "valid_pixel_ratio": float(projection.valid_mask.mean()),
        "camera_z_range_m": [float(values.min()), float(values.max())],
        "numerical_archive": "projection.npz",
        "array_dtypes": {"depth_m": str(projection.depth_m.dtype), "valid_mask": str(projection.valid_mask.dtype),
                         "point_indices": str(projection.point_indices.dtype)},
        "visual_review": "Check cabinet, pipe elbows and board edges in comparison.png and full-resolution overlays.",
        "occlusion_limit": "Nearest input point per raster pixel only; no continuous-surface mesh/splat visibility test.",
        "numpy_version": np.__version__,
    }
    (output / "summary.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8"
    )
    print(f"Image: {report['image_name']}; CAMERA_ID={report['camera_id']}")
    print(f"Camera frame: {projection.camera_frame}")
    print(f"Valid pixels: {report['valid_pixel_count']}/{projection.depth_m.size} ({report['valid_pixel_ratio']:.2%})")
    print(f"Camera Z range: {values.min():.6f} - {values.max():.6f} m")
    print(f"Z-buffer discarded candidates: {projection.metadata['stats']['zbuffer_discarded_points']}")
    print(f"Saved: {output.resolve()}")
    return {"output_dir": str(output.resolve()), "summary": report}
