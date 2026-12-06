"""Visualization entry points; never modify scientific coordinates for display."""

from __future__ import annotations

from dataclasses import asdict
import json
from pathlib import Path

import numpy as np

from .core.errors import DataValidationError
from .core.models import Array, ProjectionResult, RigidTransform, SCHEMA_VERSION, SpatialData


def to_open3d(data: SpatialData):
    """Copy metric XYZ and floating RGB to an optional Open3D 0.19 backend.

    No axis flips, rescaling, thinning or geometry computation happen here.
    Import Open3D lazily so importing si3d needs only the base dependencies.
    """
    data.validate()
    if data.points is None or len(data.points) == 0:
        raise DataValidationError("There are no points to save or display.")
    if not np.isfinite(data.points).all():
        raise DataValidationError("Point coordinates must be finite before saving or displaying.")

    import open3d as o3d

    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(np.asarray(data.points, dtype=np.float64))
    if data.point_colors is not None:
        pcd.colors = o3d.utility.Vector3dVector(np.asarray(data.point_colors, dtype=np.float64))
    if data.normals is not None:
        if not np.isfinite(data.normals).all():
            raise DataValidationError("Normals must be finite before saving or displaying.")
        pcd.normals = o3d.utility.Vector3dVector(np.asarray(data.normals, dtype=np.float64))
    return pcd


def _json_value(value):
    """Serialize numeric provenance without embedding the pixel index arrays."""
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    if isinstance(value, Path):
        return value.as_posix()
    raise TypeError(f"Unsupported metadata type: {type(value).__name__}")


def save_point_cloud(data: SpatialData, path: str | Path) -> None:
    """Save binary PLY, numerical NPZ and JSON provenance with the same stem.

    PLY stores XYZ/RGB via Open3D. NPZ retains floating precision, optional raw
    depth and the backprojection maps; load it with allow_pickle=False. JSON
    records units, frame, source, K and backend versions. Existing same-stem
    outputs are replaced, so choose a separate directory to compare runs.
    """
    path = Path(path)
    if path.suffix.lower() != ".ply":
        raise DataValidationError("save_point_cloud currently requires a .ply path.")
    pcd = to_open3d(data)

    import open3d as o3d

    arrays = {"points_m": data.points}
    if data.point_colors is not None:
        arrays["colors_rgb"] = data.point_colors
    if data.depth is not None:
        arrays["depth_raw"] = data.depth
        arrays["depth_to_m"] = np.asarray(data.depth_to_m, dtype=np.float64)
    if data.valid_mask is not None:
        arrays["valid_mask"] = data.valid_mask
    for name in ("normals", "intensity", "confidence"):
        if getattr(data, name) is not None:
            arrays[name] = getattr(data, name)
    for name in ("pixel_uv", "pixel_to_point"):
        if name in data.metadata:
            arrays[name] = np.asarray(data.metadata[name])

    info = {
        "schema_version": SCHEMA_VERSION,
        "source": asdict(data.source),
        "unit": data.unit,
        "coordinate_frame": data.coordinate_frame,
        "point_count": len(data.points),
        "depth_to_m": data.depth_to_m,
        "depth_semantics": data.depth_semantics,
        "rgb_depth_registered": data.rgb_depth_registered,
        "intrinsics": None if data.intrinsics is None else asdict(data.intrinsics),
        "transforms": [asdict(transform) for transform in data.transforms],
        "missing_fields": data.missing_fields,
        "metadata": {
            key: value for key, value in data.metadata.items()
            if key not in ("pixel_uv", "pixel_to_point")
        },
        "array_archive": path.with_suffix(".npz").name,
        "array_keys": list(arrays),
        "numpy_version": np.__version__,
        "open3d_version": o3d.__version__,
    }
    # 先检查元数据能否序列化，避免元数据错误造成一半输出。
    info_text = json.dumps(info, ensure_ascii=False, indent=2, allow_nan=False, default=_json_value)
    path.parent.mkdir(parents=True, exist_ok=True)
    if not o3d.io.write_point_cloud(str(path), pcd, write_ascii=False):
        raise OSError(f"Failed to save point cloud: {path}")
    np.savez_compressed(path.with_suffix(".npz"), **arrays)
    path.with_suffix(".json").write_text(info_text + "\n", encoding="utf-8")


def _cloud_pixel_uv(data: SpatialData) -> np.ndarray:
    uv = np.asarray(data.metadata.get("pixel_uv"))
    if (data.intrinsics is None or uv.shape != (len(data.points), 2)
            or uv.dtype.kind not in "iu"):
        raise DataValidationError("A pixel ROI/detail view requires backprojected pixel_uv and intrinsics.")
    if not ((uv >= 0).all() and (uv[:, 0] < data.intrinsics.width).all()
            and (uv[:, 1] < data.intrinsics.height).all()):
        raise DataValidationError("pixel_uv is outside the source image.")
    return uv


def _display_cloud(
    data: SpatialData, *, roi_uvwh=None, color_mode: str = "depth", normal_radius_m: float = 0.0025,
):
    """Prepare a display copy; ROI and synthetic lighting never alter saved XYZ/RGB."""
    if color_mode not in ("depth", "normals"):
        raise DataValidationError("color_mode must be 'depth' or 'normals'.")
    if (isinstance(normal_radius_m, (bool, np.bool_))
            or not isinstance(normal_radius_m, (int, float, np.integer, np.floating))
            or not np.isfinite(normal_radius_m) or normal_radius_m <= 0):
        raise DataValidationError("normal_radius_m must be finite and positive.")
    pcd = to_open3d(data)
    indices = np.arange(len(data.points))
    roi = None
    if roi_uvwh is not None:
        uv = _cloud_pixel_uv(data)
        roi = np.asarray(roi_uvwh)
        if roi.shape != (4,) or roi.dtype.kind not in "iu":
            raise DataValidationError("roi_uvwh must contain four integers: u, v, width, height.")
        u, v, width, height = map(int, roi)
        if (u < 0 or v < 0 or width <= 0 or height <= 0
                or u + width > data.intrinsics.width or v + height > data.intrinsics.height):
            raise DataValidationError("roi_uvwh must be a positive rectangle inside the source image.")
        indices = np.flatnonzero((uv[:, 0] >= u) & (uv[:, 0] < u + width)
                                & (uv[:, 1] >= v) & (uv[:, 1] < v + height))
        if not len(indices):
            raise DataValidationError("No measured points remain in the display ROI.")
        pcd = pcd.select_by_index(indices.tolist())

    import open3d as o3d

    z = np.asarray(pcd.points)[:, 2]
    lower, upper = np.percentile(z, [1, 99])
    if upper <= lower:
        upper = lower + 1e-6
    if color_mode == "normals":
        if len(z) < 3:
            raise DataValidationError("Normal shading requires at least three measured points.")
        # Estimate directions only. No smoothing, resampling, meshing or hole filling.
        pcd.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=float(normal_radius_m), max_nn=40))
        pcd.orient_normals_towards_camera_location([0, 0, 0])
        light = np.array([-0.4, -0.5, -1.0])
        light /= np.linalg.norm(light)
        shade = 0.2 + 0.8 * np.clip(np.asarray(pcd.normals) @ light, 0, 1)
        colors = np.array([0.64, 0.78, 0.95])[None, :] * shade[:, None]
        pcd.colors = o3d.utility.Vector3dVector(colors)
    elif data.point_colors is None:
        from matplotlib import colormaps

        normalized = np.clip((z - lower) / (upper - lower), 0, 1)
        pcd.colors = o3d.utility.Vector3dVector(colormaps["viridis"](normalized)[:, :3])
    return pcd, indices, {
        "source_point_count": len(data.points), "displayed_points": len(indices),
        "roi_uvwh": None if roi is None else roi.tolist(),
        "color_source": ("estimated normal lighting; synthetic, not measured appearance"
                         if color_mode == "normals" else
                         "registered RGB" if data.point_colors is not None else "camera Z; display only"),
        "normal_radius_m": float(normal_radius_m) if color_mode == "normals" else None,
        "depth_color_limits_m": [float(lower), float(upper)],
        "source_geometry_modified": False, "hole_filling": False,
    }


def save_point_cloud_detail_preview(
    data: SpatialData, path: str | Path, *, roi_uvwh=None, normal_radius_m: float = 0.0025,
) -> dict:
    """Rasterize measured points at their original pixels: local Z and normal lighting.

    All valid ROI points are used, with no display subsampling. Empty pixels stay
    dark. Neither gray texture nor GT masks are used. This is a camera-pixel view
    of existing geometry, not a completed surface or a new depth reconstruction.
    """
    pcd, indices, report = _display_cloud(
        data, roi_uvwh=roi_uvwh, color_mode="normals", normal_radius_m=normal_radius_m,
    )
    if data.depth is None:
        raise DataValidationError("A detail raster requires the original camera depth context.")
    uv = _cloud_pixel_uv(data)[indices]
    u, v, width, height = (report["roi_uvwh"] or
                           [0, 0, data.intrinsics.width, data.intrinsics.height])
    points = np.asarray(pcd.points)
    colors = np.asarray(pcd.colors)
    depth = np.full((height, width), np.nan)
    lighting = np.empty((height, width, 3))
    lighting[:] = [0.035, 0.045, 0.065]
    x, y = uv[:, 0] - u, uv[:, 1] - v
    depth[y, x] = points[:, 2]
    lighting[y, x] = colors

    from matplotlib import colormaps
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.figure import Figure

    figure = Figure(figsize=(13, 6), layout="constrained")
    FigureCanvasAgg(figure)
    first, second = figure.subplots(1, 2)
    plot = first.imshow(np.ma.masked_invalid(depth), cmap=colormaps["viridis"].with_extremes(bad="#090c11"),
                        vmin=report["depth_color_limits_m"][0], vmax=report["depth_color_limits_m"][1],
                        interpolation="nearest")
    figure.colorbar(plot, ax=first, shrink=0.65, label="Camera Z / m (ROI 1-99% range)")
    first.set_title("Local depth | measured points only")
    second.imshow(lighting, interpolation="nearest")
    second.set_title("Normal lighting | same measured points")
    for axis in (first, second):
        axis.axis("off")
    figure.suptitle(
        f"{data.source.dataset} | {data.source.sensor} | frame {data.source.frame_id}\n"
        f"ROI [{u}, {v}, {width}, {height}] | {len(indices):,} points | dark pixels = no point; no hole filling",
        fontsize=11,
    )
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(path, dpi=180)
    figure.clear()
    report.update({"path": path.name, "view": "original camera pixel raster", "sampling": "none"})
    path.with_suffix(".json").write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return report


def show_point_cloud(
    data: SpatialData, *, axis_size_m: float = 0.25, window_name: str = "SI3D colored point cloud",
    roi_uvwh=None, color_mode: str = "depth", normal_radius_m: float = 0.0025,
    point_size: float | None = None, show_axes: bool = True,
) -> None:
    """Show camera XYZ (right/down/forward) and axes without changing points."""
    if (
        isinstance(axis_size_m, (bool, np.bool_))
        or not isinstance(axis_size_m, (int, float, np.integer, np.floating))
        or not np.isfinite(axis_size_m)
        or axis_size_m <= 0
    ):
        raise DataValidationError("axis_size_m must be a finite positive number.")
    if point_size is not None and (
        isinstance(point_size, (bool, np.bool_))
        or not isinstance(point_size, (int, float, np.integer, np.floating))
        or not np.isfinite(point_size) or point_size <= 0
    ):
        raise DataValidationError("point_size must be finite and positive.")
    pcd, _, _ = _display_cloud(data, roi_uvwh=roi_uvwh, color_mode=color_mode, normal_radius_m=normal_radius_m)

    import open3d as o3d

    geometries = [pcd]
    if show_axes:
        geometries.append(o3d.geometry.TriangleMesh.create_coordinate_frame(size=float(axis_size_m), origin=[0, 0, 0]))
    if point_size is not None:
        viewer = o3d.visualization.Visualizer()
        if not viewer.create_window(window_name=window_name, width=1280, height=800):
            raise OSError("Unable to create the Open3D viewer window.")
        try:
            for geometry in geometries:
                viewer.add_geometry(geometry)
            options = viewer.get_render_option()
            options.point_size = float(point_size)
            options.background_color = np.array([0.035, 0.045, 0.065])
            # Normal colors already contain lighting; avoid applying it twice.
            options.light_on = color_mode != "normals"
            control = viewer.get_view_control()
            control.set_lookat(pcd.get_center())
            control.set_front([0, 0, -1])
            control.set_up([0, -1, 0])
            control.set_zoom(0.75)
            viewer.run()
        finally:
            viewer.destroy_window()
        return
    o3d.visualization.draw_geometries(
        geometries, window_name=window_name, width=1280, height=800,
        lookat=pcd.get_center(), front=[0, 0, -1], up=[0, -1, 0], zoom=0.65,
    )


def save_point_cloud_preview(
    data: SpatialData, path: str | Path, *, max_display_points: int = 100_000,
) -> dict:
    """Save two 3D views colored by camera Z; sample only the display copy.

    Coordinates and axis labels stay in the supplied metric frame. Neither
    appearance images nor unverified gray/depth registration supply colors.
    The complete point cloud must be saved separately with save_point_cloud.
    """
    data.validate()
    if data.points is None or len(data.points) == 0 or not np.isfinite(data.points).all():
        raise DataValidationError("A preview requires a nonempty, finite point cloud.")
    if (isinstance(max_display_points, (bool, np.bool_))
            or not isinstance(max_display_points, (int, np.integer)) or max_display_points <= 0):
        raise DataValidationError("max_display_points must be a positive integer.")

    # Agg 不需要桌面窗口；--show 的 Open3D 窗口由调用者另行打开。
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.figure import Figure

    total = len(data.points)
    if total > max_display_points:
        indices = np.sort(np.random.default_rng(0).choice(total, max_display_points, replace=False))
        points = data.points[indices]
    else:
        points = data.points
    lower = data.points.min(axis=0)
    upper = data.points.max(axis=0)
    spans = np.maximum(upper - lower, 1e-6)
    color_lower, color_upper = np.percentile(data.points[:, 2], [1, 99])
    if color_upper <= color_lower:
        color_upper = color_lower + 1e-6

    figure = Figure(figsize=(13, 6), layout="constrained")
    FigureCanvasAgg(figure)
    for position, (elevation, azimuth, title) in enumerate(
        ((-65, -90, "Camera-facing view"), (-30, -55, "Oblique view")), start=1
    ):
        axis = figure.add_subplot(1, 2, position, projection="3d")
        plot = axis.scatter(
            points[:, 0], points[:, 1], points[:, 2], c=points[:, 2],
            cmap="viridis", vmin=color_lower, vmax=color_upper, s=0.35,
            linewidths=0, depthshade=False, rasterized=True,
        )
        axis.set(xlabel="X / m (right)", ylabel="Y / m (down)", zlabel="Z / m (forward)")
        axis.set_xlim(lower[0] - spans[0] * 0.03, upper[0] + spans[0] * 0.03)
        axis.set_ylim(lower[1] - spans[1] * 0.03, upper[1] + spans[1] * 0.03)
        axis.set_zlim(lower[2] - spans[2] * 0.03, upper[2] + spans[2] * 0.03)
        axis.set_box_aspect(spans)
        axis.view_init(elev=elevation, azim=azimuth)
        axis.set_title(title)
        axis.tick_params(labelsize=8)
    figure.colorbar(plot, ax=figure.axes, shrink=0.65, label="Camera Z / m (1-99% display range)")
    figure.suptitle(
        f"{data.source.dataset} | {data.source.sensor} | frame {data.source.frame_id}\n"
        f"{total:,} full points; {len(points):,} displayed | {data.coordinate_frame}", fontsize=11,
    )
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(path, dpi=160)
    figure.clear()
    return {
        "path": path.name, "source_point_count": total, "displayed_points": len(points),
        "max_display_points": int(max_display_points), "sampling": "fixed-seed random subset; seed=0",
        "color_source": "camera Z; display only, not measured RGB or gray",
        "depth_color_limits_m": [float(color_lower), float(color_upper)],
        "source_geometry_modified": False,
    }


def show_coordinate_frames(
    data: SpatialData, frame_poses: list[RigidTransform] | tuple[RigidTransform, ...],
    *, axis_size_m: float = 0.25, window_name: str = "SI3D coordinate frames",
) -> None:
    """Draw points and all frame axes expressed in data.coordinate_frame.

    Every pose is reference_from_frame, where reference is data.coordinate_frame.
    The reference axes stay at identity; each other origin is pose[:3,3].
    Never overlay clouds represented in different coordinate systems directly.
    """
    if (
        isinstance(axis_size_m, (bool, np.bool_))
        or not isinstance(axis_size_m, (int, float, np.integer, np.floating))
        or not np.isfinite(axis_size_m) or axis_size_m <= 0
    ):
        raise DataValidationError("axis_size_m must be a finite positive number.")
    for pose in frame_poses:
        pose.validate()
        if pose.target_frame != data.coordinate_frame or pose.unit != data.unit:
            raise DataValidationError("All frame poses must target the displayed cloud frame in metres.")
    pcd = to_open3d(data)

    import open3d as o3d

    geometries = [pcd, o3d.geometry.TriangleMesh.create_coordinate_frame(size=float(axis_size_m))]
    print(f"Reference axes: {data.coordinate_frame}; origin=[0, 0, 0]")
    for pose in frame_poses:
        axes = o3d.geometry.TriangleMesh.create_coordinate_frame(size=float(axis_size_m))
        axes.transform(pose.matrix)
        geometries.append(axes)
        print(f"Frame axes: {pose.source_frame}; origin in reference={pose.matrix[:3, 3].tolist()}")
    o3d.visualization.draw_geometries(geometries, window_name=window_name, width=1280, height=800)


def save_projection_overlay(
    rgb: Array, projection: ProjectionResult, path: str | Path,
    *, point_colors: Array | None = None, alpha: float = 0.65,
) -> None:
    """Blend z-buffer winner colors onto RGB; numeric depth remains separate.

    Use original input-row RGB [0,1] when supplied, otherwise a camera-Z color
    map. Invalid pixels retain the original image; no splatting or hole filling.
    """
    from PIL import Image

    path = Path(path)
    overlay = make_projection_overlay(rgb, projection, point_colors=point_colors, alpha=alpha)
    path.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(overlay).save(path)


def _projection_rgb(rgb: Array, projection: ProjectionResult) -> np.ndarray:
    array = np.asarray(rgb)
    if array.dtype != np.uint8 or array.shape != (*projection.depth_m.shape, 3):
        raise DataValidationError("Projection RGB must be uint8 (H,W,3) and match the output raster.")
    return array


def _overlay_alpha(alpha: float) -> float:
    if (
        isinstance(alpha, (bool, np.bool_))
        or not isinstance(alpha, (int, float, np.integer, np.floating))
        or not np.isfinite(alpha) or not 0 <= alpha <= 1
    ):
        raise DataValidationError("Overlay alpha must be a finite number in [0,1].")
    return float(alpha)


def _depth_limits(projection: ProjectionResult) -> tuple[float, float]:
    values = projection.depth_m[projection.valid_mask]
    if len(values) == 0:
        return 0.0, 1.0  # display scale only; numerical missing depth remains NaN
    lower, upper = np.percentile(values, [1, 99])
    if upper <= lower:
        upper = lower + max(1.0, abs(float(lower)) * 0.01)
    return float(lower), float(upper)


def colorize_depth(
    projection: ProjectionResult, *, limits_m: tuple[float, float] | None = None,
) -> np.ndarray:
    """Display camera Z using turbo; invalid pixels black, numeric depth unchanged."""
    from matplotlib import colormaps

    projection.validate()
    lower, upper = _depth_limits(projection) if limits_m is None else limits_m
    if not np.isfinite([lower, upper]).all() or upper <= lower:
        raise DataValidationError("Depth color limits must be finite and increasing.")
    output = np.zeros((*projection.depth_m.shape, 3), dtype=np.uint8)
    for start in range(0, len(output), 128):
        mask = projection.valid_mask[start:start + 128]
        values = projection.depth_m[start:start + 128][mask]
        normalized = np.clip((values - lower) / (upper - lower), 0, 1)
        output[start:start + 128][mask] = colormaps["turbo"](normalized, bytes=True)[:, :3]
    return output


def projected_rgb_image(projection: ProjectionResult, point_colors: Array | None = None) -> np.ndarray:
    """Rasterize winner colors from original input rows; background is black."""
    projection.validate()
    if point_colors is None:
        return colorize_depth(projection)
    colors = np.asarray(point_colors)
    if colors.ndim != 2 or colors.shape[1] != 3 or colors.dtype.kind != "f":
        raise DataValidationError("point_colors must be floating (N,3) RGB in [0,1].")
    if projection.point_indices.max() >= len(colors):
        raise DataValidationError("Projection point index is outside point_colors.")
    output = np.zeros((*projection.depth_m.shape, 3), dtype=np.uint8)
    for start in range(0, len(output), 128):
        mask = projection.valid_mask[start:start + 128]
        selected = colors[projection.point_indices[start:start + 128][mask]]
        if not np.isfinite(selected).all() or not ((selected >= 0) & (selected <= 1)).all():
            raise DataValidationError("Selected point colors must be finite RGB in [0,1].")
        output[start:start + 128][mask] = np.rint(selected * 255).astype(np.uint8)
    return output


def _blend_projection(rgb, projection, colors, alpha):
    alpha = _overlay_alpha(alpha)
    rgb = _projection_rgb(rgb, projection)
    output = rgb.copy()
    for start in range(0, len(output), 128):
        mask = projection.valid_mask[start:start + 128]
        original = rgb[start:start + 128][mask].astype(np.float64)
        overlay = colors[start:start + 128][mask].astype(np.float64)
        output[start:start + 128][mask] = np.rint((1 - alpha) * original + alpha * overlay).astype(np.uint8)
    return output


def make_projection_overlay(
    rgb: Array, projection: ProjectionResult, *, point_colors: Array | None = None, alpha: float = 0.65,
) -> np.ndarray:
    """Return a new RGB image with only valid projected pixels blended."""
    projection.validate()
    _projection_rgb(rgb, projection)
    _overlay_alpha(alpha)
    return _blend_projection(rgb, projection, projected_rgb_image(projection, point_colors), alpha)


def save_projection_outputs(
    rgb: Array, projection: ProjectionResult, output_dir: str | Path,
    *, point_colors: Array | None = None, alpha: float = 0.65, preview_width: int = 1200,
) -> dict:
    """Save full-resolution rasters/float64 NPZ plus a labeled comparison preview.

    Display clipping (1-99% camera Z) applies only to colors; no numeric depth or
    winner indices are resampled, filled or quantized. Preview resize is separate.
    """
    from PIL import Image, ImageDraw, ImageFont
    import matplotlib
    from matplotlib import font_manager
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.colorbar import ColorbarBase
    from matplotlib.colors import Normalize
    from matplotlib.figure import Figure

    projection.validate()
    rgb = _projection_rgb(rgb, projection)
    alpha = _overlay_alpha(alpha)
    if isinstance(preview_width, (bool, np.bool_)) or not isinstance(preview_width, (int, np.integer)) or preview_width <= 0:
        raise DataValidationError("preview_width must be a positive integer.")
    output = Path(output_dir)
    output.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(
        output / "projection.npz", depth_m=projection.depth_m,
        valid_mask=projection.valid_mask, point_indices=projection.point_indices,
    )
    Image.fromarray(rgb).save(output / "rgb_source.png")
    Image.fromarray(projection.valid_mask.astype(np.uint8) * 255).save(output / "valid_mask.png")
    width = min(int(preview_width), rgb.shape[1])
    height = max(1, round(rgb.shape[0] * width / rgb.shape[1]))
    preview_size = (width, height)
    previews = [Image.fromarray(rgb).resize(preview_size, Image.Resampling.LANCZOS)]
    projected = projected_rgb_image(projection, point_colors)
    Image.fromarray(projected).save(output / "projected_rgb.png")
    previews.append(Image.fromarray(projected).resize(preview_size, Image.Resampling.LANCZOS))
    overlay = _blend_projection(rgb, projection, projected, alpha)
    Image.fromarray(overlay).save(output / "rgb_overlay.png")
    previews.append(Image.fromarray(overlay).resize(preview_size, Image.Resampling.LANCZOS))
    del projected, overlay

    limits = _depth_limits(projection)
    depth_colors = colorize_depth(projection, limits_m=limits)
    Image.fromarray(depth_colors).save(output / "depth_color.png")
    Image.fromarray(_blend_projection(rgb, projection, depth_colors, alpha)).save(output / "depth_overlay.png")
    del depth_colors
    figure = Figure(figsize=(8, 1.2), layout="constrained")
    FigureCanvasAgg(figure)
    axis = figure.add_subplot(111)
    ColorbarBase(axis, cmap=matplotlib.colormaps["turbo"], norm=Normalize(*limits), orientation="horizontal")
    axis.set_xlabel("Camera Z / m (display colors clipped to 1-99%; missing pixels black)")
    figure.savefig(output / "depth_colorbar.png", dpi=150)
    figure.clear()

    # 使用同样的缩放生成三联图；原始分辨率的结果另存于上面的 PNG/NPZ。
    header = 48
    comparison = Image.new("RGB", (3 * width, height + header), "white")
    draw = ImageDraw.Draw(comparison)
    font = ImageFont.truetype(font_manager.findfont("DejaVu Sans"), max(10, min(22, width // 20)))
    color_label = "Laser RGB" if point_colors is not None else "Laser Z colors"
    for index, (preview, title) in enumerate(zip(previews, ("1. Original RGB", f"2. {color_label} projection", "3. Z-buffer winner overlay"))):
        comparison.paste(preview, (index * width, header))
        draw.text((index * width + 8, 10), title, fill="black", font=font)
    comparison.save(output / "comparison.png")
    return {
        "depth_color_limits_m": list(limits), "depth_colormap": "turbo",
        "depth_color_percentiles": [1, 99], "overlay_alpha": alpha,
        "projection_color_source": "input point_colors" if point_colors is not None else "camera Z colormap",
        "preview_size_wh": list(comparison.size),
        "files": ["projection.npz", "rgb_source.png", "projected_rgb.png", "rgb_overlay.png",
                  "depth_color.png", "depth_colorbar.png", "depth_overlay.png", "valid_mask.png", "comparison.png"],
    }
