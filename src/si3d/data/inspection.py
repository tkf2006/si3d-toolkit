"""Inspect unified objects without running reconstruction, filtering or registration."""

from __future__ import annotations

from dataclasses import asdict
from pathlib import Path

import numpy as np

from ..core.models import SpatialData


def summarize(data: SpatialData) -> dict:
    """Return JSON-ready dimensions, counts, provenance and missing information."""
    shapes, dtypes = {}, {}
    for name in ("points", "point_colors", "color_image", "gray_image", "depth", "valid_mask", "confidence", "intensity"):
        array = getattr(data, name)
        shapes[name] = list(array.shape) if array is not None else None
        dtypes[name] = str(array.dtype) if array is not None else None
    result = {
        "object_type": type(data).__name__, "source": asdict(data.source),
        "coordinate_frame": data.coordinate_frame, "unit": data.unit,
        "array_shapes": shapes, "array_dtypes": dtypes,
        "point_count": len(data.points) if data.points is not None else None,
        "finite_point_count": None, "point_bounds_m": None,
        "valid_depth_ratio": None, "valid_depth_count": None, "depth_range_m": None,
        "depth_to_m": data.depth_to_m, "depth_semantics": data.depth_semantics,
        "rgb_depth_registered": data.rgb_depth_registered,
        "intrinsics": None, "transforms": [],
        "missing_fields": dict(data.missing_fields), "metadata": data.metadata,
    }
    if data.intrinsics is not None:
        k = data.intrinsics
        result["intrinsics"] = {"model": k.model, "width": int(k.width), "height": int(k.height),
                                "matrix": k.matrix.tolist(), "source": k.source}
    for transform in data.transforms:
        result["transforms"].append({
            "source_frame": transform.source_frame, "target_frame": transform.target_frame,
            "matrix": transform.matrix.tolist(), "unit": transform.unit, "provenance": transform.provenance,
        })
    if data.depth is not None:
        mask = np.isfinite(data.depth) & (data.depth > 0)
        if data.valid_mask is not None:
            mask &= data.valid_mask
        count = int(np.count_nonzero(mask))
        result.update(valid_depth_count=count, valid_depth_ratio=count / data.depth.size)
        if count:
            positive = data.depth[mask]
            result["depth_range_m"] = [float(positive.min()) * data.depth_to_m,
                                       float(positive.max()) * data.depth_to_m]
    if data.points is not None:
        count = 0
        lower, upper = np.full(3, np.inf), np.full(3, -np.inf)
        for start in range(0, len(data.points), 200_000):
            chunk = data.points[start:start + 200_000]
            finite = np.isfinite(chunk).all(axis=1)
            count += int(finite.sum())
            if finite.any():
                lower = np.minimum(lower, chunk[finite].min(axis=0))
                upper = np.maximum(upper, chunk[finite].max(axis=0))
        result["finite_point_count"] = count
        result["point_bounds_m"] = [lower.tolist(), upper.tolist()] if count else None
    return result


def save_preview(data: SpatialData, path: Path, *, max_display_points: int = 30000) -> dict:
    """Render source appearance/depth/scan; point thinning is display-only."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    path.parent.mkdir(parents=True, exist_ok=True)
    figure = plt.figure(figsize=(13, 5), layout="constrained")
    appearance = data.color_image if data.color_image is not None else data.gray_image
    first = figure.add_subplot(1, 2, 1)
    if appearance is not None:
        first.imshow(appearance, cmap="gray" if appearance.ndim == 2 else None)
        first.set_title(f"Source {'RGB' if appearance.ndim == 3 else 'gray'} | {appearance.shape[1]} x {appearance.shape[0]}")
    else:
        first.text(0.5, 0.5, "No appearance supplied", ha="center")
    first.axis("off")
    shown = 0
    if data.depth is not None:
        second = figure.add_subplot(1, 2, 2)
        mask = data.valid_mask if data.valid_mask is not None else np.isfinite(data.depth) & (data.depth > 0)
        display = data.depth.astype(np.float64) * data.depth_to_m
        masked = np.ma.array(display, mask=~mask)
        limits = np.percentile(display[mask], [1, 99]) if mask.any() else [0, 1]
        if limits[1] <= limits[0]:
            limits = [limits[0], limits[0] + 1]
        cmap = plt.get_cmap("viridis").with_extremes(bad="black")
        plot = second.imshow(masked, cmap=cmap, vmin=limits[0], vmax=limits[1])
        figure.colorbar(plot, ax=second, label="m (display only; 1-99% color range)")
        second.set_title(f"Raw depth displayed in m | valid {mask.mean():.2%}")
        second.axis("off")
    elif data.points is not None:
        second = figure.add_subplot(1, 2, 2, projection="3d")
        step = max(1, int(np.ceil(len(data.points) / max_display_points)))
        points = data.points[::step]
        finite = np.isfinite(points).all(axis=1)
        points = points[finite]
        colors = data.point_colors[::step][finite] if data.point_colors is not None else points[:, 2]
        shown = len(points)
        if shown:
            second.scatter(points[:, 0], points[:, 1], points[:, 2], c=colors, s=0.4, rasterized=True)
            spans = np.ptp(points, axis=0)
            second.set_box_aspect(np.maximum(spans, 1e-6))
        second.set(xlabel="X / m", ylabel="Y / m", zlabel="Z / m")
        second.set_title(f"Original scan coordinates\n{len(data.points):,} loaded; {shown:,} displayed")
    figure.suptitle(f"{data.source.dataset} | {data.source.scene} | {data.source.sensor} | frame/view {data.source.frame_id}")
    figure.savefig(path, dpi=140)
    plt.close(figure)
    return {"path": path.as_posix(), "displayed_points": shown, "source_geometry_modified": False}
