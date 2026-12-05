"""Inspectable NumPy backprojection, rigid transforms and z-buffer projection."""

from __future__ import annotations

from copy import deepcopy
from dataclasses import asdict, replace
from collections.abc import Sequence

import numpy as np

from ..core.errors import DataValidationError
from ..core.models import Array, CameraIntrinsics, ProjectionResult, RigidTransform, SpatialData


def backproject_rgbd(data: SpatialData, *, max_depth_m: float | None = None) -> SpatialData:
    """Raw depth * depth_to_m -> (N,3) points in camera frame, metres.

    Initial scope: undistorted zero-skew PINHOLE and depth_semantics='z'.
    K uses top-left pixel centre as (0,0), with u=column and v=row.
    Explicitly reject unsupported 'range' until conversion is implemented.
    Filter non-finite, nonpositive, source-declared invalid and masked depths.
    An optional upper bound is inclusive. Return a new object, retaining raw
    depth, source metadata and the original camera coordinate frame.

    metadata['pixel_uv'][i] is the (u, v) source pixel of points[i].
    metadata['pixel_to_point'][v, u] is its point index, or -1 if invalid.
    Pixels/points follow row-major order. An all-invalid frame returns (0, 3)
    points and, when RGB is supplied, (0, 3) colors.

    RGB must be uint8 RGB and explicitly registered. Reject unregistered RGB
    rather than silently assigning colors. Depth-only input remains supported.
    """
    if max_depth_m is not None:
        if (
            isinstance(max_depth_m, (bool, np.bool_))
            or not isinstance(max_depth_m, (int, float, np.integer, np.floating))
            or not np.isfinite(max_depth_m)
            or max_depth_m <= 0
        ):
            raise DataValidationError("max_depth_m must be a finite positive number or None.")
        max_depth_m = float(max_depth_m)

    # 在副本上校验和生成结果，原始数组及其来源信息保留。
    result = deepcopy(data)
    result.validate()
    if result.depth is None or result.intrinsics is None:
        raise DataValidationError("Backprojection requires depth and intrinsics.")
    if result.depth_semantics != "z":
        raise DataValidationError("Backprojection currently supports only camera Z depth, not range.")

    rgb = result.color_image
    if rgb is not None:
        if result.rgb_depth_registered is not True:
            raise DataValidationError("RGB/depth registration must be explicitly verified.")
        if rgb.dtype != np.uint8:
            raise DataValidationError("Backprojection currently expects uint8 RGB color_image.")

    # 转成浮点后乘换算系数，避免改写原始深度或进行整数运算。
    raw = result.depth
    with np.errstate(over="ignore", invalid="ignore"):
        depth_m = raw.astype(np.float64) * result.depth_to_m
    valid = np.isfinite(depth_m) & (depth_m > 0)
    invalid_codes = result.metadata.get("depth_invalid_values", [])
    if invalid_codes is not None:
        valid &= ~np.isin(raw, invalid_codes)
    if result.valid_mask is not None:
        valid &= result.valid_mask
    if max_depth_m is not None:
        valid &= depth_m <= max_depth_m

    # nonzero 按行优先返回 (行, 列)，即 (v, u)。
    v, u = np.nonzero(valid)
    z = depth_m[v, u]
    k = result.intrinsics.matrix
    fx, fy = k[0, 0], k[1, 1]
    cx, cy = k[0, 2], k[1, 2]
    with np.errstate(over="ignore", invalid="ignore", divide="ignore"):
        points = np.column_stack(((u - cx) * z / fx, (v - cy) * z / fy, z))
    if not np.isfinite(points).all():
        raise DataValidationError("Backprojection produced non-finite coordinates; check depth scale and K.")

    # 坐标和颜色使用同一组索引，保证逐点对应；读取器已解码为 RGB。
    result.points = points
    result.point_colors = None if rgb is None else rgb[v, u].astype(np.float64) / 255.0
    result.valid_mask = valid
    result.normals = None
    result.intensity = None

    # 保存点到像素、像素到点两种查找方式；无效像素保持 -1。
    pixel_to_point = np.full(raw.shape, -1, dtype=np.int64)
    pixel_to_point[v, u] = np.arange(len(points), dtype=np.int64)
    result.metadata["pixel_uv"] = np.column_stack((u, v))
    result.metadata["pixel_to_point"] = pixel_to_point
    result.metadata["backprojection"] = {
        "method": "numpy_pinhole_z",
        "max_depth_m": max_depth_m,
        "max_depth_inclusive": True,
        "pixel_uv_order": ["u", "v"],
        "point_order": "row-major valid pixels",
    }
    result.validate()
    return result


def transform_points(
    points: Array, transform: RigidTransform, *, source_frame: str, unit: str
) -> Array:
    """Transform one (3,) point or an (N,3) array, preserving that shape.

    The caller explicitly supplies the input frame and unit. Inputs must be
    finite real numbers. Output is a new float64 array in transform.target_frame.
    Work in chunks to avoid full-size temporary float64 copies for laser scans.
    """
    transform.validate()
    if source_frame != transform.source_frame:
        raise DataValidationError(f"Source frame mismatch: {source_frame!r} != {transform.source_frame!r}.")
    if unit != "m" or unit != transform.unit:
        raise DataValidationError("Points and transform translation must both use metres (unit='m').")
    try:
        array = np.asarray(points)
    except (TypeError, ValueError) as exc:
        raise DataValidationError("Points must be a real (3,) or (N,3) array.") from exc
    if array.dtype.kind not in "iuf" or not (
        array.shape == (3,) or (array.ndim == 2 and array.shape[1] == 3)
    ):
        raise DataValidationError("Points must be a real (3,) or (N,3) array.")
    single = array.ndim == 1
    rows = array.reshape(-1, 3)
    output = np.empty(rows.shape, dtype=np.float64)
    rotation, translation = transform.matrix[:3, :3], transform.matrix[:3, 3]
    for start in range(0, len(rows), 200_000):
        block = np.asarray(rows[start:start + 200_000], dtype=np.float64)
        if not np.isfinite(block).all():
            raise DataValidationError("transform_points requires finite coordinates.")
        with np.errstate(over="ignore", invalid="ignore"):
            moved = block @ rotation.T + translation
        if not np.isfinite(moved).all():
            raise DataValidationError("Rigid transform produced non-finite coordinates.")
        output[start:start + len(block)] = moved
    return output[0] if single else output


def _transform_record(transform: RigidTransform) -> dict:
    record = asdict(transform)
    record["matrix"] = transform.matrix.tolist()
    return record


def transform_point_cloud(data: SpatialData, transform: RigidTransform) -> SpatialData:
    """Apply p_target = R @ p_source + t; return a new object in target_frame.

    Preserve point ordering/attributes; invalid XYZ rows stay in place as NaN.
    Rotate normals without translation. transforms is the calibration registry;
    metadata['transform_history'] separately records only executed transforms.

    Return a points-only geometry object: raw depth remains in the input object,
    and its frame/scale are described in metadata['detached_depth_context'].
    Depth-sized mask/confidence require pixel_uv to become point attributes.
    Attached images/K remain explicitly tied to their original image frame.
    """
    data.validate()
    transform.validate()
    if data.points is None:
        raise DataValidationError("transform_point_cloud requires points; backproject depth first.")
    if data.coordinate_frame != transform.source_frame:
        raise DataValidationError("Source frame mismatch between point cloud and transform.")
    if data.unit != "m" or transform.unit != data.unit:
        raise DataValidationError("Point cloud and transform translation must both use metres.")

    points = np.full(data.points.shape, np.nan, dtype=np.float64)
    finite = np.isfinite(data.points).all(axis=1)
    for start in range(0, len(points), 200_000):
        stop = min(start + 200_000, len(points))
        block_valid = finite[start:stop]
        block = points[start:stop]
        block[block_valid] = transform_points(
            data.points[start:stop][block_valid], transform,
            source_frame=data.coordinate_frame, unit=data.unit,
        )

    metadata = deepcopy(data.metadata)
    mask = finite.copy()
    confidence = None
    if data.depth is not None:
        # 深度属于原相机；输出对象只表示变换后的点，不能给旧深度换标签。
        if data.valid_mask is not None or data.confidence is not None:
            uv = np.asarray(metadata.get("pixel_uv"))
            if uv.shape != (len(points), 2) or uv.dtype.kind not in "iu":
                raise DataValidationError("Depth mask/confidence need an (N,2) integer pixel_uv correspondence.")
            u, v = uv[:, 0], uv[:, 1]
            if not (((u >= 0) & (u < data.depth.shape[1]) & (v >= 0) & (v < data.depth.shape[0])).all()):
                raise DataValidationError("pixel_uv contains out-of-bounds source pixels.")
            if data.valid_mask is not None:
                mask &= data.valid_mask[v, u]
            if data.confidence is not None:
                confidence = data.confidence[v, u].copy()
        metadata["detached_depth_context"] = {
            "coordinate_frame": data.metadata.get("depth_frame") or data.coordinate_frame,
            "shape": list(data.depth.shape), "depth_to_m": data.depth_to_m,
            "depth_semantics": data.depth_semantics,
            "rgb_depth_registered": data.rgb_depth_registered,
            "raw_depth_retained_in_input": True,
        }
        if "gray_depth_registered" in metadata:
            metadata["gray_depth_registered"] = None
    else:
        if data.valid_mask is not None:
            mask &= data.valid_mask
        if data.confidence is not None:
            confidence = data.confidence.copy()

    if data.color_image is not None or data.gray_image is not None or data.intrinsics is not None:
        if not metadata.get("image_frame"):
            metadata["image_frame"] = data.coordinate_frame
        metadata["intrinsics_frame"] = metadata["image_frame"]
    if "pixel_uv" in metadata:
        metadata.setdefault("point_pixel_frame", metadata.get("image_frame", data.coordinate_frame))
    # 将读取阶段的状态归档，避免继续把“原始 scan_local”描述当成当前点坐标。
    input_context = {}
    for name in ("point_cloud_coordinate_space", "scan_alignment_applied"):
        if name in metadata:
            input_context[name] = metadata.pop(name)
    if input_context:
        metadata.setdefault("input_geometry_context", input_context)
    history = metadata.setdefault("transform_history", [])
    if not isinstance(history, list):
        raise DataValidationError("metadata.transform_history must be a list.")
    history.append(_transform_record(transform))
    metadata["point_coordinate_frame"] = transform.target_frame

    normals = None
    if data.normals is not None:
        normals = np.empty(data.normals.shape, dtype=np.float64)
        for start in range(0, len(normals), 200_000):
            normals[start:start + 200_000] = data.normals[start:start + 200_000] @ transform.matrix[:3, :3].T
    registry = deepcopy(data.transforms)
    if not any(
        item.source_frame == transform.source_frame and item.target_frame == transform.target_frame
        and item.provenance == transform.provenance and np.array_equal(item.matrix, transform.matrix)
        for item in registry
    ):
        registry.append(deepcopy(transform))

    missing_fields = dict(data.missing_fields)
    if data.depth is not None:
        for name in ("depth", "depth_to_m", "depth_semantics", "rgb_depth_registered"):
            missing_fields[name] = "Original camera depth retained in input; transformed output contains point geometry."

    return replace(
        data, source=deepcopy(data.source), coordinate_frame=transform.target_frame, points=points,
        point_colors=None if data.point_colors is None else data.point_colors.copy(),
        normals=normals, intensity=None if data.intensity is None else data.intensity.copy(),
        valid_mask=mask, confidence=confidence, transforms=registry,
        depth=None, depth_to_m=None, depth_semantics=None, rgb_depth_registered=None,
        color_image=None if data.color_image is None else data.color_image.copy(),
        gray_image=None if data.gray_image is None else data.gray_image.copy(),
        intrinsics=deepcopy(data.intrinsics), metadata=metadata, missing_fields=missing_fields,
    )


def invert_transform(transform: RigidTransform) -> RigidTransform:
    """Return source-from-target using R.T and -R.T @ t; swap frame names."""
    transform.validate()
    rotation, translation = transform.matrix[:3, :3], transform.matrix[:3, 3]
    matrix = np.eye(4)
    matrix[:3, :3] = rotation.T
    matrix[:3, 3] = -rotation.T @ translation
    return RigidTransform(
        matrix, transform.target_frame, transform.source_frame, transform.unit,
        f"Inverse of [{transform.provenance}]",
    )


def compose_transforms(first: RigidTransform, second: RigidTransform) -> RigidTransform:
    """Apply first, then second: second.matrix @ first.matrix.

    Require first.target_frame == second.source_frame and matching units.
    """
    first.validate()
    second.validate()
    if first.target_frame != second.source_frame:
        raise DataValidationError("Transform chain frame mismatch: first.target_frame != second.source_frame.")
    if first.unit != second.unit or first.unit != "m":
        raise DataValidationError("Both transforms must use metres.")
    return RigidTransform(
        second.matrix @ first.matrix, first.source_frame, second.target_frame, first.unit,
        f"First [{first.provenance}], then [{second.provenance}]",
    )


def compose_transform_chain(transforms: Sequence[RigidTransform]) -> RigidTransform:
    """Compose a nonempty ordered sequence: T_last @ ... @ T_first."""
    if len(transforms) == 0:
        raise DataValidationError("A transform chain must contain at least one explicit transform.")
    combined = deepcopy(transforms[0])
    combined.validate()
    for transform in transforms[1:]:
        combined = compose_transforms(combined, transform)
    return combined


def project_to_image(
    data: SpatialData,
    intrinsics: CameraIntrinsics,
    camera_from_data: RigidTransform,
    *,
    chunk_size: int = 200_000,
) -> ProjectionResult:
    """Project into a verified undistorted image with point-level z-buffer.

    Intrinsics must already use the internal top-left pixel-centre convention.
    Reject invalid points and Z <= 0. Raster domain is [-0.5,W-0.5) by
    [-0.5,H-0.5); use floor(uv + 0.5) and discard out-of-range indices.
    Same-pixel conflict: smallest Z wins, equal-Z tie uses first input index.
    Invalid output: NaN depth, False mask, -1 point index. Depth is camera Z
    in metres. Sparse point z-buffer does not guarantee full surface occlusion.
    """
    data.validate()
    intrinsics.validate()
    camera_from_data.validate()
    if data.points is None:
        raise DataValidationError("Projection requires points; backproject depth first.")
    if data.coordinate_frame != camera_from_data.source_frame:
        raise DataValidationError("Projection source frame mismatch.")
    if data.unit != "m" or camera_from_data.unit != data.unit:
        raise DataValidationError("Projection points and translation must both use metres.")
    if isinstance(chunk_size, (bool, np.bool_)) or not isinstance(chunk_size, (int, np.integer)) or chunk_size <= 0:
        raise DataValidationError("chunk_size must be a positive integer.")
    chunk_size = int(chunk_size)

    # mask 在含深度对象中属于原图，须通过像素对应关系转换为逐点有效性。
    point_mask = data.valid_mask
    if data.depth is not None and point_mask is not None:
        uv = np.asarray(data.metadata.get("pixel_uv"))
        if uv.shape != (len(data.points), 2) or uv.dtype.kind not in "iu":
            raise DataValidationError("A depth-sized mask needs integer (N,2) pixel_uv correspondence.")
        u, v = uv[:, 0], uv[:, 1]
        if not (((u >= 0) & (u < data.depth.shape[1]) & (v >= 0) & (v < data.depth.shape[0])).all()):
            raise DataValidationError("pixel_uv contains out-of-bounds source pixels.")
        point_mask = point_mask[v, u]

    height, width = int(intrinsics.height), int(intrinsics.width)
    depth = np.full(height * width, np.inf, dtype=np.float64)
    indices = np.full(height * width, -1, dtype=np.int64)
    k = intrinsics.matrix
    rotation, translation = camera_from_data.matrix[:3, :3], camera_from_data.matrix[:3, 3]
    stats = dict.fromkeys((
        "nonfinite_input_points", "masked_points", "nonfinite_camera_points",
        "nonpositive_camera_z_points", "nonfinite_pixel_points", "outside_image_points",
        "raster_candidates",
    ), 0)

    for start in range(0, len(data.points), chunk_size):
        stop = min(start + chunk_size, len(data.points))
        block = data.points[start:stop]
        finite = np.isfinite(block).all(axis=1)
        stats["nonfinite_input_points"] += int(np.count_nonzero(~finite))
        eligible = finite
        if point_mask is not None:
            stats["masked_points"] += int(np.count_nonzero(finite & ~point_mask[start:stop]))
            eligible = finite & point_mask[start:stop]
        source_indices = np.flatnonzero(eligible).astype(np.int64) + start
        if len(source_indices) == 0:
            continue
        with np.errstate(over="ignore", invalid="ignore"):
            camera = np.asarray(block[eligible], dtype=np.float64) @ rotation.T + translation
        finite_camera = np.isfinite(camera).all(axis=1)
        stats["nonfinite_camera_points"] += int(np.count_nonzero(~finite_camera))
        positive = finite_camera & (camera[:, 2] > 0)
        stats["nonpositive_camera_z_points"] += int(np.count_nonzero(finite_camera & ~positive))
        camera, source_indices = camera[positive], source_indices[positive]
        if len(camera) == 0:
            continue
        z = camera[:, 2]
        with np.errstate(over="ignore", invalid="ignore", divide="ignore"):
            u = (camera[:, 0] / z) * k[0, 0] + k[0, 2]
            v = (camera[:, 1] / z) * k[1, 1] + k[1, 2]
        finite_uv = np.isfinite(u) & np.isfinite(v)
        stats["nonfinite_pixel_points"] += int(np.count_nonzero(~finite_uv))
        inside = finite_uv & (u >= -0.5) & (u < width - 0.5) & (v >= -0.5) & (v < height - 0.5)
        stats["outside_image_points"] += int(np.count_nonzero(finite_uv & ~inside))
        u, v, z, source_indices = u[inside], v[inside], z[inside], source_indices[inside]
        if len(z) == 0:
            continue
        # 先检查连续范围，再取整；不将越界点夹到边缘像素。
        iu = np.floor(u + 0.5).astype(np.int64)
        iv = np.floor(v + 0.5).astype(np.int64)
        integer_inside = (iu >= 0) & (iu < width) & (iv >= 0) & (iv < height)
        stats["outside_image_points"] += int(np.count_nonzero(~integer_inside))
        iu, iv, z, source_indices = iu[integer_inside], iv[integer_inside], z[integer_inside], source_indices[integer_inside]
        stats["raster_candidates"] += len(z)
        if len(z) == 0:
            continue

        # 每块按“像素、Z、原始行号”排序，只取每像素的首个点。
        pixel = iv * width + iu
        order = np.lexsort((source_indices, z, pixel))
        sorted_pixel = pixel[order]
        first = np.r_[True, sorted_pixel[1:] != sorted_pixel[:-1]]
        winners = order[first]
        pixel, z, source_indices = pixel[winners], z[winners], source_indices[winners]
        # 与此前各块的结果比较，保证跨块冲突和相等深度仍遵守同一规则。
        old_depth, old_indices = depth[pixel], indices[pixel]
        better = (z < old_depth) | ((z == old_depth) & ((old_indices < 0) | (source_indices < old_indices)))
        depth[pixel[better]] = z[better]
        indices[pixel[better]] = source_indices[better]

    valid = np.isfinite(depth)
    depth[~valid] = np.nan
    valid_count = int(np.count_nonzero(valid))
    stats["valid_pixels"] = valid_count
    stats["zbuffer_discarded_points"] = stats["raster_candidates"] - valid_count
    return ProjectionResult(
        depth.reshape(height, width), valid.reshape(height, width), indices.reshape(height, width),
        camera_from_data.target_frame,
        metadata={
            "unit": "m", "depth_semantics": "camera_z", "input_point_count": len(data.points),
            "input_coordinate_frame": data.coordinate_frame, "chunk_size": chunk_size,
            "camera_from_data": _transform_record(camera_from_data),
            "pixel_origin": "top_left_pixel_center_0", "pixel_rounding": "floor(uv + 0.5)",
            "raster_domain": "[-0.5,W-0.5) x [-0.5,H-0.5)",
            "same_pixel_policy": "minimum positive Z; exact equal-Z tie keeps lowest input row index",
            "index_semantics": "zero-based row of the supplied data.points; no source rows removed",
            "occlusion_scope": "point-level same-pixel z-buffer; no mesh/splat surface visibility model",
            "stats": stats,
        },
    )
