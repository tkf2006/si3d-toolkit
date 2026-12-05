"""Unified data contracts. Numerical algorithms belong in the other modules.

Metric geometry uses metres. Depth is stored in its original numeric encoding,
with an explicit multiplier depth_to_m. No calibration or pose is invented.
Array containers are mutable; call validate() again after modifying their data.
The shared contract is documented in docs/03_schema_coordinates.md.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Literal

import numpy as np
from numpy.typing import NDArray

from .errors import DataValidationError

Array = NDArray[Any]
SCHEMA_VERSION = "0.1"

_UNSUPPLIED = "Not supplied by caller; the source-specific reason is not yet verified."


def _require(condition: bool, message: str) -> None:
    if not condition:
        raise DataValidationError(message)


def _text(value: Any, name: str) -> None:
    _require(isinstance(value, str) and bool(value.strip()), f"{name} must be a nonempty string.")


def _array(value: Any, name: str) -> Array:
    try:
        result = np.asarray(value)
    except (TypeError, ValueError) as exc:
        raise DataValidationError(f"{name} must be a rectangular numeric array.") from exc
    _require(result.dtype.kind in "iuf", f"{name} must contain real numeric values.")
    return result


def _positive_scale(value: Any, name: str) -> None:
    _require(
        isinstance(value, (int, float, np.integer, np.floating))
        and not isinstance(value, (bool, np.bool_))
        and bool(np.isfinite(value)) and value > 0,
        f"{name} must be finite and positive.",
    )


def _reasons(reasons: dict[str, str]) -> None:
    _require(isinstance(reasons, dict), "missing_fields must be a dictionary.")
    for name, reason in reasons.items():
        _text(name, "Missing field path")
        _text(reason, f"Reason for {name}")


def _record_missing(reasons: dict[str, str], name: str, missing: bool, reason: str = _UNSUPPLIED) -> None:
    if missing:
        reasons.setdefault(name, reason)
    else:
        reasons.pop(name, None)


@dataclass(slots=True)
class DataSource:
    """Source identity. Missing optional fields keep None and an explicit reason."""

    dataset: str
    sensor: str | None = None
    scene: str | None = None
    frame_id: str | None = None
    files: tuple[str, ...] = ()
    version: str | None = None
    acquired_at: str | None = None
    license_reference: str | None = None
    missing_fields: dict[str, str] = field(default_factory=dict)

    def __post_init__(self) -> None:
        self.validate()

    def validate(self) -> None:
        _text(self.dataset, "dataset")
        _reasons(self.missing_fields)
        for name in ("sensor", "scene", "frame_id", "version", "acquired_at", "license_reference"):
            value = getattr(self, name)
            if value is not None:
                _text(value, name)
            _record_missing(self.missing_fields, name, value is None)
        _require(isinstance(self.files, (tuple, list)), "files must be a tuple/list of paths.")
        for path in self.files:
            _text(path, "Source file path")
        self.files = tuple(self.files)
        _record_missing(self.missing_fields, "files", not self.files)


@dataclass(slots=True)
class CameraIntrinsics:
    """Internal PINHOLE K: integer coordinates denote pixel centres.

    Source corner-origin calibration must be normalized exactly once by the
    reader. Preserve its original K/origin and normalization provenance in the
    enclosing SpatialData.metadata. File storage order is not vector convention.
    """

    width: int
    height: int
    matrix: Array
    model: str
    source: str
    distortion: Array | None = None

    def __post_init__(self) -> None:
        self.validate()

    def validate(self) -> None:
        for name in ("width", "height"):
            value = getattr(self, name)
            _require(isinstance(value, (int, np.integer)) and not isinstance(value, (bool, np.bool_)) and value > 0,
                     f"Image {name} must be a positive integer.")
        _text(self.source, "Intrinsics calibration source")
        _require(self.model == "PINHOLE", "Only verified PINHOLE intrinsics are planned initially.")
        k = _array(self.matrix, "Intrinsics").astype(np.float64, copy=False)
        _require(k.shape == (3, 3), "Intrinsics must be a 3x3 matrix.")
        _require(bool(np.isfinite(k).all()), "Intrinsics contain non-finite values.")
        _require(k[0, 0] > 0 and k[1, 1] > 0, "Focal lengths must be positive.")
        _require(bool(np.allclose(k[2], [0, 0, 1], rtol=0, atol=1e-8)), "Expected homogeneous last row [0, 0, 1].")
        _require(bool(np.allclose([k[0, 1], k[1, 0]], 0, rtol=0, atol=1e-8)), "Initial projection API requires zero skew.")
        self.matrix = k
        if self.distortion is not None:
            distortion = _array(self.distortion, "Distortion").astype(np.float64, copy=False)
            _require(distortion.ndim == 1 and distortion.size > 0, "Distortion must be a nonempty vector or None.")
            _require(bool(np.isfinite(distortion).all()), "Distortion contains non-finite values.")
            _require(bool(np.allclose(distortion, 0)), "Undistort images before using the initial PINHOLE API.")
            self.distortion = distortion


@dataclass(slots=True)
class RigidTransform:
    """Column convention: p_target_h = matrix @ p_source_h (both 4x1).

    Translation is metres in target_frame; source/target names define direction.
    For world-to-camera, t is not the camera position in world coordinates.
    """

    matrix: Array
    source_frame: str
    target_frame: str
    unit: str
    provenance: str

    def __post_init__(self) -> None:
        self.validate()

    def validate(self) -> None:
        _require(self.unit == "m", "Transform translation must be in metres.")
        _text(self.source_frame, "Transform source_frame")
        _text(self.target_frame, "Transform target_frame")
        _text(self.provenance, "Transform provenance (including synthetic transforms)")
        t = _array(self.matrix, "Rigid transform").astype(np.float64, copy=False)
        _require(t.shape == (4, 4), "Rigid transform must be a 4x4 matrix.")
        _require(bool(np.isfinite(t).all()), "Transform contains non-finite values.")
        _require(bool(np.allclose(t[3], [0, 0, 0, 1], rtol=0, atol=1e-8)), "Invalid homogeneous last row.")
        rotation = t[:3, :3]
        _require(bool(np.allclose(rotation.T @ rotation, np.eye(3), rtol=0, atol=1e-6)), "Rotation is not orthonormal.")
        _require(bool(np.isclose(np.linalg.det(rotation), 1.0, rtol=0, atol=1e-6)), "Rotation must have determinant +1.")
        self.matrix = t


@dataclass(slots=True)
class SpatialData:
    """Metric points plus optional raw depth, with explicit source context.

    unit='m' applies to geometry, not the original depth encoding. Depth needs
    depth_to_m and depth_semantics; unknown quantities stay absent with reasons.
    Readers retain original units/K/origin and applied conversions in metadata.
    transforms stores available calibrations, not an implicit execution order;
    metadata['transform_history'] records actual point-coordinate operations.
    """

    source: DataSource
    coordinate_frame: str
    unit: str
    points: Array | None = None
    depth: Array | None = None
    point_colors: Array | None = None
    color_image: Array | None = None
    gray_image: Array | None = None
    intensity: Array | None = None
    valid_mask: Array | None = None
    confidence: Array | None = None
    normals: Array | None = None
    intrinsics: CameraIntrinsics | None = None
    transforms: list[RigidTransform] = field(default_factory=list)
    depth_to_m: float | None = None
    depth_semantics: Literal["z", "range"] | None = None
    rgb_depth_registered: bool | None = None
    timestamp_s: float | None = None
    missing_fields: dict[str, str] = field(default_factory=dict)
    metadata: dict[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        self.validate()

    def validate(self) -> None:
        """Validate structure; invalid geometry samples are filtered by algorithms."""
        _require(isinstance(self.source, DataSource), "source must be a DataSource.")
        self.source.validate()
        _text(self.coordinate_frame, "Coordinate frame")
        _require(self.unit == "m", "Internal metric geometry must use metres.")
        _require(self.points is not None or self.depth is not None, "Provide points or depth.")
        _reasons(self.missing_fields)
        _require(isinstance(self.metadata, dict), "metadata must be a dictionary.")
        _require(isinstance(self.transforms, list), "transforms must be a list; use [] for missing poses.")
        _require(self.rgb_depth_registered is None or type(self.rgb_depth_registered) is bool,
                 "rgb_depth_registered must be bool or None.")
        if self.timestamp_s is not None:
            _require(isinstance(self.timestamp_s, (int, float, np.integer, np.floating))
                     and not isinstance(self.timestamp_s, (bool, np.bool_))
                     and bool(np.isfinite(self.timestamp_s)), "Timestamp must be a finite scalar in seconds.")
        if self.depth_to_m is not None:
            _positive_scale(self.depth_to_m, "depth_to_m")
        _require(self.depth_semantics is None or self.depth_semantics in ("z", "range"),
                 "Declare whether depth is z or range.")
        if self.points is not None:
            points = _array(self.points, "Points")
            _require(points.ndim == 2 and points.shape[1] == 3, "Points must have shape (N, 3).")
            self.points = points
            count = len(points)
            if self.point_colors is not None:
                colors = _array(self.point_colors, "Point colors")
                _require(colors.shape == (count, 3), "Point colors must have shape (N, 3).")
                _require(colors.dtype.kind == "f" and bool(np.isfinite(colors).all() and ((colors >= 0) & (colors <= 1)).all()),
                         "Point colors must be finite floating RGB in [0, 1].")
                self.point_colors = colors
            if self.normals is not None:
                self.normals = _array(self.normals, "Normals")
                _require(self.normals.shape == (count, 3), "Normals must have shape (N, 3).")
            if self.intensity is not None:
                self.intensity = _array(self.intensity, "Intensity")
                _require(self.intensity.shape == (count,), "Intensity must have shape (N,).")
        else:
            _require(self.point_colors is None and self.normals is None and self.intensity is None, "Point attributes require points.")
        if self.depth is not None:
            depth = _array(self.depth, "Depth")
            _require(depth.ndim == 2 and all(size > 0 for size in depth.shape), "Depth must have nonempty shape (H, W).")
            self.depth = depth
            _require(self.depth_to_m is not None, "Raw depth requires depth_to_m.")
            _require(self.depth_semantics in ("z", "range"), "Declare whether depth is z or range.")
        if self.color_image is not None:
            self.color_image = _array(self.color_image, "Color image")
            _require(self.color_image.ndim == 3 and self.color_image.shape[2] == 3
                     and all(size > 0 for size in self.color_image.shape[:2]), "Color image must have shape (H, W, 3).")
        if self.gray_image is not None:
            self.gray_image = _array(self.gray_image, "Gray image")
            _require(self.gray_image.ndim == 2 and all(size > 0 for size in self.gray_image.shape), "Gray image must have shape (H, W).")
        if self.rgb_depth_registered is not None:
            _require(self.depth is not None and self.color_image is not None,
                     "rgb_depth_registered requires both RGB and depth.")
        if self.rgb_depth_registered is True:
            _require(self.color_image.shape[:2] == self.depth.shape, "Registered RGB/depth sizes must agree.")
        if self.metadata.get("gray_depth_registered") is True:
            _require(self.gray_image is not None and self.depth is not None,
                     "gray_depth_registered requires both gray_image and depth.")
            _require(self.gray_image.shape == self.depth.shape, "Registered gray/depth sizes must agree.")
        if (self.color_image is not None or self.gray_image is not None) and self.depth is None:
            _require(bool(self.metadata.get("image_frame")), "An independent image needs image_frame metadata.")
        # If both geometry forms are present, masks/confidence refer to depth.
        expected = self.depth.shape if self.depth is not None else (len(self.points),)
        if self.valid_mask is not None:
            mask = np.asarray(self.valid_mask)
            _require(mask.shape == expected and mask.dtype == np.bool_, "Mask shape/type does not match its geometry.")
            finite = np.isfinite(self.depth) & (self.depth > 0) if self.depth is not None else np.isfinite(self.points).all(axis=1)
            _require(bool(finite[mask].all()), "Mask marks non-finite/nonpositive geometry as valid.")
            self.valid_mask = mask
        if self.confidence is not None:
            self.confidence = _array(self.confidence, "Confidence")
            _require(self.confidence.shape == expected, "Confidence must match its geometry.")
            checked = self.confidence if self.valid_mask is None else self.confidence[self.valid_mask]
            _require(bool(np.isfinite(checked).all()), "Confidence must be finite at valid samples.")
        if self.intrinsics is not None:
            _require(isinstance(self.intrinsics, CameraIntrinsics), "intrinsics must be CameraIntrinsics or None.")
            self.intrinsics.validate()
            size = (self.intrinsics.height, self.intrinsics.width)
            if self.depth is not None:
                _require(self.depth.shape == size, "Depth and intrinsics sizes disagree.")
            else:
                for image in (self.color_image, self.gray_image):
                    if image is not None:
                        _require(image.shape[:2] == size, "Image and intrinsics sizes disagree.")
        for transform in self.transforms:
            _require(isinstance(transform, RigidTransform), "Each transform must be a RigidTransform.")
            transform.validate()
        self._record_missing_fields()

    def _record_missing_fields(self) -> None:
        """Record absence without claiming why the upstream dataset omitted it."""
        for name in ("sensor", "scene", "frame_id", "version", "acquired_at", "license_reference", "files"):
            reason = self.source.missing_fields.get(name)
            _record_missing(self.missing_fields, f"source.{name}", reason is not None, reason or _UNSUPPLIED)
        no_depth = self.depth is None
        no_points = self.points is None
        for name in ("points", "depth", "point_colors", "color_image", "gray_image", "intensity", "normals",
                     "valid_mask", "confidence", "intrinsics", "depth_to_m", "depth_semantics",
                     "rgb_depth_registered", "timestamp_s"):
            reason = _UNSUPPLIED
            if (name in ("depth_to_m", "depth_semantics") and no_depth
                    or name in ("point_colors", "intensity", "normals") and no_points):
                reason = "Not applicable to the geometry representation in this object."
            if name == "timestamp_s" and self.source.frame_id is not None:
                reason = "Timestamp not supplied; source.frame_id identifies the frame/view."
            if name == "rgb_depth_registered":
                reason = ("RGB/depth registration has not been verified." if self.depth is not None and self.color_image is not None
                          else "Not applicable: no RGB/depth pair in this object.")
            _record_missing(self.missing_fields, name, getattr(self, name) is None, reason)
        _record_missing(self.missing_fields, "transforms", not self.transforms, "No pose/extrinsics supplied; no identity pose assumed.")
        # Provenance belongs to metadata; None never triggers an implicit conversion.
        for name in ("original_length_unit", "original_to_m", "unit_conversion_source"):
            self.metadata.setdefault(name, None)
        if not no_depth:
            for name in ("original_depth_unit", "depth_scale_source"):
                self.metadata.setdefault(name, None)
        for name in ("original_length_unit", "original_to_m", "unit_conversion_source", "original_depth_unit", "depth_scale_source"):
            if name not in self.metadata:
                continue
            value = self.metadata[name]
            if value is not None:
                if name == "original_to_m":
                    _positive_scale(value, f"metadata.{name}")
                else:
                    _text(value, f"metadata.{name}")
            _record_missing(self.missing_fields, f"metadata.{name}", value is None)


@dataclass(slots=True)
class ProjectionResult:
    """Camera Z depth in metres; invalid pixels are NaN/False/-1 respectively."""

    depth_m: Array
    valid_mask: Array
    point_indices: Array
    camera_frame: str
    metadata: dict[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        self.validate()

    def validate(self) -> None:
        """Check raster shapes, metric Z and the NaN/False/-1 convention."""
        _text(self.camera_frame, "Projection camera_frame")
        _require(isinstance(self.metadata, dict), "Projection metadata must be a dictionary.")
        depth = _array(self.depth_m, "Projection depth_m")
        _require(depth.ndim == 2 and all(size > 0 for size in depth.shape)
                 and depth.dtype.kind == "f", "Projection depth_m must be a nonempty floating (H,W) array.")
        mask = np.asarray(self.valid_mask)
        indices = np.asarray(self.point_indices)
        _require(mask.shape == depth.shape and mask.dtype == np.bool_, "Projection valid_mask must be boolean and match depth_m.")
        _require(indices.shape == depth.shape and indices.dtype.kind == "i",
                 "Projection point_indices must be signed integers and match depth_m.")
        _require(bool((np.isfinite(depth[mask]) & (depth[mask] > 0)).all()),
                 "Valid projection depths must be finite positive camera Z in metres.")
        _require(bool(np.isnan(depth[~mask]).all()), "Invalid projection depth must be NaN.")
        _require(bool((indices[mask] >= 0).all() and (indices[~mask] == -1).all()),
                 "Projection indices must be nonnegative at valid pixels and -1 elsewhere.")
        self.depth_m, self.valid_mask, self.point_indices = depth, mask, indices


@dataclass(slots=True)
class FitResult:
    model: str
    parameters: dict[str, Any]
    coordinate_frame: str
    unit: str
    status: str = "not_run"
    valid: bool | None = None
    residuals_m: Array | None = None
    inlier_mask: Array | None = None
    input_count: int | None = None
    inlier_count: int | None = None
    metadata: dict[str, Any] = field(default_factory=dict)


@dataclass(slots=True)
class RegistrationResult:
    transform: RigidTransform | None = None
    fitness: float | None = None
    inlier_rmse_m: float | None = None
    status: str = "not_run"
    metadata: dict[str, Any] = field(default_factory=dict)
