"""Local adapter utilities. No downloads, guessed calibration or geometry APIs."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import numpy as np
from PIL import Image
import yaml

from ..config import RunConfig
from ..core.errors import ConfigurationError, DataValidationError
from ..core.models import DataSource


def require(condition: bool, message: str) -> None:
    if not condition:
        raise DataValidationError(message)


def required(config: RunConfig, name: str) -> Any:
    value = config.get(name)
    if value is None or isinstance(value, str) and not value.strip():
        raise ConfigurationError(f"{name}: required value is missing")
    return value


def input_path(config: RunConfig, name: str) -> Path:
    path = config.path(required(config, f"inputs.{name}"))
    require(path.is_file(), f"inputs.{name}: file not found: {path}")
    return path


def selected_id(config: RunConfig, override: str | None) -> str:
    value = override if override is not None else required(config, "dataset.frame_id")
    require(isinstance(value, str) and value.isdecimal(), "frame_id must be a numeric string.")
    return value


def geometry_frame(config: RunConfig, frame_id: str) -> str:
    """Allow per-frame camera names; a static scan frame can remain unchanged."""
    template = config.get("geometry.coordinate_frame_template")
    if template is None:
        return required(config, "geometry.coordinate_frame")
    require(isinstance(template, str) and "{frame_id}" in template,
            "geometry.coordinate_frame_template must contain {frame_id}.")
    return template.replace("{frame_id}", frame_id)


def frame_path(config: RunConfig, name: str, frame_id: str, overridden: bool) -> Path:
    configured = config.path(required(config, f"inputs.{name}"))
    path = configured.with_name(frame_id + configured.suffix) if overridden else configured
    require(path.is_file(), f"inputs.{name}: file not found for frame {frame_id}: {path}")
    require(path.stem == frame_id, f"inputs.{name}: filename/frame_id mismatch: {path.name} vs {frame_id}")
    return path


def label(config: RunConfig, path: Path) -> str:
    try:
        return path.resolve().relative_to(config.project_root).as_posix()
    except ValueError:
        return path.resolve().as_posix()


def read_json(path: Path) -> dict:
    try:
        value = json.loads(path.read_text(encoding="utf-8-sig"))
    except (OSError, ValueError) as exc:
        raise DataValidationError(f"Cannot read JSON {path}: {exc}") from exc
    require(isinstance(value, dict), f"JSON must be an object: {path}")
    return value


def numeric(value: Any, shape: tuple[int, ...], name: str) -> np.ndarray:
    try:
        array = np.asarray(value, dtype=np.float64)
        require(array.size == int(np.prod(shape)), f"{name}: expected {shape}")
        array = array.reshape(shape)
    except (TypeError, ValueError) as exc:
        raise DataValidationError(f"{name}: invalid numeric array, expected {shape}") from exc
    require(bool(np.isfinite(array).all()), f"{name}: contains non-finite values")
    return array


def image(path: Path, kind: str) -> tuple[np.ndarray, dict]:
    """Keep scalar PNG bit depth; Pillow decodes RGB in RGB order."""
    try:
        with Image.open(path) as handle:
            handle.load()
            array = np.array(handle)
            info = {"path": path.as_posix(), "format": handle.format,
                    "storage_mode": handle.mode, "storage_dtype": str(array.dtype),
                    "storage_shape": list(array.shape), "decoder": "Pillow"}
    except (OSError, ValueError) as exc:
        raise DataValidationError(f"Cannot decode {kind} image {path}: {exc}") from exc
    if kind == "depth":
        require(array.ndim == 2 and array.dtype.kind in "ui", f"Depth must be a scalar integer image: {path}")
        # Older Pillow versions decode 16-bit PNG into signed int32. Restore the
        # encoded uint16 only after checking the PNG header and every value.
        with path.open("rb") as handle:
            header = handle.read(26)
        if header[:8] == b"\x89PNG\r\n\x1a\n" and header[24:26] == bytes([16, 0]):
            require(bool(((array >= 0) & (array <= 65535)).all()), f"Invalid 16-bit PNG values: {path}")
            array = array.astype(np.uint16, copy=False)
        info["decoded_dtype"] = str(array.dtype)
    elif kind == "rgb":
        require(info["storage_mode"] == "RGB" and array.ndim == 3 and array.shape[2] == 3,
                f"Expected RGB storage; refusing an implicit color conversion: {path}")
        info["channel_order"] = "RGB"
    elif kind == "gray":
        if array.ndim == 3:
            require(array.shape[2] == 3 and bool(np.array_equal(array[..., 0], array[..., 1]))
                    and bool(np.array_equal(array[..., 0], array[..., 2])),
                    f"Expected gray or three identical RGB planes: {path}")
            array = array[..., 0].copy()
            info["normalization"] = "Selected plane 0 after verifying all three RGB planes are identical."
        require(array.ndim == 2, f"Expected scalar gray image: {path}")
    else:
        raise ConfigurationError(f"Unknown image kind: {kind}")
    return array, info


def source(config: RunConfig, dataset: str, frame_id: str, files: list[Path]) -> DataSource:
    records = {}
    manifest = config.get("preparation.minimal_sample_manifest")
    if manifest and config.path(manifest).is_file():
        records = yaml.safe_load(config.path(manifest).read_text(encoding="utf-8-sig")).get("source_records", {}).get(dataset, {})
    return DataSource(
        dataset=dataset, scene=config.get("dataset.scene"), sensor=config.get("dataset.sensor"),
        frame_id=frame_id, files=tuple(label(config, path) for path in files),
        acquired_at=records.get("acquired_at"), version=records.get("release_version"),
        license_reference=records.get("license_reference"),
        missing_fields={
            key: reason for key, reason in {
                "acquired_at": records.get("acquired_at_status"),
                "version": records.get("release_version_status"),
            }.items() if reason
        },
    )


def metric_context(config: RunConfig) -> dict:
    require(required(config, "geometry.unit") == "m", "geometry.unit must be m")
    return {"project_root": config.project_root.as_posix(), "config_source": label(config, config.source),
            "pixel_origin": "top_left_pixel_center_0", "normalizations_applied": []}


def positive_scale(value: Any, name: str) -> float:
    require(isinstance(value, (int, float)) and not isinstance(value, bool)
            and np.isfinite(value) and value > 0, f"{name}: missing/invalid positive scale")
    return float(value)
