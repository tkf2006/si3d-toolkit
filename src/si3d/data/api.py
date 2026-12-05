"""Unified local reader dispatch; format parsing stays inside dataset adapters."""

from __future__ import annotations

from ..config import RunConfig
from ..core.errors import ConfigurationError, PendingImplementationError
from ..core.models import SpatialData
from .redwood import load_redwood
from .eth3d import load_eth3d
from .xyzibd import load_xyzibd


def load_spatial_data(config: RunConfig, *, frame_id: str | None = None) -> SpatialData:
    """Load one frame/sample and preserve source, calibration and missing fields.

    Adapters must never fetch data automatically. Validate the returned object.
    Follow docs/03_schema_coordinates.md: metre geometry, raw depth plus
    scale/semantics, internal pixel-centre K, original values and provenance.
    """
    dataset = config.get("dataset.name")
    if dataset == "redwood":
        return load_redwood(config, frame_id=frame_id)
    if dataset == "eth3d":
        return load_eth3d(config, frame_id=frame_id)
    if dataset == "xyzibd":
        return load_xyzibd(config, frame_id=frame_id)
    if dataset == "profile":
        return load_profile(config)
    if dataset == "point_cloud":
        return load_point_cloud(config)
    if dataset == "abc":
        return load_abc(config)
    raise ConfigurationError(f"Unsupported dataset adapter: {dataset!r}")


def load_profile(config: RunConfig) -> SpatialData:
    """W8 extension: actual profile sample format must be confirmed with mentor."""
    raise PendingImplementationError("data.load_profile", "week 8; actual file format to be confirmed")


def load_point_cloud(config: RunConfig) -> SpatialData:
    """W1 helper: PLY/PCD input with explicit units, coordinate frame and source.

    dataset.name selects this adapter. dataset.source_id identifies the actual
    acquisition dataset/file collection and must propagate to DataSource.dataset.
    """
    raise PendingImplementationError("data.load_point_cloud", "week 1 helper; extend as needed")


def load_abc(config: RunConfig) -> SpatialData:
    """W8 extension: CAD sampling reference, not real sensor measurements."""
    raise PendingImplementationError("data.load_abc", "week 8")
