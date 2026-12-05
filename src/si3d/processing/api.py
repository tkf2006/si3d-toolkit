from __future__ import annotations

from typing import Literal

from ..core.errors import PendingImplementationError
from ..core.models import SpatialData


def voxel_downsample(data: SpatialData, *, voxel_size_m: float) -> SpatialData:
    """Voxel grid reduction; record input/output counts and attribute aggregation."""
    raise PendingImplementationError("processing.voxel_downsample", "week 3")


def filter_outliers(
    data: SpatialData,
    *,
    method: Literal["statistical", "radius"],
    neighbors: int = 20,
    std_ratio: float = 2.0,
    radius_m: float | None = None,
) -> SpatialData:
    """SOR or radius filtering; retain point mappings, thresholds and backend."""
    raise PendingImplementationError("processing.filter_outliers", "week 3")


def estimate_normals(
    data: SpatialData, *, neighbors: int = 30, radius_m: float | None = None
) -> SpatialData:
    """PCA normals; report neighborhood, degeneracy and sign/orientation policy."""
    raise PendingImplementationError("processing.estimate_normals", "week 3")
