from __future__ import annotations

from collections.abc import Sequence
from typing import Any

from ..core.errors import PendingImplementationError
from ..core.models import RigidTransform, SpatialData


def fuse_tsdf(
    frames: Sequence[SpatialData],
    *,
    world_from_camera: Sequence[RigidTransform],
    voxel_size_m: float,
    sdf_trunc_m: float,
) -> Any:
    """TSDF with verified poses. Result type will be finalized with mesh adapter.

    Record input pose direction and any inverse required by the Open3D backend.
    Validate positive voxel/truncation scales and metric depth conversion.
    """
    raise PendingImplementationError("fusion.fuse_tsdf", "week 7 extension")
