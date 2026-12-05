from __future__ import annotations

from collections.abc import Sequence
from typing import Literal

from ..core.errors import PendingImplementationError
from ..core.models import RegistrationResult, RigidTransform, SpatialData


def register_point_cloud(
    source: SpatialData,
    target: SpatialData,
    *,
    method: Literal["point_to_point", "point_to_plane"],
    initial: RigidTransform,
    max_correspondence_distance_m: float,
    max_iterations: int = 50,
) -> RegistrationResult:
    """Return target-from-source ICP, Fitness, RMSE and recorded Open3D backend.

    Initial pose must be explicit, including deliberately chosen synthetic
    identity. Record correspondence threshold and normal source for point-plane.
    """
    raise PendingImplementationError("registration.register_point_cloud", "week 5")


def register_multiview(
    frames: Sequence[SpatialData], *, initial_poses: Sequence[RigidTransform]
) -> list[RegistrationResult]:
    """Register views with verified initial poses; state the reference frame."""
    raise PendingImplementationError("registration.register_multiview", "week 5")


def global_registration(
    source: SpatialData, target: SpatialData, *, voxel_size_m: float, seed: int = 0
) -> RegistrationResult:
    """FPFH + RANSAC initializer; record backend and compare ICP with/without it."""
    raise PendingImplementationError("registration.global_registration", "week 7 extension")
