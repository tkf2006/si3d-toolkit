from __future__ import annotations

from typing import Literal

from ..core.errors import PendingImplementationError
from ..core.models import Array, FitResult, SpatialData


def fit_geometry(
    data: SpatialData,
    *,
    model: Literal["plane", "cylinder", "circle", "arc"],
    distance_threshold_m: float,
    max_iterations: int = 1000,
    seed: int = 0,
) -> FitResult:
    """RANSAC/model fit with explicit residual, inlier and validity definitions.

    Plan 3-D circle/arc in a fitted plane; state plane basis and angle convention.
    Unit metadata must identify angular vs length-valued model parameters.
    """
    raise PendingImplementationError("geometry.fit_geometry", "week 4")


def refine_geometry(data: SpatialData, initial: FitResult) -> FitResult:
    """Least-squares refinement; keep pre/post residuals and optimizer status."""
    raise PendingImplementationError("geometry.refine_geometry", "week 4")


def point_model_distances(data: SpatialData, model: FitResult, *, signed: bool = False) -> Array:
    """Point-to-model/surface distances in metres, with a documented sign policy."""
    raise PendingImplementationError("geometry.point_model_distances", "week 4")
