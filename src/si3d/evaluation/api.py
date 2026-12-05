from __future__ import annotations

from typing import Any

from ..config import RunConfig
from ..core.errors import PendingImplementationError
from ..core.models import FitResult, SpatialData


def evaluate_geometry(
    data: SpatialData, fit: FitResult, *, independent_reference: FitResult | None = None
) -> dict[str, Any]:
    """Separate fitted residuals from independent-reference geometry errors.

    Without an independent applicable reference, geometry_error stays null.
    valid is an algorithm quality flag, not metrological certification.
    """
    raise PendingImplementationError("evaluation.evaluate_geometry", "week 4; integrate by week 6")


def run_benchmark(config: RunConfig) -> list[dict[str, Any]]:
    """Run configured noise/density/outlier experiments and capture profiling.

    Include baseline and at least three levels per factor, explicit random seeds,
    runtime, hardware/software environment and failures. Do not emit fake rows.
    """
    raise PendingImplementationError("evaluation.run_benchmark", "weeks 3-6")
