"""CSV schema support; actual measurements must be supplied by callers."""

from __future__ import annotations

import csv
from collections.abc import Iterable, Mapping
from pathlib import Path
from typing import Any

CSV_FIELDS = (
    "run_id", "dataset", "subset", "scene", "sensor", "frame", "method",
    "backend", "backend_version", "parameter_set", "seed", "unit",
    "coordinate_frame", "input_point_count", "output_point_count", "density",
    "noise_level_m", "outlier_ratio", "missing_or_occluded_ratio", "fitness",
    "inlier_rmse_m", "fit_residual_m", "geometry_error_m", "reference_type",
    "runtime_s", "peak_memory_mb", "status", "notes",
)


def write_results_csv(rows: Iterable[Mapping[str, Any]], path: str | Path) -> None:
    """Write caller-provided rows. None becomes empty, not zero.

    Use a distinct file per run. Exclusive create prevents silent result loss.
    Parent directories must already exist. No experiment is run here.
    """
    with Path(path).open("x", newline="", encoding="utf-8-sig") as handle:
        writer = csv.DictWriter(handle, fieldnames=CSV_FIELDS, extrasaction="raise")
        writer.writeheader()
        for row in rows:
            writer.writerow(dict(row))
