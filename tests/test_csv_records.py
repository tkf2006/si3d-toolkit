"""Unknown values must remain missing rather than becoming fabricated zeros."""

import csv

from si3d.evaluation.records import write_results_csv


def test_unknown_error_is_empty_and_existing_results_are_protected(tmp_path):
    import pytest

    path = tmp_path / "run.csv"
    write_results_csv([{"status": "failed", "geometry_error_m": None}], path)
    with path.open(encoding="utf-8-sig", newline="") as handle:
        row = next(csv.DictReader(handle))
    assert row["geometry_error_m"] == ""
    assert row["status"] == "failed"
    with pytest.raises(FileExistsError):
        write_results_csv([], path)
