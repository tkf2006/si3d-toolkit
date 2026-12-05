"""Read all fixed W1 samples through SI3D, saving metadata and source previews.

No reconstruction, projection, filtering, fitting, registration or training.
"""

from __future__ import annotations

import argparse
import csv
from datetime import datetime, timedelta, timezone
import gc
import hashlib
from html import escape
from importlib.metadata import PackageNotFoundError, version
import json
from pathlib import Path
import platform
import subprocess
import sys
import xml.etree.ElementTree as ET

import yaml

from si3d import SCHEMA_VERSION
from si3d.config import load_config
from si3d.data import load_spatial_data
from si3d.data.inspection import save_preview, summarize


def save_json(path: Path, value: dict) -> None:
    path.write_text(json.dumps(value, indent=2, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8")


def update_data_log(root: Path, output: Path, report: dict) -> None:
    """Append unified-reader results, retaining the earlier raw-audit evidence."""
    path = root / "docs/data_log.csv"
    with path.open(encoding="utf-8-sig", newline="") as handle:
        reader = csv.DictReader(handle)
        columns, records = list(reader.fieldnames), list(reader)
    added = ["unified_read_status", "unified_read_sample_count", "unified_read_report",
             "unified_read_checked_at", "unified_coordinate_frames"]
    columns.extend(name for name in added if name not in columns)
    report_path = output / "read_report.json"
    report_label = report_path.relative_to(root).as_posix() if report_path.is_relative_to(root) else report_path.as_posix()
    for record in records:
        matched = [item for item in report["samples"]
                   if item["source"]["dataset"] == record["dataset"]
                   and item["source"]["sensor"] in [name.strip() for name in record["sensor"].split(";")]
                   and item["source"]["scene"] == record["scene"]]
        if not matched:
            continue
        record.update(unified_read_status="passed", unified_read_sample_count=len(matched),
                      unified_read_report=report_label, unified_read_checked_at=report["checked_at"],
                      unified_coordinate_frames=";".join(dict.fromkeys(item["coordinate_frame"] for item in matched)))
        record["status"] = "unified_minimal_read_checked"
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=columns)
        writer.writeheader()
        writer.writerows(records)


def run(root: Path, output: Path) -> dict:
    selection_path = root / "data/manifests/minimal_samples.yaml"
    selections = yaml.safe_load(selection_path.read_text(encoding="utf-8-sig"))["samples"]
    output.mkdir(parents=True, exist_ok=True)
    rows, failures = [], []
    for dataset, selection in selections.items():
        config = load_config(root / selection["config"])
        ids = selection.get("frame_ids", selection.get("image_ids"))
        for frame_id in ids:
            directory = output / f"{dataset}_{frame_id}"
            directory.mkdir(exist_ok=True)
            data = None
            try:
                data = load_spatial_data(config, frame_id=str(frame_id))
                summary = summarize(data)
                preview = save_preview(data, directory / "preview.png")
                summary.update(status="passed", preview={
                    **preview, "path": f"{directory.name}/preview.png",
                    "display_sampling_note": "Original object has all points; a deterministic stride is used only for rendering.",
                })
                save_json(directory / "summary.json", summary)
                rows.append(summary)
                print(f"PASS {dataset}/{frame_id}: points={summary['point_count']}; depth={summary['array_shapes']['depth']}; valid={summary['valid_depth_ratio']}",
                      flush=True)
            except Exception as exc:
                failure = {"dataset": dataset, "frame_id": str(frame_id), "status": "failed",
                           "error_type": type(exc).__name__, "error": str(exc)}
                failures.append(failure)
                save_json(directory / "failure.json", failure)
                print(f"FAIL {dataset}/{frame_id}: {type(exc).__name__}: {exc}", flush=True)
            finally:
                del data
                gc.collect()
    packages = {}
    for package in ("si3d-toolkit", "numpy", "Pillow", "PyYAML", "matplotlib", "pytest", "open3d"):
        try:
            packages[package] = version(package)
        except PackageNotFoundError:
            packages[package] = None
    expected = [
        "pyproject.toml", "environment.yml", "README.md",
        "src/si3d/core/models.py", "src/si3d/data/api.py", "src/si3d/data/redwood.py",
        "src/si3d/data/eth3d.py", "src/si3d/data/xyzibd.py", "src/si3d/data/inspection.py",
        "src/si3d/data/_common.py", "src/si3d/data/_ply.py", "src/si3d/cli.py",
        "configs/redwood.yaml", "configs/eth3d.yaml", "configs/xyzibd.yaml",
        "docs/01_environment.md", "docs/02_datasets.md", "docs/03_schema_coordinates.md",
        "docs/audits/readers_20261125.md", "docs/05_validation.md",
        "docs/data_log.csv", "data/manifests/minimal_samples.yaml",
        "tests/test_contracts.py", "tests/test_readers.py", "tests/test_config.py", "tests/test_csv_records.py",
        "examples/data_objects.py", "examples/read_minimal_samples.py",
    ]
    structure = {path: (root / path).is_file() for path in expected}
    import_process = subprocess.run(
        [sys.executable, "-c", "import json, si3d; print(json.dumps({'version': si3d.__version__, 'file': si3d.__file__}))"],
        cwd=root.parent, text=True, capture_output=True, timeout=30, check=False,
    )
    try:
        import_result = json.loads(import_process.stdout) if import_process.returncode == 0 else {}
    except json.JSONDecodeError:
        import_result = {}
    imported_file = import_result.get("file")
    import_check = {"cwd": root.parent.as_posix(), "returncode": import_process.returncode,
                    "result": import_result, "stderr": import_process.stderr,
                    "passed": bool(imported_file and Path(imported_file).resolve() == root / "src/si3d/__init__.py")}
    save_json(output / "external_import.json", import_check)
    test_result = None
    test_path = root / "outputs/checks/tests.xml"
    if not test_path.is_file():
        test_path = output / "tests.xml"
    if test_path.is_file():
        suites = ET.parse(test_path).getroot().findall("testsuite")
        test_result = {key: sum(int(suite.get(key, "0")) for suite in suites)
                       for key in ("tests", "failures", "errors", "skipped")}
        test_result["passed"] = test_result["tests"] - sum(test_result[key] for key in ("failures", "errors", "skipped"))
    fingerprints = {
        path: hashlib.sha256((root / path).read_bytes()).hexdigest()
        for path in expected if structure[path] and path.endswith((".py", ".yaml", ".toml"))
    }
    report = {
        "schema_version": SCHEMA_VERSION, "checked_at": datetime.now(timezone(timedelta(hours=8))).isoformat(),
        "purpose": "W1 unified reading and source visualization; no geometry experiment.",
        "status": "passed" if not failures and all(structure.values()) and import_check["passed"] else "failed",
        "expected_sample_count": sum(len(s.get("frame_ids", s.get("image_ids"))) for s in selections.values()),
        "passed_sample_count": len(rows), "samples": rows, "failures": failures,
        "structure_checks": structure, "source_code_and_config_sha256": fingerprints,
        "external_import": import_check, "unit_test_evidence": test_result,
        "environment": {"python": platform.python_version(), "executable": sys.executable,
                        "platform": platform.platform(), "packages": packages},
        "remaining_unknowns": [
            "Original user download dates and exact upstream revisions are unknown.",
            "Exact upstream licensing coverage for the redistributed Redwood sample remains unconfirmed.",
            "Redwood trajectory direction is unverified; no pose is invented.",
            "XYZ-IBD gray/depth pixel registration has not been independently verified.",
        ],
    }
    save_json(output / "read_report.json", report)
    columns = ["dataset", "scene", "sensor", "frame_id", "image_size", "depth_size", "depth_dtype",
               "point_count", "valid_depth_ratio", "unit", "coordinate_frame", "depth_to_m", "calibration_source"]
    with (output / "samples.csv").open("w", newline="", encoding="utf-8-sig") as handle:
        writer = csv.DictWriter(handle, fieldnames=columns)
        writer.writeheader()
        for row in rows:
            appearance = row["array_shapes"]["color_image"] or row["array_shapes"]["gray_image"]
            writer.writerow({
                **{key: row["source"][key] for key in ("dataset", "scene", "sensor", "frame_id")},
                "image_size": str(appearance[:2]) if appearance else None,
                "depth_size": str(row["array_shapes"]["depth"]) if row["array_shapes"]["depth"] else None,
                "depth_dtype": row["array_dtypes"]["depth"], "point_count": row["point_count"],
                "valid_depth_ratio": row["valid_depth_ratio"], "unit": row["unit"],
                "coordinate_frame": row["coordinate_frame"], "depth_to_m": row["depth_to_m"],
                "calibration_source": row["intrinsics"]["source"] if row["intrinsics"] else None,
            })
    cards = []
    for row in rows:
        title = f"{row['source']['dataset']} / {row['source']['sensor']} / {row['source']['frame_id']}"
        count = f"{row['point_count']:,} points" if row["point_count"] is not None else f"valid depth {row['valid_depth_ratio']:.2%}"
        preview = row["preview"]["path"]
        cards.append(f'<article><h2>{escape(title)}</h2><p>{escape(count)} | {escape(row["coordinate_frame"])} | m</p>'
                     f'<a href="{escape(preview)}"><img src="{escape(preview)}" alt="{escape(title)}"></a>'
                     f'<p><a href="{escape(str(Path(preview).with_name("summary.json")).replace(chr(92), "/"))}">Metadata and missing fields</a></p></article>')
    html = ('<!doctype html><html lang="zh-CN"><meta charset="utf-8"><title>SI3D Week 1 Reading Report</title>'
            '<style>body{font:16px system-ui;max-width:1300px;margin:32px auto;padding:0 20px;color:#222}'
            'article{margin:24px 0;padding:16px;border:1px solid #ddd;border-radius:8px}img{max-width:100%}</style>'
            '<h1>SI3D 第一周统一读取与原始数据预览</h1>'
            '<p>RGB/灰度、原始深度及扫描坐标。点云仅为显示抽取部分点；未执行几何变换或滤波。</p>'
            f'<p>{len(rows)} / {report["expected_sample_count"]} samples passed. '
            '<a href="read_report.json">Full report</a> | <a href="samples.csv">CSV</a></p>'
            + "\n".join(cards) + '</html>')
    (output / "index.html").write_text(html, encoding="utf-8")
    if report["status"] == "passed":
        update_data_log(root, output, report)
    return report


def main() -> int:
    root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=root / "outputs/checks/readers")
    args = parser.parse_args()
    report = run(root, args.output_dir.resolve())
    print(f"{report['status'].upper()}: {report['passed_sample_count']}/{report['expected_sample_count']} samples; {args.output_dir.resolve()}")
    return 0 if report["status"] == "passed" else 2


if __name__ == "__main__":
    raise SystemExit(main())
