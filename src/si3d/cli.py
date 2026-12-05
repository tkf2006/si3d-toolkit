"""Command-line inspection, depth backprojection, ETH3D projection and reserved workflows."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import yaml

from . import __version__
from .config import load_config, preflight
from .core.errors import PendingImplementationError, SI3DError
from .status import MODULE_STATUS


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="si3d", description="SI3D Geometry Toolkit")
    parser.add_argument("--version", action="version", version=__version__)
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("status", help="List actual implementation status")
    for name, help_text in (
        ("check-data", "Check configured local input files and required fields"),
        ("run", "Run RGB-D/depth backprojection or ETH3D laser projection"),
    ):
        command = commands.add_parser(name, help=help_text)
        command.add_argument("--config", type=Path, required=True)
    inspect = commands.add_parser("inspect", help="Read one local sample into SpatialData and report metadata")
    inspect.add_argument("--config", type=Path, required=True)
    inspect.add_argument("--frame-id", help="Frame/view ID; defaults to dataset.frame_id")
    inspect.add_argument("--output-dir", type=Path, help="Save summary.json and preview.png (Matplotlib required)")
    args = parser.parse_args(argv)
    if args.command == "status":
        for name, status, milestone in MODULE_STATUS:
            print(f"{milestone}: {name}: {status}")
        return 0
    try:
        config = load_config(args.config)
        if args.command == "inspect":
            from .data import load_spatial_data
            from .data.inspection import save_preview, summarize
            data = load_spatial_data(config, frame_id=args.frame_id)
            summary = summarize(data)
            if args.output_dir is not None:
                args.output_dir.mkdir(parents=True, exist_ok=True)
                save_preview(data, args.output_dir / "preview.png")
                (args.output_dir / "summary.json").write_text(
                    json.dumps(summary, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")
            print(json.dumps(summary, ensure_ascii=False, indent=2, allow_nan=False))
            return 0
        problems = preflight(config)
        if problems:
            for problem in problems:
                print(f"INCOMPLETE: {problem}")
            return 2
        if args.command == "check-data":
            print("Configured input files/fields are present. Calibration and algorithms are not validated.")
            return 0
        from .pipelines import run_workflow

        run_workflow(config)
        return 0
    except PendingImplementationError as exc:
        print(f"PENDING: {exc}")
        return 3
    except (SI3DError, OSError, yaml.YAMLError) as exc:
        print(f"ERROR: {exc}")
        return 2
