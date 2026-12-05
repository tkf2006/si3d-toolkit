"""XYZ-IBD depth -> metric point cloud, saved 3D previews and optional viewer."""

from __future__ import annotations

import argparse
from pathlib import Path

import yaml

from si3d.config import load_config
from si3d.core.errors import ConfigurationError, SI3DError
from si3d.pipelines import run_depth_to_cloud


def main(argv: list[str] | None = None) -> int:
    project = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=project / "configs/xyzibd.yaml")
    frames = parser.add_mutually_exclusive_group()
    frames.add_argument("--frame-id", help="One frame; defaults to dataset.frame_id")
    frames.add_argument("--frame-ids", nargs="+", help="Several frames, processed separately in the given order")
    parser.add_argument("--max-depth-m", type=float, help="Inclusive maximum camera Z in metres")
    parser.add_argument("--max-display-points", type=int, default=100_000, help="PNG display sample only; PLY/NPZ stay complete")
    parser.add_argument("--output-dir", type=Path, help="Parent directory; results go into frame_<ID>/")
    parser.add_argument("--show", action="store_true", help="Open an Open3D window; close it to continue to the next frame")
    args = parser.parse_args(argv)
    try:
        config = load_config(args.config)
        if config.get("dataset.name") != "xyzibd":
            raise ConfigurationError("This example requires an XYZ-IBD config.")
        for frame_id in args.frame_ids or [args.frame_id]:
            result = run_depth_to_cloud(
                config, frame_id=frame_id, output_dir=args.output_dir,
                max_depth_m=args.max_depth_m, max_display_points=args.max_display_points,
            )
            if args.show:
                from si3d.visualization import show_point_cloud

                cloud = result["cloud"]
                show_point_cloud(cloud, window_name=f"XYZ-IBD | {cloud.source.sensor} | {cloud.source.frame_id}")
                del cloud
            del result
        return 0
    except (SI3DError, OSError, yaml.YAMLError) as exc:
        print(f"ERROR: {exc}")
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
