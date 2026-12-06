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
    parser.add_argument("--roi", type=int, nargs=4, metavar=("U", "V", "WIDTH", "HEIGHT"),
                        help="Display-only pixel crop; full PLY/NPZ stay complete. ROI is specific to each viewpoint.")
    parser.add_argument("--detail", action="store_true", help="Save local-depth and normal-lighting detail PNG/JSON")
    parser.add_argument("--color-mode", choices=("depth", "normals"), default="normals", help="Interactive display colors")
    parser.add_argument("--normal-radius-m", type=float, default=0.0025, help="Radius for display normal estimation, in metres")
    parser.add_argument("--point-size", type=float, default=1.0, help="Interactive point size in pixels")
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
            if args.detail or args.roi:
                from si3d.visualization import save_point_cloud_detail_preview

                detail_path = Path(result["output_dir"]) / "point_cloud_detail.png"
                save_point_cloud_detail_preview(
                    result["cloud"], detail_path, roi_uvwh=args.roi, normal_radius_m=args.normal_radius_m,
                )
                print(f"Detail preview: {detail_path}")
            if args.show:
                from si3d.visualization import show_point_cloud

                cloud = result["cloud"]
                show_point_cloud(
                    cloud, window_name=f"XYZ-IBD | {cloud.source.sensor} | {cloud.source.frame_id}",
                    roi_uvwh=args.roi, color_mode=args.color_mode, normal_radius_m=args.normal_radius_m,
                    point_size=args.point_size, show_axes=False,
                )
                del cloud
            del result
        return 0
    except (SI3DError, OSError, yaml.YAMLError) as exc:
        print(f"ERROR: {exc}")
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
