"""ETH3D full scan -> camera -> z-buffer depth and original-RGB comparison."""

from __future__ import annotations

import argparse
from pathlib import Path

import yaml

from si3d.config import load_config
from si3d.core.errors import SI3DError
from si3d.pipelines import run_laser_to_rgb


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path(__file__).resolve().parents[1] / "configs/eth3d.yaml")
    parser.add_argument("--frame-id", help="COLMAP image ID; defaults to the config")
    parser.add_argument("--output-dir", type=Path, help="Override the exact output directory")
    parser.add_argument("--chunk-size", type=int, help="Points processed per chunk; default 200000")
    parser.add_argument("--overlay-alpha", type=float, help="Projected color opacity in [0,1]; default 0.65")
    parser.add_argument("--show", action="store_true", help="Show the saved three-panel comparison")
    args = parser.parse_args(argv)
    try:
        result = run_laser_to_rgb(
            load_config(args.config), frame_id=args.frame_id, output_dir=args.output_dir,
            chunk_size=args.chunk_size, overlay_alpha=args.overlay_alpha,
        )
        if args.show:
            from PIL import Image
            import matplotlib.pyplot as plt

            with Image.open(Path(result["output_dir"]) / "comparison.png") as preview:
                figure, axis = plt.subplots(figsize=(18, 6))
                axis.imshow(preview)
                axis.axis("off")
                figure.tight_layout()
                plt.show()
                plt.close(figure)
        return 0
    except (SI3DError, OSError, yaml.YAMLError) as exc:
        print(f"ERROR: {exc}")
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
