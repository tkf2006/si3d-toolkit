"""Measure nonzero-depth coverage inside supplied visible GT masks (diagnosis only)."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
from PIL import Image


def audit(scene: Path, sensors: list[str], frame_ids: list[str]) -> dict:
    records = []
    for sensor in sensors:
        cameras = json.loads((scene / f"scene_camera_{sensor}.json").read_text(encoding="utf-8"))
        gt = json.loads((scene / f"scene_gt_{sensor}.json").read_text(encoding="utf-8"))
        for fid in frame_ids:
            key = str(int(fid))
            with Image.open(scene / f"depth_{sensor}" / f"{fid}.png") as image:
                depth = np.asarray(image)
            mask_paths = sorted((scene / f"mask_visib_{sensor}").glob(f"{fid}_*.png"))
            if len(mask_paths) != len(gt[key]):
                raise ValueError(f"Visible-mask/instance count mismatch: {sensor}/{fid}")
            mask = np.zeros(depth.shape, dtype=bool)
            for path in mask_paths:
                with Image.open(path) as image:
                    instance = np.asarray(image)
                if instance.shape != depth.shape:
                    raise ValueError(f"Mask/depth shape mismatch: {path}")
                mask |= instance > 0
            if not mask.any():
                raise ValueError(f"No visible object mask pixels: {sensor}/{fid}")
            valid = np.isfinite(depth) & (depth > 0)
            on_objects = valid & mask
            y, x = np.nonzero(mask)
            z = depth[on_objects].astype(float) * cameras[key]["depth_scale"] / 1000
            coverage = float(on_objects.sum() / mask.sum())
            records.append({
                "sensor": sensor, "frame_id": fid, "instance_count": len(mask_paths),
                "object_mask_pixels": int(mask.sum()), "object_nonzero_depth_pixels": int(on_objects.sum()),
                "object_nonzero_depth_coverage": coverage, "object_missing_depth_ratio": 1 - coverage,
                "object_fraction_of_all_points": float(on_objects.sum() / valid.sum()),
                "object_z_percentiles_1_50_99_m": np.percentile(z, [1, 50, 99]).tolist() if len(z) else None,
                "object_mask_bbox_uvwh": [int(x.min()), int(y.min()), int(np.ptp(x) + 1), int(np.ptp(y) + 1)],
                "full_nonzero_depth_count": int(valid.sum()),
            })
    return {
        "scene": str(scene.resolve()), "records": records,
        "method": "Union of all supplied mask_visib_<sensor> PNGs; count finite positive raw depth at those pixels.",
        "limitations": "GT used only for this diagnosis, not display ROI or segmentation. Nonzero coverage does not establish correct surface depth, sensor accuracy or cross-sensor registration.",
    }


def main() -> None:
    project = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", type=Path, default=project / "data/raw/xyzibd/val/000000")
    parser.add_argument("--sensors", nargs="+", default=["photoneo", "xyz", "realsense"])
    parser.add_argument("--frame-ids", nargs="+", default=["000000", "000001", "000002"])
    parser.add_argument("--output", type=Path, default=project / "outputs/xyzibd_diagnostic/depth_coverage.json")
    args = parser.parse_args()
    report = audit(args.scene, args.sensors, args.frame_ids)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    for row in report["records"]:
        print(f"{row['sensor']:10} {row['frame_id']}: object nonzero-depth coverage {row['object_nonzero_depth_coverage']:.2%}")
    print(f"Saved: {args.output}")


if __name__ == "__main__":
    main()
