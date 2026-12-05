"""W2 step 9: audit ETH3D image association and scan -> world -> camera chain."""

from __future__ import annotations

import argparse
from copy import deepcopy
from dataclasses import asdict, replace
import json
from pathlib import Path

import numpy as np

from si3d.config import load_config
from si3d.core.errors import DataValidationError, SI3DError
from si3d.core.models import SpatialData
from si3d.data import load_spatial_data
from si3d.transforms import (
    compose_transform_chain, eth3d_camera_chain, invert_transform,
    transform_point_cloud, transform_points,
)
from si3d.visualization import save_point_cloud, show_coordinate_frames


def select_check_sample(data: SpatialData, max_points: int) -> tuple[SpatialData, np.ndarray]:
    """Keep the reader's complete scan intact; select explicit source-row indices."""
    if max_points <= 0:
        raise DataValidationError("max_check_points must be positive.")
    step = max(1, int(np.ceil(len(data.points) / max_points)))
    indices = np.arange(0, len(data.points), step, dtype=np.int64)
    keep = np.isfinite(data.points[indices]).all(axis=1)
    if data.valid_mask is not None:
        keep &= data.valid_mask[indices]
    indices = indices[keep]
    if len(indices) == 0:
        raise DataValidationError("The check sample contains no valid points.")
    metadata = deepcopy(data.metadata)
    metadata["check_sample"] = {
        "source_point_count": len(data.points), "sample_point_count": len(indices),
        "selection": "deterministic source-row stride, followed by validity filtering",
        "stride": step, "indices_archive": "chain_samples.npz: source_point_indices",
    }
    sample = replace(
        data, source=deepcopy(data.source), points=data.points[indices].copy(),
        point_colors=None if data.point_colors is None else data.point_colors[indices].copy(),
        intensity=None if data.intensity is None else data.intensity[indices].copy(),
        normals=None if data.normals is None else data.normals[indices].copy(),
        confidence=None if data.confidence is None else data.confidence[indices].copy(),
        valid_mask=np.ones(len(indices), dtype=bool), metadata=metadata,
        # 核对图像尺寸后，样本对象只附标定；避免复制大幅 DSLR 图像。
        color_image=None, gray_image=None, missing_fields=dict(data.missing_fields),
        transforms=deepcopy(data.transforms), intrinsics=deepcopy(data.intrinsics),
    )
    return sample, indices


def main(argv: list[str] | None = None) -> int:
    project = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=project / "configs/eth3d.yaml")
    parser.add_argument("--frame-id", help="COLMAP image ID; defaults to the config")
    parser.add_argument("--max-check-points", type=int, default=50_000)
    parser.add_argument("--output-dir", type=Path)
    parser.add_argument("--show", action="store_true", help="Show the check sample and scan/camera axes in world coordinates")
    args = parser.parse_args(argv)
    try:
        config = load_config(args.config)
        data = load_spatial_data(config, frame_id=args.frame_id)
        steps = eth3d_camera_chain(data)
        combined = compose_transform_chain(steps)
        sample, indices = select_check_sample(data, args.max_check_points)
        space = data.metadata["point_cloud_coordinate_space"]
        world_sample = transform_point_cloud(sample, steps[0]) if space == "scan_local" else sample
        sequential = transform_point_cloud(world_sample, steps[-1])
        camera_sample = transform_point_cloud(sample, combined)
        camera_sample.metadata["point_cloud_coordinate_space"] = "camera"
        camera_sample.metadata["scan_alignment_applied"] = True
        camera_sample.metadata["actual_chain"] = [
            asdict(item) | {"matrix": item.matrix.tolist()} for item in steps
        ]
        recovered = transform_points(
            camera_sample.points, invert_transform(combined),
            source_frame=combined.target_frame, unit="m",
        )
        np.testing.assert_allclose(sequential.points, camera_sample.points, rtol=0, atol=1e-8)
        np.testing.assert_allclose(recovered, sample.points, rtol=0, atol=1e-8)
        world_from_camera = invert_transform(steps[-1])
        center_world = world_from_camera.matrix[:3, 3]
        center_camera = transform_points(
            center_world, steps[-1], source_frame=steps[-1].source_frame, unit="m"
        )
        np.testing.assert_allclose(center_camera, [0, 0, 0], rtol=0, atol=1e-8)

        output = args.output_dir
        if output is None:
            root = config.path(config.get("output_dir") or "outputs/eth3d")
            output = root / f"view_{data.source.frame_id}" / "chain"
        output = output.resolve()
        output.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(
            output / "chain_samples.npz", source_point_indices=indices,
            source_points_m=sample.points, world_points_m=world_sample.points,
            camera_points_m=camera_sample.points, sequential_camera_points_m=sequential.points,
            recovered_source_points_m=recovered,
        )
        save_point_cloud(camera_sample, output / "camera_sample.ply")
        report = {
            "source": asdict(data.source), "unit": data.unit,
            "input_coordinate_space": space, "source_point_count": len(data.points),
            "sample_point_count": len(indices), "sample_selection": sample.metadata["check_sample"],
            "image_id": data.metadata["image_id"], "image_name": data.metadata["image_name"],
            "camera_id": data.metadata["camera_id"],
            "image_size_wh": [data.intrinsics.width, data.intrinsics.height],
            "decoded_image_size_wh": [data.color_image.shape[1], data.color_image.shape[0]],
            "source_K": data.metadata["source_K"], "internal_K": data.intrinsics.matrix.tolist(),
            "pixel_offset_to_internal": data.metadata["pixel_offset_to_internal"],
            "quaternion_order": data.metadata["quaternion_order"],
            "source_quaternion_wxyz": data.metadata["source_quaternion_wxyz"],
            "source_quaternion_norm": data.metadata["source_quaternion_norm"],
            "extrinsic_direction": data.metadata["extrinsic_direction"],
            "steps": [asdict(item) | {"matrix": item.matrix.tolist()} for item in steps],
            "combined": asdict(combined) | {"matrix": combined.matrix.tolist()},
            "camera_center_world_m": center_world.tolist(),
            "chain_max_error_m": float(np.max(np.abs(sequential.points - camera_sample.points))),
            "inverse_max_error_m": float(np.max(np.abs(recovered - sample.points))),
            "positive_camera_z_count_in_sample": int(np.count_nonzero(camera_sample.points[:, 2] > 0)),
            "scope": "Calibration association and sampled algebraic chain audit; rasterization/occlusion are not run.",
            "reference": "https://www.eth3d.net/documentation",
        }
        (output / "transform_chain.json").write_text(
            json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8"
        )
        lines = [
            f"ETH3D {data.source.scene}, IMAGE_ID={report['image_id']}, CAMERA_ID={report['camera_id']}",
            f"Image: {report['image_name']}; size={report['image_size_wh']} (width,height)",
            f"Input point coordinates: {space}; all lengths/translations in metres",
            "Quaternion order: qw,qx,qy,qz; Hamilton; images.txt maps world -> camera",
            f"Full chain: {' -> '.join([steps[0].source_frame] + [item.target_frame for item in steps])}",
            "Composition: T_last @ ... @ T_first (column-vector convention)",
        ]
        for index, item in enumerate(steps, start=1):
            lines.extend([f"Step {index}: {item.target_frame}_from_{item.source_frame}",
                          f"Source: {item.provenance}", np.array2string(item.matrix, precision=12)])
        lines.extend([
            "Combined matrix:", np.array2string(combined.matrix, precision=12),
            f"Camera center in world = -R.T @ t = {center_world.tolist()}",
            f"Full source scan: {len(data.points)} points; checked sample: {len(indices)} points",
            f"Chain max error: {report['chain_max_error_m']:.3e} m",
            f"Inverse max error: {report['inverse_max_error_m']:.3e} m",
            "camera_sample.ply is the explicit check sample, not the complete scan.",
            report["scope"], f"Reference: {report['reference']}",
        ])
        text = "\n".join(lines) + "\n"
        (output / "transform_chain.txt").write_text(text, encoding="utf-8")
        print(text)
        print(f"Saved: {output}")
        if args.show:
            poses = ([steps[0]] if space == "scan_local" else []) + [world_from_camera]
            show_coordinate_frames(world_sample, poses, window_name=f"ETH3D view {data.source.frame_id} | all axes in world")
        return 0
    except (SI3DError, OSError) as exc:
        print(f"ERROR: {exc}")
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
