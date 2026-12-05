"""W2 step 11: reproducible hand calculations for the first project presentation."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from si3d.core.errors import SI3DError
from si3d.core.models import CameraIntrinsics, DataSource, RigidTransform, SpatialData
from si3d.transforms import (
    backproject_rgbd, compose_transforms, invert_transform, project_to_image, transform_points,
)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=Path(__file__).resolve().parents[1] / "outputs/checks/hand_calculations")
    args = parser.parse_args(argv)
    try:
        camera = CameraIntrinsics(
            640, 480, np.array([[500, 0, 320], [0, 500, 240], [0, 0, 1]]), "PINHOLE", "Explicit hand-calculation K"
        )
        depth = np.zeros((480, 640), dtype=np.uint16)
        depth[290, 420] = 2000
        frame = SpatialData(
            source=DataSource("synthetic", "pinhole", "hand_calculation", "0"),
            coordinate_frame="camera", unit="m", depth=depth, depth_to_m=0.001, depth_semantics="z",
            valid_mask=depth > 0, intrinsics=camera,
        )
        cloud = backproject_rgbd(frame)
        np.testing.assert_allclose(cloud.points, [[0.4, 0.2, 2.0]], rtol=0, atol=1e-12)
        identity = RigidTransform(np.eye(4), "camera", "camera", "m", "Explicit synthetic camera identity")
        projected = project_to_image(cloud, camera, identity, chunk_size=1)
        assert projected.point_indices[290, 420] == 0
        assert projected.depth_m[290, 420] == 2.0 and projected.valid_mask.sum() == 1

        metres = SpatialData(
            source=DataSource("synthetic"), coordinate_frame="camera", unit="m",
            depth=depth.astype(np.float64) * 0.001, depth_to_m=1.0, depth_semantics="z", intrinsics=camera,
        )
        np.testing.assert_allclose(backproject_rgbd(metres).points, cloud.points, rtol=0, atol=1e-12)

        rotate_matrix = np.array([[0, -1, 0, 0], [1, 0, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]])
        translate_matrix = np.eye(4)
        translate_matrix[:3, 3] = [1, 2, 3]
        rotate = RigidTransform(rotate_matrix, "source", "middle", "m", "Synthetic +90 Z")
        translate = RigidTransform(translate_matrix, "middle", "target", "m", "Synthetic [1,2,3] m translation")
        combined = compose_transforms(rotate, translate)
        sequential = transform_points(
            transform_points([1, 0, 0], rotate, source_frame="source", unit="m"),
            translate, source_frame="middle", unit="m",
        )
        moved = transform_points([1, 0, 0], combined, source_frame="source", unit="m")
        restored = transform_points(moved, invert_transform(combined), source_frame="target", unit="m")
        np.testing.assert_allclose(moved, [1, 3, 3], rtol=0, atol=1e-12)
        np.testing.assert_allclose(sequential, moved, rtol=0, atol=1e-12)
        np.testing.assert_allclose(restored, [1, 0, 0], rtol=0, atol=1e-12)

        # 前三个点在同一条像素射线上：Z=3、Z=2、Z=2；其余测试无效输入。
        candidates = SpatialData(
            source=DataSource("synthetic"), coordinate_frame="camera", unit="m",
            points=np.array([[0.6, 0.3, 3], [0.4, 0.2, 2], [0.4, 0.2, 2],
                             [np.nan, 0, 1], [0, 0, -1], [0, 0, 0], [1000, 0, 1]]),
        )
        occlusion = project_to_image(candidates, camera, identity, chunk_size=1)
        assert occlusion.depth_m[290, 420] == 2.0
        assert occlusion.point_indices[290, 420] == 1 and occlusion.valid_mask.sum() == 1
        empty = SpatialData(source=DataSource("synthetic"), coordinate_frame="camera", unit="m", points=np.empty((0, 3)))
        missing = project_to_image(empty, camera, identity)
        assert np.isnan(missing.depth_m).all() and not missing.valid_mask.any() and (missing.point_indices == -1).all()

        report = {
            "scope": "Explicit synthetic checks; not a real-data calibration accuracy measurement",
            "intrinsics_K": camera.matrix.tolist(), "pixel_uv": [420, 290],
            "raw_depth": 2000, "depth_to_m": 0.001, "point_xyz_m": cloud.points[0].tolist(),
            "reprojected_pixel_uv": [420, 290], "reprojected_depth_m": float(projected.depth_m[290, 420]),
            "millimetre_and_metre_inputs_agree": True,
            "rigid_source_point": [1, 0, 0], "rigid_target_point": moved.tolist(),
            "inverse_restored_point": restored.tolist(), "sequential_and_combined_agree": True,
            "zbuffer_depth_m": float(occlusion.depth_m[290, 420]),
            "zbuffer_original_point_index": int(occlusion.point_indices[290, 420]),
            "zbuffer_stats": occlusion.metadata["stats"], "empty_output_uses_nan_false_minus_one": True,
        }
        output = args.output_dir.resolve()
        output.mkdir(parents=True, exist_ok=True)
        (output / "hand_calculations.json").write_text(
            json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8"
        )
        print("Backprojection: (u,v)=(420,290), raw=2000, s=0.001 -> XYZ=[0.4,0.2,2.0] m")
        print("Forward projection: XYZ=[0.4,0.2,2.0] m -> pixel=(420,290), Z=2 m")
        print(f"Rigid transform: [1,0,0] -> {moved.tolist()}; inverse -> {restored.tolist()}")
        print("Units: raw 2000 * 0.001 and raw 2 * 1.0 give the same geometry")
        print("Z-buffer: same pixel, Z=[3,2,2] -> Z=2, original point index=1")
        print("Invalid/empty input: excluded; missing output is NaN / False / -1")
        print(f"All explicit hand-calculation checks passed. Saved: {output / 'hand_calculations.json'}")
        return 0
    except (SI3DError, OSError) as exc:
        print(f"ERROR: {exc}")
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
