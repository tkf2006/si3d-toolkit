"""W2 step 8: known rotation/translation, inverse, chain, and coordinate-frame axes."""

from __future__ import annotations

import argparse
from dataclasses import asdict
import json
from pathlib import Path

import numpy as np

from si3d.core.errors import SI3DError
from si3d.core.models import DataSource, RigidTransform, SpatialData
from si3d.transforms import (
    compose_transform_chain, invert_transform, transform_point_cloud, transform_points,
)
from si3d.visualization import save_point_cloud, show_coordinate_frames, show_point_cloud


def build_demo() -> tuple[SpatialData, tuple[RigidTransform, ...]]:
    # 只用 NumPy 生成六个面，便于观察旋转方向及逐点颜色是否保留。
    a, b = np.meshgrid(np.linspace(0, 0.4, 21), np.linspace(0, 0.4, 21))
    a, b = a.ravel(), b.ravel()
    faces, normals, colors = [], [], []
    face_colors = [[1, 0.2, 0.2], [0.6, 0.1, 0.1], [0.2, 1, 0.2],
                   [0.1, 0.6, 0.1], [0.2, 0.2, 1], [0.1, 0.1, 0.6]]
    for axis in range(3):
        for side in (0, 1):
            face = np.empty((len(a), 3))
            face[:, axis] = side * 0.4
            others = [index for index in range(3) if index != axis]
            face[:, others[0]], face[:, others[1]] = a, b
            normal = np.zeros(3)
            normal[axis] = 1 if side else -1
            faces.append(face)
            normals.append(np.tile(normal, (len(a), 1)))
            colors.append(np.tile(face_colors[2 * axis + side], (len(a), 1)))
    source = SpatialData(
        source=DataSource("synthetic", "numpy_cube", "rigid_transform_demo", "0"),
        coordinate_frame="demo_source", unit="m", points=np.vstack(faces),
        point_colors=np.vstack(colors), normals=np.vstack(normals),
    )
    rotate = np.eye(4)
    rotate[:3, :3] = [[0, -1, 0], [1, 0, 0], [0, 0, 1]]
    translate = np.eye(4)
    translate[:3, 3] = [1, 2, 3]
    steps = (
        RigidTransform(rotate, "demo_source", "demo_rotated", "m", "Synthetic +90 degree rotation about Z"),
        RigidTransform(translate, "demo_rotated", "demo_target", "m", "Synthetic translation [1,2,3] metres"),
    )
    return source, steps


def main(argv: list[str] | None = None) -> int:
    project = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=project / "outputs/checks/rigid_transforms")
    parser.add_argument("--show", action="store_true", help="Show source view, then target view after closing it")
    args = parser.parse_args(argv)
    try:
        source, steps = build_demo()
        combined = compose_transform_chain(steps)
        inverse = invert_transform(combined)
        target = transform_point_cloud(source, combined)
        sequential = transform_point_cloud(transform_point_cloud(source, steps[0]), steps[1])
        recovered = transform_points(target.points, inverse, source_frame=target.coordinate_frame, unit="m")
        anchor = transform_points([1, 0, 0], combined, source_frame="demo_source", unit="m")
        np.testing.assert_allclose(anchor, [1, 3, 3], rtol=0, atol=1e-12)
        np.testing.assert_allclose(target.points, sequential.points, rtol=0, atol=1e-12)
        np.testing.assert_allclose(recovered, source.points, rtol=0, atol=1e-12)
        np.testing.assert_array_equal(target.point_colors, source.point_colors)
        np.testing.assert_allclose(np.linalg.norm(target.normals, axis=1), 1, atol=1e-12)

        output = args.output_dir.resolve()
        output.mkdir(parents=True, exist_ok=True)
        save_point_cloud(source, output / "source.ply")
        save_point_cloud(target, output / "target.ply")
        report = {
            "unit": "m", "point_count": len(source.points),
            "steps": [asdict(item) | {"matrix": item.matrix.tolist()} for item in steps],
            "combined": asdict(combined) | {"matrix": combined.matrix.tolist()},
            "inverse": asdict(inverse) | {"matrix": inverse.matrix.tolist()},
            "anchor_source": [1, 0, 0], "anchor_target": anchor.tolist(),
            "chain_max_error_m": float(np.max(np.abs(target.points - sequential.points))),
            "inverse_max_error_m": float(np.max(np.abs(recovered - source.points))),
        }
        (output / "transform_checks.json").write_text(
            json.dumps(report, indent=2, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8"
        )
        print(f"Anchor: [1, 0, 0] -> {anchor.tolist()} m")
        print(f"Chain max error: {report['chain_max_error_m']:.3e} m")
        print(f"Inverse max error: {report['inverse_max_error_m']:.3e} m")
        print(f"Frames: {source.coordinate_frame} -> {target.coordinate_frame}")
        print(f"Saved: {output}")
        if args.show:
            show_point_cloud(source, window_name="Step 8 BEFORE | demo_source coordinates")
            show_coordinate_frames(
                target, [combined], window_name="Step 8 AFTER | target axes at 0, source axes at [1,2,3]"
            )
        return 0
    except (SI3DError, OSError) as exc:
        print(f"ERROR: {exc}")
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
