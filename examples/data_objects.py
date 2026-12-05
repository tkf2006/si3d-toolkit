"""Create synthetic schema examples, without dataset or geometry pipelines."""

from __future__ import annotations

import argparse
from dataclasses import asdict, fields
import json
from pathlib import Path

import numpy as np

from si3d import SCHEMA_VERSION, CameraIntrinsics, DataSource, RigidTransform, SpatialData


def build_example_objects() -> dict[str, SpatialData]:
    """Return independent RGB-D, point-cloud and gray/depth objects."""
    camera = CameraIntrinsics(
        width=3, height=2,
        matrix=np.array([[500.0, 0, 1.0], [0, 500.0, 0.5], [0, 0, 1]]),
        model="PINHOLE", source="Explicit synthetic calibration; not a real sensor.",
    )
    source_notes = {
        "version": "Synthetic example has no upstream release.",
        "acquired_at": "Generated in memory; not downloaded or captured.",
        "license_reference": "No external dataset files are included.",
        "files": "All arrays are defined in examples/data_objects.py.",
    }
    rgbd = SpatialData(
        source=DataSource(
            dataset="synthetic_schema_examples", sensor="synthetic_rgbd",
            scene="schema_demo", frame_id="rgbd_0", missing_fields=dict(source_notes),
        ),
        coordinate_frame="synthetic_rgbd_camera", unit="m",
        depth=np.array([[1000, 0, 1500], [2000, 2500, 3000]], dtype=np.uint16),
        color_image=np.array(
            [[[255, 0, 0], [0, 0, 0], [0, 255, 0]],
             [[0, 0, 255], [255, 255, 255], [128, 128, 128]]], dtype=np.uint8,
        ),
        valid_mask=np.array([[True, False, True], [True, True, True]]),
        intrinsics=camera, depth_to_m=0.001, depth_semantics="z",
        rgb_depth_registered=True,
        missing_fields={
            "confidence": "No confidence measurement is simulated.",
            "transforms": "Example stays in its camera frame; no world pose is defined.",
        },
        metadata={
            "synthetic": True, "pixel_origin": "top_left_pixel_center_0",
            "image_frame": "synthetic_rgbd_camera",
            "original_length_unit": "mm", "original_to_m": 0.001,
            "original_depth_unit": "mm",
            "unit_conversion_source": "Synthetic encoding is defined in this example.",
            "depth_scale_source": "One raw depth unit is defined as one millimetre.",
            "depth_invalid_values": [0], "normalizations_applied": [],
        },
    )

    matrix = np.eye(4)
    matrix[:3, 3] = [0.1, 0.0, 0.0]
    cloud = SpatialData(
        source=DataSource(
            dataset="synthetic_schema_examples", sensor="synthetic_scanner",
            scene="schema_demo", frame_id="cloud_0", missing_fields=dict(source_notes),
        ),
        coordinate_frame="synthetic_scan", unit="m",
        points=np.array([[0.0, 0.0, 1.0], [0.1, 0.0, 1.1], [0.0, 0.2, 1.2]]),
        point_colors=np.array([[1.0, 0, 0], [0, 1.0, 0], [0, 0, 1.0]]),
        intensity=np.array([12.0, 24.0, 36.0]),
        valid_mask=np.array([True, True, True]),
        confidence=np.array([0.9, 0.8, 0.7]),
        transforms=[RigidTransform(
            matrix=matrix, source_frame="synthetic_scan", target_frame="synthetic_world",
            unit="m", provenance="Explicit synthetic translation; not applied to points.",
        )],
        missing_fields={"intrinsics": "This point-cloud example has no camera/image."},
        metadata={
            "synthetic": True, "original_length_unit": "m", "original_to_m": 1.0,
            "unit_conversion_source": "Synthetic points are defined directly in metres.",
            "intensity_semantics": "Synthetic arbitrary units, not RGB/confidence.",
            "confidence_semantics": "Synthetic scores in [0,1]; not measured sensor confidence.",
            "normalizations_applied": [],
        },
    )

    gray_depth = SpatialData(
        source=DataSource(
            dataset="synthetic_schema_examples", sensor="synthetic_gray_depth",
            scene="schema_demo", frame_id="gray_0", missing_fields=dict(source_notes),
        ),
        coordinate_frame="synthetic_gray_depth_camera", unit="m",
        depth=np.array([[10000, 12000, 0], [15000, 16000, 18000]], dtype=np.uint16),
        gray_image=np.array([[10, 40, 0], [120, 180, 240]], dtype=np.uint8),
        valid_mask=np.array([[True, True, False], [True, True, True]]),
        intrinsics=CameraIntrinsics(
            width=3, height=2, matrix=camera.matrix.copy(), model="PINHOLE",
            source="Explicit synthetic calibration for the gray/depth example.",
        ),
        depth_to_m=0.0001, depth_semantics="z", timestamp_s=1.25,
        metadata={
            "synthetic": True, "pixel_origin": "top_left_pixel_center_0",
            "image_frame": "synthetic_gray_depth_camera", "gray_depth_registered": True,
            "timestamp_reference": "Synthetic clock starts at 0 seconds.",
            "original_length_unit": "mm", "original_to_m": 0.001,
            "original_depth_unit": "0.1 mm per raw count",
            "unit_conversion_source": "Synthetic metric source uses millimetres.",
            "depth_scale_source": "One raw count is defined as 0.1 millimetre.",
            "depth_invalid_values": [0], "normalizations_applied": [],
        },
    )
    return {"rgbd_frame": rgbd, "point_cloud": cloud, "gray_depth_frame": gray_depth}


def _json_default(value: object) -> object:
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    raise TypeError(f"Unsupported JSON value: {type(value).__name__}")


def main() -> None:
    default_output = Path(__file__).resolve().parents[1] / "data/manifests/spatial_data_v01_examples.json"
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=default_output)
    args = parser.parse_args()
    objects = build_example_objects()
    payload = {
        "schema_version": SCHEMA_VERSION,
        "synthetic": True,
        "purpose": "Data-object examples only; no real-dataset or geometry experiment.",
        "array_specs": {
            name: {item.name: {"shape": list(value.shape), "dtype": str(value.dtype)}
                   for item in fields(data)
                   if isinstance(value := getattr(data, item.name), np.ndarray)}
            for name, data in objects.items()
        },
        "objects": {name: asdict(data) for name, data in objects.items()},
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2, default=_json_default, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(f"Created {len(objects)} validated synthetic objects: {args.output.resolve()}")


if __name__ == "__main__":
    main()
