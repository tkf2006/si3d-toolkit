"""Read-only raw-data audit for the explicitly selected W1 samples.

Runs Pillow/NumPy and text parsers, not SI3D's unfinished data/geometry APIs.
Writes only data/manifests/minimal_read_audit.json and docs/data_log.csv.
No network, downloads, image/point transformations, fitting or unit-test runs.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import platform
import sys
from datetime import datetime, timedelta, timezone
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import PIL
from PIL import Image
import yaml


class Audit:
    def __init__(self, root: Path):
        self.root = root
        self.fingerprints: dict[str, dict] = {}
        self.checks: list[dict] = []

    def path(self, relative: str) -> Path:
        path = (self.root / relative).resolve()
        if not path.is_relative_to(self.root):
            raise ValueError(f"Path outside project: {relative}")
        return path

    def relative(self, path: Path) -> str:
        return path.resolve().relative_to(self.root).as_posix()

    def require(self, condition: bool, name: str, detail: str = "") -> None:
        self.checks.append({"name": name, "passed": bool(condition), "detail": detail})
        if not condition:
            raise ValueError(f"{name}: {detail}")

    def fingerprint(self, relative: str) -> dict:
        if relative not in self.fingerprints:
            path = self.path(relative)
            digest = hashlib.sha256()
            with path.open("rb") as handle:
                for block in iter(lambda: handle.read(1024 * 1024), b""):
                    digest.update(block)
            self.fingerprints[relative] = {
                "path": relative, "bytes": path.stat().st_size, "sha256": digest.hexdigest()
            }
        return self.fingerprints[relative]

    def text(self, relative: str) -> str:
        self.fingerprint(relative)
        return self.path(relative).read_text(encoding="utf-8-sig")

    def json(self, relative: str):
        return json.loads(self.text(relative))

    def config(self, relative: str) -> dict:
        return yaml.safe_load(self.text(relative))

    def index(self, relative: str) -> list[dict]:
        return list(csv.DictReader(self.text(relative).splitlines()))

    def image(self, relative: str, *, depth: bool = False, scale: float | None = None) -> dict:
        fingerprint = self.fingerprint(relative)
        with Image.open(self.path(relative)) as image:
            image.load()  # Decode all selected image pixels, not just the header.
            data = np.array(image)
            info = {
                **fingerprint, "format": image.format, "mode": image.mode,
                "width": image.width, "height": image.height,
                "shape": list(data.shape), "dtype": str(data.dtype),
                "decoded": True,
            }
            if data.ndim == 3 and data.shape[2] == 3:
                info["rgb_channels_identical"] = bool(
                    np.array_equal(data[:, :, 0], data[:, :, 1])
                    and np.array_equal(data[:, :, 0], data[:, :, 2])
                )
        if depth:
            self.require(data.ndim == 2, f"{relative}: scalar depth image")
            self.require(np.issubdtype(data.dtype, np.integer), f"{relative}: integer raw depth")
            finite = np.isfinite(data)
            positive = finite & (data > 0)
            positive_count = int(np.count_nonzero(positive))
            total = int(data.size)
            info["raw_statistics"] = {
                "pixel_count": total,
                "zero_count": int(np.count_nonzero(data == 0)),
                "nan_count": int(np.count_nonzero(np.isnan(data))),
                "inf_count": int(np.count_nonzero(np.isinf(data))),
                "finite_positive_count": positive_count,
                "finite_positive_ratio": positive_count / total,
                "dtype_max_code_count": int(np.count_nonzero(data == np.iinfo(data.dtype).max)),
                "raw_min": int(data.min()), "raw_max": int(data.max()),
                "positive_min": int(data[positive].min()) if positive_count else None,
                "positive_max": int(data[positive].max()) if positive_count else None,
            }
            info["depth_to_m"] = scale
            info["positive_range_m"] = [
                float(data[positive].min()) * scale,
                float(data[positive].max()) * scale,
            ] if positive_count and scale is not None else None
            info["validity_note"] = (
                "Finite-positive/zero statistics only. Zero is excluded from usable depth; "
                "no undocumented extra sentinel is silently classified as invalid."
            )
            self.require(positive_count > 0, f"{relative}: contains usable positive depth")
        return info

    def ply(self, relative: str) -> dict:
        """Stream every packed vertex; inspect scalar element layout without changing it."""
        types = {
            "char": "i1", "int8": "i1", "uchar": "u1", "uint8": "u1",
            "short": "<i2", "int16": "<i2", "ushort": "<u2", "uint16": "<u2",
            "int": "<i4", "int32": "<i4", "uint": "<u4", "uint32": "<u4",
            "float": "<f4", "float32": "<f4", "double": "<f8", "float64": "<f8",
        }
        path = self.path(relative)
        digest = hashlib.sha256()
        elements: list[dict] = []
        header_lines = []
        with path.open("rb") as handle:
            while True:
                line = handle.readline()
                if not line:
                    raise ValueError("Truncated PLY header")
                digest.update(line)
                text = line.decode("ascii").strip()
                header_lines.append(text)
                parts = text.split()
                if parts[:1] == ["element"]:
                    elements.append({"name": parts[1], "count": int(parts[2]), "properties": []})
                elif parts[:1] == ["property"]:
                    if parts[1] == "list":
                        raise ValueError("This audit supports scalar-element PLY only")
                    elements[-1]["properties"].append((parts[2], types[parts[1]]))
                if text == "end_header":
                    break
            self.require("format binary_little_endian 1.0" in header_lines, "PLY binary format")
            header_bytes = handle.tell()
            expected_bytes = header_bytes + sum(
                element["count"] * np.dtype(element["properties"]).itemsize for element in elements
            )
            self.require(expected_bytes == path.stat().st_size, "PLY payload byte count",
                         f"declared={expected_bytes}; file={path.stat().st_size}")
            scanned = nonfinite = 0
            minimum = np.full(3, np.inf)
            maximum = np.full(3, -np.inf)
            for element in elements:
                dtype = np.dtype(element["properties"])
                remaining = element["count"]
                while remaining:
                    count = min(remaining, 100_000)
                    raw = handle.read(count * dtype.itemsize)
                    self.require(len(raw) == count * dtype.itemsize, "PLY chunk readable",
                                 f"element={element['name']}; records={count}")
                    digest.update(raw)
                    if element["name"] == "vertex":
                        records = np.frombuffer(raw, dtype=dtype)
                        coordinates = np.column_stack([records[name] for name in ("x", "y", "z")])
                        valid = np.isfinite(coordinates).all(axis=1)
                        scanned += count
                        nonfinite += int(np.count_nonzero(~valid))
                        if valid.any():
                            minimum = np.minimum(minimum, coordinates[valid].min(axis=0))
                            maximum = np.maximum(maximum, coordinates[valid].max(axis=0))
                    remaining -= count
            self.require(not handle.read(1), "PLY no unparsed tail")
        fingerprint = {"path": relative, "bytes": path.stat().st_size, "sha256": digest.hexdigest()}
        self.fingerprints[relative] = fingerprint
        return {
            **fingerprint, "format": "binary_little_endian", "elements": elements,
            "vertices_decoded": scanned, "nonfinite_xyz_count": nonfinite,
            "xyz_min_m": minimum.tolist() if scanned > nonfinite else None,
            "xyz_max_m": maximum.tolist() if scanned > nonfinite else None,
            "unit_basis": "ETH3D metric convention; not inferred from coordinate magnitudes",
            "coordinate_frame": "eth3d_pipes_scan1", "scan_alignment_applied": False,
        }


def camera_records(audit: Audit, relative: str) -> dict:
    records = {}
    for line in audit.text(relative).splitlines():
        if not line.strip() or line.startswith("#"):
            continue
        parts = line.split()
        audit.require(parts[1] == "PINHOLE" and len(parts) == 8, "ETH3D PINHOLE camera record")
        records[parts[0]] = {
            "model": parts[1], "width": int(parts[2]), "height": int(parts[3]),
            "parameters": list(map(float, parts[4:])),
        }
    return records


def image_records(audit: Audit, relative: str) -> dict:
    lines = iter(audit.text(relative).splitlines())
    records = {}
    for line in lines:
        if not line.strip() or line.startswith("#"):
            continue
        parts = line.split(maxsplit=9)
        audit.require(len(parts) == 10, "ETH3D image metadata structure")
        records[parts[0]] = {
            "image_id": parts[0], "quaternion_wxyz": list(map(float, parts[1:5])),
            "translation_m": list(map(float, parts[5:8])),
            "camera_id": parts[8], "name": parts[9],
        }
        audit.require(next(lines, None) is not None, "ETH3D observation line present")
    return records


def audit_redwood(audit: Audit, selection: dict) -> dict:
    config = audit.config(selection["config"])
    rows = {row["frame_id"]: row for row in audit.index(selection["index"])}
    intrinsic = audit.json(config["inputs"]["intrinsics"])
    k = np.asarray(intrinsic["intrinsic_matrix"]).reshape((3, 3), order="F")
    audit.require(np.allclose(k, config["camera"]["K"], rtol=0, atol=1e-10),
                  "Redwood source intrinsics match config")
    pairs = {tuple(line.split()) for line in audit.text(config["inputs"]["pairing"]).splitlines() if line.strip()}
    frames = []
    for frame_id in selection["frame_ids"]:
        row = rows[frame_id]
        prefix = "data/raw/redwood/SampleRedwoodRGBDImages/"
        audit.require((row["depth_path"].removeprefix(prefix), row["rgb_path"].removeprefix(prefix)) in pairs,
                      f"Redwood {frame_id}: RGB/depth pair is declared in rgbd.match")
        rgb = audit.image(row["rgb_path"])
        depth = audit.image(row["depth_path"], depth=True, scale=float(config["camera"]["depth_to_m"]))
        expected = (intrinsic["width"], intrinsic["height"])
        audit.require((rgb["width"], rgb["height"]) == expected == (depth["width"], depth["height"]),
                      f"Redwood {frame_id}: dimensions match calibration")
        audit.require(rgb["mode"] == "RGB" and depth["dtype"] == "uint16",
                      f"Redwood {frame_id}: RGB and 16-bit depth encodings")
        frames.append({"frame_id": frame_id, "rgb": rgb, "depth": depth})
    return {
        "status": "passed", "frame_count": len(frames), "frames": frames,
        "intrinsics_source": config["inputs"]["intrinsics"], "K_internal": k.tolist(),
        "depth_semantics": "z", "depth_semantics_basis": "Open3D Redwood sample format",
        "rgb_depth_registration": "declared by sample convention; no geometric correspondence test",
        "trajectory": {"path": config["inputs"]["trajectory"], "direction_status": "deferred_to_multiview_stage"},
    }


def audit_eth3d(audit: Audit, selection: dict) -> dict:
    config = audit.config(selection["config"])
    cameras = camera_records(audit, config["inputs"]["cameras"])
    records = image_records(audit, config["inputs"]["images"])
    views = []
    for image_id, image_name in zip(selection["image_ids"], selection["image_names"], strict=True):
        record = records[image_id]
        audit.require(record["name"] == image_name, f"ETH3D {image_id}: matching image name")
        camera = cameras[record["camera_id"]]
        image = audit.image("data/raw/eth3d/pipes/images/" + image_name)
        audit.require((image["width"], image["height"]) == (camera["width"], camera["height"]),
                      f"ETH3D {image_id}: actual dimensions match cameras.txt")
        audit.require(np.isfinite(record["quaternion_wxyz"] + record["translation_m"]).all(),
                      f"ETH3D {image_id}: finite extrinsic fields")
        fx, fy, cx, cy = camera["parameters"]
        source_k = [[fx, 0, cx], [0, fy, cy], [0, 0, 1]]
        internal_k = [[fx, 0, cx - 0.5], [0, fy, cy - 0.5], [0, 0, 1]]
        audit.require(np.allclose(source_k, config["camera"]["K_source"], rtol=0, atol=1e-10)
                      and np.allclose(internal_k, config["camera"]["K"], rtol=0, atol=1e-10),
                      f"ETH3D {image_id}: original/internal pixel conventions match config")
        views.append({**record, "image": image, "camera_model": camera["model"],
                      "K_source": source_k, "K_internal": internal_k})
    mlp_text = audit.text(config["inputs"]["scan_alignment"])
    mesh = ET.fromstring(mlp_text).find("./MeshGroup/MLMesh")
    audit.require(mesh is not None, "ETH3D scan mesh entry present")
    mlp_path = audit.path(config["inputs"]["scan_alignment"])
    mesh_path = (mlp_path.parent / mesh.attrib["filename"]).resolve()
    audit.require(mesh_path == audit.path(selection["point_cloud"]), "ETH3D MLP refers to selected scan")
    matrix = np.array(list(map(float, mesh.findtext("MLMatrix44").split()))).reshape((4, 4))
    audit.require(np.isfinite(matrix).all(), "ETH3D scan alignment metadata finite")
    cloud = audit.ply(selection["point_cloud"])
    return {
        "status": "passed", "view_count": len(views), "views": views, "point_cloud": cloud,
        "scan_alignment": {"path": config["inputs"]["scan_alignment"], "matrix_as_published": matrix.tolist(), "applied": False},
        "transform_chain": "scan-local -> MLP scan-to-world -> images.txt world-to-camera",
        "unit": "m", "calibration_geometry_validated": False,
    }


def audit_xyzibd(audit: Audit, selection: dict) -> dict:
    config = audit.config(selection["config"])
    rows = {
        row["frame_id"]: row for row in audit.index(selection["index"])
        if row["scene"] == selection["scene"] and row["sensor"] == selection["sensor"]
    }
    camera_data = audit.json(config["inputs"]["scene_camera"])
    gt_data = audit.json(config["inputs"]["scene_gt"])
    frames = []
    for frame_id in selection["frame_ids"]:
        row = rows[frame_id]
        key = row["camera_record_key"]
        record = camera_data[key]
        k = np.asarray(record["cam_K"]).reshape((3, 3))
        scale = float(record["depth_scale"]) / 1000
        audit.require(k.shape == (3, 3) and np.isfinite(k).all() and k[0, 0] > 0 and k[1, 1] > 0,
                      f"XYZ-IBD {frame_id}: finite intrinsics with positive focal lengths")
        audit.require(np.isfinite(scale) and scale > 0, f"XYZ-IBD {frame_id}: positive depth scale")
        image = audit.image(row["image_path"])
        depth = audit.image(row["depth_path"], depth=True, scale=scale)
        audit.require((image["width"], image["height"]) == (depth["width"], depth["height"]),
                      f"XYZ-IBD {frame_id}: image/depth dimensions agree")
        audit.require((depth["width"], depth["height"]) == (config["camera"]["width"], config["camera"]["height"]),
                      f"XYZ-IBD {frame_id}: dimensions match selected-sensor config")
        gray_signal = len(image["shape"]) == 2 or (
            image["mode"] == "RGB" and image.get("rgb_channels_identical") is True
        )
        audit.require(depth["dtype"] == "uint16" and gray_signal,
                      f"XYZ-IBD {frame_id}: gray signal and 16-bit depth",
                      f"image storage={image['mode']}; shape={image['shape']}; depth={depth['dtype']}")
        rotation = record.get("R_w2c", record.get("cam_R_w2c"))
        translation = record.get("t_w2c", record.get("cam_t_w2c"))
        audit.require(rotation is not None and len(rotation) == 9 and translation is not None and len(translation) == 3
                      and np.isfinite(rotation + translation).all(),
                      f"XYZ-IBD {frame_id}: published world-to-camera fields present")
        audit.require(key in gt_data, f"XYZ-IBD {frame_id}: annotation key present")
        if frame_id == config["dataset"]["frame_id"]:
            audit.require(np.allclose(k, config["camera"]["K"], rtol=0, atol=1e-10)
                          and abs(scale - config["camera"]["depth_to_m"]) < 1e-12,
                          "XYZ-IBD default frame calibration matches config")
        frames.append({
            "frame_id": frame_id, "camera_record_key": key, "image": image, "depth": depth,
            "K_source": k.tolist(), "depth_scale_mm_per_raw_unit": record["depth_scale"],
            "R_w2c_as_published": rotation, "t_w2c_raw_mm": translation,
            "translation_to_m": 0.001, "object_annotation_count": len(gt_data[key]),
        })
    return {
        "status": "passed", "subset": selection["subset"], "scene": selection["scene"],
        "sensor": selection["sensor"], "capture_type": "real_val", "frame_count": len(frames),
        "frames": frames, "pose_fields": ["R_w2c", "t_w2c"],
        "same_size_does_not_prove_pixel_registration": True, "cross_sensor_alignment_assumed": False,
        "gray_storage_note": "Selected gray PNGs may use RGB storage with identical planes; no conversion was written.",
        "calibration_geometry_validated": False,
    }


def update_log(audit: Audit, plan: dict, report: dict, audit_date: str, output_relative: str) -> None:
    path = audit.path("docs/data_log.csv")
    with path.open(encoding="utf-8-sig", newline="") as handle:
        reader = csv.DictReader(handle)
        fields = list(reader.fieldnames)
        rows = list(reader)
    extra_fields = [
        "minimal_sample_ids", "minimal_sample_count", "basic_read_status", "metadata_status",
        "audit_date", "read_audit_path", "license_name", "license_status", "license_checked_at",
        "acquired_at_status", "release_version_status", "local_archive_identity", "pending_fields",
    ]
    fields.extend(name for name in extra_fields if name not in fields)
    archive_rows = audit.index("data/manifests/archives.csv")
    for row in rows:
        dataset = row["dataset"]
        source = plan["source_records"][dataset]
        row.update({
            "license_name": source.get("license_name") or "unknown",
            "license_status": source["license_status"], "license_checked_at": source["checked_on"],
            "license_reference": source["license_reference"],
            "acquired_at_status": source["acquired_at_status"],
            "release_version_status": source["release_version_status"],
            "local_archive_identity": "; ".join(
                f"{entry['archive_path']} ({entry['archive_bytes']} bytes)"
                for entry in archive_rows if f"/{dataset}/" in entry["archive_path"]
            ) or "user-supplied extracted sample; selected-file SHA256 in read audit",
        })
        selected = dataset != "xyzibd" or row["sensor"] == plan["samples"]["xyzibd"]["sensor"]
        if selected:
            group = report["datasets"][dataset]
            selection = plan["samples"][dataset]
            ids = selection.get("frame_ids", selection.get("image_ids"))
            row.update({
                "minimal_sample_ids": ";".join(ids), "minimal_sample_count": len(ids),
                "basic_read_status": group["status"],
                "metadata_status": "selected_sample_fields_checked" if group["status"] == "passed" else "failed",
                "audit_date": audit_date, "read_audit_path": output_relative,
                "status": "minimal_read_metadata_checked" if group["status"] == "passed" else "minimal_read_failed",
            })
            if dataset == "xyzibd":
                row["scene"] = selection["scene"]
                row["frame_ids"] = ";".join(ids)
        else:
            row["basic_read_status"] = "not_selected_for_this_audit"
            row["metadata_status"] = "inventory_only"
        pending = ["original download date", "exact release revision"]
        if source["license_name"] is None:
            pending.append("exact Redwood sample upstream license")
        if dataset == "redwood":
            pending.append("trajectory direction deferred to multiview stage")
        row["pending_fields"] = "; ".join(pending)
    temporary = path.with_suffix(".csv.tmp")
    with temporary.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    temporary.replace(path)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, default=Path(__file__).resolve().parents[1] / "data/manifests/minimal_samples.yaml")
    parser.add_argument("--audit-date", default=datetime.now(timezone(timedelta(hours=8))).date().isoformat())
    args = parser.parse_args()
    manifest = args.manifest.resolve()
    plan = yaml.safe_load(manifest.read_text(encoding="utf-8-sig"))
    root = (manifest.parent / plan["project_root"]).resolve()
    audit = Audit(root)
    audit.fingerprint(audit.relative(manifest))
    audit.fingerprint(audit.relative(Path(__file__)))
    report = {
        "audit_date": args.audit_date, "scope": "selected minimal samples: raw decoding and metadata checks only",
        "environment": {"python": platform.python_version(), "executable": sys.executable,
                        "numpy": np.__version__, "Pillow": PIL.__version__, "PyYAML": yaml.__version__},
        "manifest": audit.relative(manifest), "datasets": {},
        "project_readers_executed": False, "unit_tests_executed": False,
        "geometric_algorithms_executed": False, "raw_files_modified": False,
        "sources": plan["source_records"],
    }
    for name, function in (("redwood", audit_redwood), ("eth3d", audit_eth3d), ("xyzibd", audit_xyzibd)):
        print(f"Reading selected {name} files...", flush=True)
        start = len(audit.checks)
        try:
            result = function(audit, plan["samples"][name])
        except Exception as error:
            result = {"status": "failed", "error_type": type(error).__name__, "error": str(error)}
        result["checks"] = audit.checks[start:]
        report["datasets"][name] = result
        print(f"{name}: {result['status']}", flush=True)
    report["input_fingerprints"] = list(audit.fingerprints.values())
    report["overall_basic_read_status"] = (
        "passed" if all(group["status"] == "passed" for group in report["datasets"].values()) else "failed"
    )
    output_relative = "data/manifests/minimal_read_audit.json"
    output = audit.path(output_relative)
    temporary = output.with_suffix(".json.tmp")
    temporary.write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    temporary.replace(output)
    update_log(audit, plan, report, args.audit_date, output_relative)
    print(json.dumps({
        "overall_basic_read_status": report["overall_basic_read_status"],
        "report": str(output), "log": str(audit.path("docs/data_log.csv")),
        "datasets": {name: {key: group.get(key) for key in ("status", "frame_count", "view_count", "error") if key in group}
                     for name, group in report["datasets"].items()},
    }, ensure_ascii=False, indent=2))
    return 0 if report["overall_basic_read_status"] == "passed" else 1


if __name__ == "__main__":
    raise SystemExit(main())
