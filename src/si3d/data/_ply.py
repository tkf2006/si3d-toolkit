"""Scalar-property PLY reader for the selected laser scans; no Open3D conversion."""

from __future__ import annotations

from pathlib import Path

import numpy as np

from ._common import require
from ..core.errors import DataValidationError

_TYPES = {
    "char": "i1", "int8": "i1", "uchar": "u1", "uint8": "u1",
    "short": "i2", "int16": "i2", "ushort": "u2", "uint16": "u2",
    "int": "i4", "int32": "i4", "uint": "u4", "uint32": "u4",
    "float": "f4", "float32": "f4", "double": "f8", "float64": "f8",
}


def read_ply(path: Path) -> tuple[np.ndarray, np.ndarray | None, np.ndarray | None, dict]:
    """Read all vertices, preserving XYZ precision and optional RGB/intensity.

    Supports ASCII and binary little/big-endian scalar elements. List properties
    (e.g. meshes) are explicitly rejected; this is a scan adapter, not a mesh API.
    """
    try:
        with path.open("rb") as handle:
            require(handle.readline().strip() == b"ply", f"Not a PLY file: {path}")
            elements, encoding = [], None
            for _ in range(10000):
                line = handle.readline()
                require(bool(line), f"Truncated PLY header: {path}")
                parts = line.decode("ascii").split()
                if not parts or parts[0] in ("comment", "obj_info"):
                    continue
                if parts[0] == "format":
                    require(len(parts) == 3 and parts[2] == "1.0", f"Unsupported PLY version: {path}")
                    encoding = parts[1]
                elif parts[0] == "element":
                    require(len(parts) == 3 and int(parts[2]) >= 0, f"Invalid PLY element: {path}")
                    elements.append({"name": parts[1], "count": int(parts[2]), "properties": []})
                elif parts[0] == "property":
                    require(bool(elements) and len(parts) == 3 and parts[1] in _TYPES,
                            f"Unsupported PLY property (scalar scan properties required): {line!r}")
                    elements[-1]["properties"].append((parts[2], _TYPES[parts[1]]))
                elif parts[0] == "end_header":
                    break
            else:
                raise DataValidationError(f"PLY header too long: {path}")
            offset = handle.tell()
            require(encoding in ("ascii", "binary_little_endian", "binary_big_endian"), f"Unsupported PLY format: {encoding}")
            require(sum(element["name"] == "vertex" for element in elements) == 1, f"Expected one vertex element: {path}")
            endian = ">" if encoding == "binary_big_endian" else "<"
            dtypes = [np.dtype([(name, endian + code) for name, code in element["properties"]]) for element in elements]
            if encoding != "ascii":
                expected = offset + sum(element["count"] * dtype.itemsize for element, dtype in zip(elements, dtypes))
                require(path.stat().st_size == expected, f"PLY payload size does not match header: {path}")
            records = None
            for element, dtype in zip(elements, dtypes):
                count = element["count"]
                if element["name"] == "vertex":
                    if count == 0:
                        records = np.empty(0, dtype=dtype)
                    elif encoding == "ascii":
                        records = np.loadtxt(handle, dtype=dtype, max_rows=count, ndmin=1)
                        require(len(records) == count, f"Truncated ASCII PLY: {path}")
                    else:
                        records = np.memmap(path, dtype=dtype, mode="r", offset=offset, shape=(count,))
                    break
                if encoding == "ascii":
                    for _ in range(count):
                        require(bool(handle.readline()), f"Truncated ASCII PLY: {path}")
                else:
                    offset += count * dtype.itemsize
            require(records is not None, f"No PLY vertices: {path}")
            names = records.dtype.names
            require(all(name in names for name in ("x", "y", "z")), f"PLY has no XYZ properties: {path}")
            points = np.column_stack([records[name] for name in ("x", "y", "z")])
            colors = None
            color_names = ("red", "green", "blue")
            present = [name in names for name in color_names]
            require(all(present) or not any(present), f"Partial RGB properties in PLY: {path}")
            if all(present):
                require(all(records.dtype[name] == np.dtype("uint8") for name in color_names),
                        f"PLY RGB must be uint8; unsupported encoding is not silently rescaled: {path}")
                colors = np.empty((len(records), 3), dtype=np.float32)
                for index, name in enumerate(color_names):
                    colors[:, index] = records[name]
                colors /= 255.0
            intensity = np.array(records["intensity"]) if "intensity" in names else None
            info = {
                "format": encoding, "vertex_count": len(points), "source_xyz_dtype": str(points.dtype),
                "source_color_encoding": "uint8 RGB" if colors is not None else None,
                "vertex_properties": list(names), "ignored_elements": [e["name"] for e in elements if e["name"] != "vertex"],
                "all_vertices_loaded": True, "subsampling_applied": False,
            }
            return points, colors, intensity, info
    except (OSError, ValueError, UnicodeError, IndexError) as exc:
        if isinstance(exc, DataValidationError):
            raise
        raise DataValidationError(f"Cannot parse PLY {path}: {exc}") from exc
