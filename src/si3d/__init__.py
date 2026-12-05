"""SI3D: Spatial Intelligence 3D Geometry Toolkit.

Importing this package never downloads data, opens windows, or runs experiments.
"""

__version__ = "0.1.0.dev0"

from .core.models import SCHEMA_VERSION, CameraIntrinsics, DataSource, RigidTransform, SpatialData

__all__ = ["SCHEMA_VERSION", "CameraIntrinsics", "DataSource", "RigidTransform", "SpatialData", "__version__"]
