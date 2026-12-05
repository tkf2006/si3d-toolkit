"""Dataset adapters. All loading is explicit and local-only."""

from .api import load_spatial_data, load_redwood, load_eth3d, load_xyzibd

__all__ = ["load_spatial_data", "load_redwood", "load_eth3d", "load_xyzibd"]
