"""Resolve ETH3D's explicit local-scan/world/image calibration chain."""

from copy import deepcopy

from ..core.errors import DataValidationError
from ..core.models import RigidTransform, SpatialData


def eth3d_camera_chain(data: SpatialData) -> tuple[RigidTransform, ...]:
    """Return applied-in-order steps without changing any coordinates.

    scan_local input: scan -> world -> image camera.
    world input: world -> image camera, with no second scan alignment.
    Calibration availability in data.transforms never means it was executed.
    """
    data.validate()
    if data.source.dataset != "eth3d" or data.points is None:
        raise DataValidationError("An ETH3D point cloud is required.")
    space = data.metadata.get("point_cloud_coordinate_space")
    world, camera = data.metadata.get("world_frame"), data.metadata.get("image_frame")
    if not isinstance(world, str) or not isinstance(camera, str) or world == camera:
        raise DataValidationError("ETH3D requires distinct world_frame and image_frame metadata.")
    if data.metadata.get("extrinsic_direction") != "world_to_camera":
        raise DataValidationError("ETH3D image extrinsics must be world_to_camera.")
    if data.metadata.get("quaternion_order") != ["qw", "qx", "qy", "qz"]:
        raise DataValidationError("ETH3D camera quaternions must use qw,qx,qy,qz order.")

    if space == "scan_local":
        scan = data.metadata.get("scan_frame")
        if scan != data.coordinate_frame or scan in (world, camera) or data.metadata.get("scan_alignment_applied") is not False:
            raise DataValidationError("Local scan frame/alignment state is inconsistent.")
        edges = [(scan, world), (world, camera)]
    elif space == "world":
        if data.coordinate_frame != world or data.metadata.get("scan_alignment_applied") is not True:
            raise DataValidationError("Already-global cloud frame/alignment state is inconsistent.")
        edges = [(world, camera)]
    else:
        raise DataValidationError("Declare point_cloud_coordinate_space as scan_local or world.")

    chain = []
    for source, target in edges:
        matches = [t for t in data.transforms if t.source_frame == source and t.target_frame == target]
        if len(matches) != 1:
            raise DataValidationError(f"Expected exactly one calibration {target}_from_{source}; found {len(matches)}.")
        matches[0].validate()
        chain.append(deepcopy(matches[0]))
    return tuple(chain)
