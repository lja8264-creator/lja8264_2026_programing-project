"""Polygon geometry, parking lot map representation, and continuous collision detection for parking_v18."""
from parking_v18.geometry.collision import (
    CollisionVerdict,
    TargetBayCollisionScene,
    ViolationType,
    interpolate_sweep_poses,
    rotational_arc_bulge_bound,
)
from parking_v18.geometry.lot_map import (
    ForbiddenZone,
    ObstacleSpec,
    ParkingBay,
    ParkingLotLayout,
    make_three_bay_test_lot,
)
from parking_v18.geometry.reference_numpy import PureNumpyReferenceChecker

__all__ = [
    "CollisionVerdict",
    "ForbiddenZone",
    "ObstacleSpec",
    "ParkingBay",
    "ParkingLotLayout",
    "PureNumpyReferenceChecker",
    "TargetBayCollisionScene",
    "ViolationType",
    "interpolate_sweep_poses",
    "make_three_bay_test_lot",
    "rotational_arc_bulge_bound",
]
