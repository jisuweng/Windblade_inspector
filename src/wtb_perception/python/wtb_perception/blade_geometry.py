"""ROS-independent blade geometry data model.

Axis and boundary values are transported from ``wtb_perception/BladeBBox`` as-is.
The active perception pipeline currently supplies normalized, named axes; this
model deliberately does not recompute or validate that invariant.
"""

from dataclasses import dataclass
from typing import Optional, Tuple


Vector3 = Tuple[float, float, float]
TimeValue = Optional[Tuple[int, int]]


@dataclass
class BladeGeometry:
    """Complete geometry state consumed by the active blade path logic."""

    blade_id: int
    frame_id: str
    stamp: TimeValue
    origin: Vector3
    u_span: Vector3
    u_chord: Vector3
    u_normal: Vector3
    s_min: float
    s_max: float
    blade_width_min: float
    blade_width_max: float
    blade_thickness_min: float
    blade_thickness_max: float
    flight_width_min: float
    flight_width_max: float
    flight_thickness_min: float
    flight_thickness_max: float
    valid: bool
    stable: bool
    frozen: bool
    status: str
    last_cloud_stamp: TimeValue = None
    last_extension_stamp: TimeValue = None
