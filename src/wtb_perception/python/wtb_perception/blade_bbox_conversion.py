"""Explicit conversion between the ROS BladeBBox transport and core geometry."""

from .blade_geometry import BladeGeometry


def _time_to_tuple(value):
    if value is None:
        return None
    return (int(value.secs), int(value.nsecs))


def _tuple_to_time(value, time_type):
    if value is None:
        return time_type()
    return time_type(secs=int(value[0]), nsecs=int(value[1]))


def _vector_to_tuple(value):
    return (float(value.x), float(value.y), float(value.z))


def _tuple_to_vector(value, vector_type):
    return vector_type(x=float(value[0]), y=float(value[1]), z=float(value[2]))


def blade_bbox_msg_to_geometry(msg):
    """Copy every active BladeBBox geometry/status field without correction."""
    return BladeGeometry(
        blade_id=int(msg.blade_id),
        frame_id=str(msg.header.frame_id),
        stamp=_time_to_tuple(msg.header.stamp),
        origin=_vector_to_tuple(msg.origin),
        u_span=_vector_to_tuple(msg.e_long),
        u_chord=_vector_to_tuple(msg.e_width),
        u_normal=_vector_to_tuple(msg.e_thickness),
        s_min=float(msg.s_min),
        s_max=float(msg.s_max),
        blade_width_min=float(msg.blade_width_min),
        blade_width_max=float(msg.blade_width_max),
        blade_thickness_min=float(msg.blade_thickness_min),
        blade_thickness_max=float(msg.blade_thickness_max),
        flight_width_min=float(msg.flight_width_min),
        flight_width_max=float(msg.flight_width_max),
        flight_thickness_min=float(msg.flight_thickness_min),
        flight_thickness_max=float(msg.flight_thickness_max),
        valid=bool(msg.valid),
        stable=bool(msg.stable),
        frozen=bool(msg.frozen),
        status=str(msg.status),
        last_cloud_stamp=_time_to_tuple(msg.last_cloud_stamp),
        last_extension_stamp=_time_to_tuple(msg.last_extension_stamp),
    )


def geometry_to_blade_bbox_msg(geometry, message_type=None):
    """Create a BladeBBox message from geometry, preserving named axes/signs."""
    if message_type is None:
        from wtb_perception.msg import BladeBBox as message_type
    from geometry_msgs.msg import Point, Vector3
    from std_msgs.msg import Header
    import rospy

    msg = message_type()
    msg.header = Header(
        stamp=_tuple_to_time(geometry.stamp, rospy.Time),
        frame_id=str(geometry.frame_id))
    msg.blade_id = int(geometry.blade_id)
    msg.origin = _tuple_to_vector(geometry.origin, Point)
    msg.e_long = _tuple_to_vector(geometry.u_span, Vector3)
    msg.e_width = _tuple_to_vector(geometry.u_chord, Vector3)
    msg.e_thickness = _tuple_to_vector(geometry.u_normal, Vector3)
    for name in (
            "s_min", "s_max", "blade_width_min", "blade_width_max",
            "blade_thickness_min", "blade_thickness_max",
            "flight_width_min", "flight_width_max",
            "flight_thickness_min", "flight_thickness_max"):
        setattr(msg, name, float(getattr(geometry, name)))
    msg.valid = bool(geometry.valid)
    msg.stable = bool(geometry.stable)
    msg.frozen = bool(geometry.frozen)
    msg.status = str(geometry.status)
    msg.last_cloud_stamp = _tuple_to_time(geometry.last_cloud_stamp, rospy.Time)
    msg.last_extension_stamp = _tuple_to_time(
        geometry.last_extension_stamp, rospy.Time)
    return msg
