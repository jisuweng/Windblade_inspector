#!/usr/bin/env python3
"""Focused tests for the pure BladeGeometry model and ROS adapter."""

import unittest

import rospy
from wtb_perception.msg import BladeBBox

from wtb_perception.blade_bbox_conversion import (
    blade_bbox_msg_to_geometry,
    geometry_to_blade_bbox_msg,
)
from wtb_perception.blade_geometry import BladeGeometry


class BladeGeometryConversionTest(unittest.TestCase):
    def representative_message(self):
        msg = BladeBBox()
        msg.header.frame_id = "map"
        msg.header.stamp = rospy.Time(secs=17, nsecs=230)
        msg.blade_id = 2
        msg.origin.x, msg.origin.y, msg.origin.z = 1.25, -2.5, 3.75
        msg.e_long.x, msg.e_long.y, msg.e_long.z = -1.0, 0.0, 0.0
        msg.e_width.x, msg.e_width.y, msg.e_width.z = 0.0, 0.0, -1.0
        msg.e_thickness.x, msg.e_thickness.y, msg.e_thickness.z = 0.0, 1.0, 0.0
        values = {
            "s_min": -4.0, "s_max": 9.5,
            "blade_width_min": -0.4, "blade_width_max": 0.8,
            "blade_thickness_min": -0.2, "blade_thickness_max": 0.6,
            "flight_width_min": -1.4, "flight_width_max": 1.8,
            "flight_thickness_min": -1.2, "flight_thickness_max": 1.6,
        }
        for name, value in values.items():
            setattr(msg, name, value)
        msg.valid, msg.stable, msg.frozen = True, False, True
        msg.status = "FINISHED|YELLOW_ALIGNED_FINAL"
        msg.last_cloud_stamp = rospy.Time(secs=15, nsecs=7)
        msg.last_extension_stamp = rospy.Time(secs=16, nsecs=8)
        return msg

    def test_construction(self):
        geometry = BladeGeometry(
            blade_id=1, frame_id="map", stamp=(1, 2),
            origin=(0.0, 0.0, 0.0), u_span=(1.0, 0.0, 0.0),
            u_chord=(0.0, 1.0, 0.0), u_normal=(0.0, 0.0, 1.0),
            s_min=0.0, s_max=1.0,
            blade_width_min=-1.0, blade_width_max=1.0,
            blade_thickness_min=-1.0, blade_thickness_max=1.0,
            flight_width_min=-2.0, flight_width_max=2.0,
            flight_thickness_min=-2.0, flight_thickness_max=2.0,
            valid=True, stable=True, frozen=False, status="BUILDING")
        self.assertEqual(geometry.u_span, (1.0, 0.0, 0.0))

    def test_message_to_geometry_preserves_contract(self):
        msg = self.representative_message()
        geometry = blade_bbox_msg_to_geometry(msg)
        self.assertEqual(geometry.frame_id, "map")
        self.assertEqual(geometry.stamp, (17, 230))
        self.assertEqual(geometry.u_span, (-1.0, 0.0, 0.0))
        self.assertEqual(geometry.u_chord, (0.0, 0.0, -1.0))
        self.assertEqual(geometry.u_normal, (0.0, 1.0, 0.0))
        self.assertEqual(geometry.flight_thickness_max, 1.6)
        self.assertEqual(geometry.last_extension_stamp, (16, 8))

    def test_both_round_trips_preserve_semantics(self):
        original = self.representative_message()
        round_trip = geometry_to_blade_bbox_msg(
            blade_bbox_msg_to_geometry(original))
        self.assertEqual(round_trip, original)

        geometry = blade_bbox_msg_to_geometry(original)
        restored = blade_bbox_msg_to_geometry(
            geometry_to_blade_bbox_msg(geometry))
        self.assertEqual(restored, geometry)


if __name__ == "__main__":
    unittest.main()
