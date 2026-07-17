# wtb_control_point_generator

This package generates tower geometry and inspection control points from ROS
topics. It does not link against or include code from the mapping package.

Inputs:

```text
/wtb/current_cloud_world  sensor_msgs/PointCloud2
/wtb/odom                 nav_msgs/Odometry
```

The default outputs remain under `/wtb/tower_detector/*` for compatibility with
the existing flight and point-cloud processing scripts. Use
`wtb_inspection_bringup/wtb_inspection.launch` to run this module by itself or
together with mapping.
