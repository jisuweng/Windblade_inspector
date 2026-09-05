# wtb_pointcloud_mapping

`wtb_pointcloud_mapping` implements the WTBInspector-style point cloud mapping layer for a Gazebo/Livox/PX4 workflow. It transforms each raw scan with ground-truth odometry and maintains a sparse 3D log-odds occupancy grid.

The launch file starts `initial_pose_frame_node` by default. It captures the
first position from logical input `odom`, defines that position as
the origin of the inspection `map` frame, publishes rebased odometry on
`/wtb/odom`, and broadcasts `world -> map -> iris_0/base_link`. Only translation
is rebased; the `map` axes remain aligned with Gazebo `world`.
The wind-generator model intentionally uses its own TF root
`wind_generator_world`, so the UAV/global `world` frame remains the only frame
named `world`.

This package is not LiDAR-SLAM. It does not implement ICP, NDT, LOAM, FAST-LIO, loop closure, or pose correction. The mapper consumes the derived `/wtb/odom` transform `T_map_body`.

## Structure

The mapping package is split into a small ROS adapter and reusable mapping
modules:

```text
include/wtb_pointcloud_mapping/mapping_config.h
src/mapping_config.cpp
  Loads YAML/ROS parameters into typed config structs.

include/wtb_pointcloud_mapping/ros_conversions.h
src/ros_conversions.cpp
  Converts Livox CustomMsg, Odometry, Eigen transforms, and PointCloud2.

include/wtb_pointcloud_mapping/mapping_pipeline.h
src/mapping_pipeline.cpp
  Transforms each LiDAR scan into the map frame and updates occupancy data.

include/wtb_pointcloud_mapping/occupancy_grid_3d.h
src/occupancy_grid_3d.cpp
  Sparse 3D log-odds voxel grid and ray-casting updates.

include/wtb_pointcloud_mapping/wtb_mapping_node.h
src/wtb_mapping_node.cpp
  ROS subscriptions, TF lookup, publishers, and debug output only.
```

`CMakeLists.txt` builds the reusable `wtb_mapping_core` library first, then links
the `wtb_mapping_node` executable against it.

## Build

```bash
cd ~/catkin_ws/src
# Put wtb_pointcloud_mapping here.
cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

In this checkout the package is already under `WTBinspector_ws/src`, so the local build command is:

```bash
cd /home/byz/WTBinspector_ws
catkin build wtb_pointcloud_mapping
source devel/setup.bash
```

This workspace vendors a `livox_laser_simulation` package that defines `CustomMsg.msg` and `CustomPoint.msg`, so `source devel/setup.bash` from `WTBinspector_ws` is enough.

## Launch

Start mapping with the downstream inspection RViz displays:

```bash
roslaunch wtb_pointcloud_mapping wtb_inspection.launch mapping_config:="$(rospack find wtb_inspection)/config/inspection.yaml" odom_topic:=/iris_0/mavros/vision_odom/odom lidar_topic:=/livox/lidar
```

This is the package's canonical launch command. It starts
`initial_pose_frame_node`, `wtb_mapping_node`, and the downstream inspection
RViz configuration by default. To run the mapper without RViz:

```bash
roslaunch wtb_pointcloud_mapping wtb_inspection.launch mapping_config:="$(rospack find wtb_inspection)/config/inspection.yaml" odom_topic:=/iris_0/mavros/vision_odom/odom lidar_topic:=/livox/lidar use_rviz:=false
```

The production entry `wtb_inspection/launch/inspection.launch` owns the external
`odom_topic`, `lidar_topic`, `vehicle_pose_topic`, and `vehicle_state_topic`
bindings. Its simulation defaults remain `/iris_0/mavros/vision_odom/odom`,
`/livox/lidar`, `/iris_0/mavros/local_position/pose`, and `/iris_0/mavros/state`.
Real-hardware bindings are not yet known and must be supplied explicitly.

The mapper has a single raw point-cloud subscription: logical `lidar`, bound
by a node-local remap to `lidar_topic` (`livox_laser_simulation/CustomMsg`). The mapping launch file does not start any LiDAR filter node
and the mapping pipeline does not apply range/FOV/Z filtering to the input cloud.

## Inputs

Check the input topics:

```bash
rostopic info /livox/lidar
rostopic info /livox/lidar_filtered
rostopic info /iris_0/mavros/vision_odom/odom
```

Check the Livox simulation message fields:

```bash
rosmsg show livox_laser_simulation/CustomMsg
rosmsg show livox_laser_simulation/CustomPoint
```

The expected `CustomPoint` fields are `x`, `y`, `z`, and `reflectivity`. If your message uses a different intensity field, update `convertLivoxCustomMsgToPCL()` in `src/wtb_mapping_node.cpp`.

Check the odometry frame semantics:

```bash
rostopic echo -n 1 /iris_0/mavros/vision_odom/odom/header
rostopic echo -n 1 /iris_0/mavros/vision_odom/odom/child_frame_id
```

The implementation treats `odom.pose.pose` as the UAV body pose in `map`, i.e. `T_map_body`.

## Outputs

The node publishes:

```text
/wtb/current_cloud_world  sensor_msgs/PointCloud2
/wtb/occupied_cloud       sensor_msgs/PointCloud2
/wtb/free_cloud           sensor_msgs/PointCloud2, enabled by debug/publish_free_cloud
/wtb/uav_path             nav_msgs/Path
/wtb/map_debug_info       std_msgs/String
```

All output point clouds use `header.frame_id = world_frame`, which defaults to `map`.

## RViz

The launch file opens RViz automatically with the workspace-level
`../../rviz/wtb_inspection.rviz`. To open the same configuration manually:

```bash
rviz -d "$(rospack find wtb_pointcloud_mapping)/../../rviz/wtb_inspection.rviz"
```

The configuration uses `map` as its fixed frame and groups displays by the
inspection stage.

Enable `/wtb/free_cloud` only when needed, because free voxels can be much denser than occupied voxels.

## Parameters

Production mapping parameters are in
`wtb_inspection/config/inspection.yaml` and retain their root-level ROS paths.

Important parameters:

```text
input/cloud_topic
input/odom_topic
input/world_frame
input/body_frame
input/lidar_frame
initial_pose_frame/input_odom_topic
initial_pose_frame/output_odom_topic
sync/max_time_diff
sync/strict_time_sync
extrinsic/lidar_to_body_xyz
extrinsic/lidar_to_body_rpy
occupancy_grid/resolution
occupancy_grid/max_ray_length
occupancy_grid/window_radius_xy
occupancy_grid/window_below
occupancy_grid/window_above
path/topic
path/min_distance
path/max_points
debug/publish_free_cloud
```

`window_radius_xy`, `window_below`, and `window_above` form a sensor-centered
sliding window (metres). A value of `0` leaves that direction unbounded. The
occupancy-grid window removes old log-odds voxels from storage.

`extrinsic/lidar_to_body_xyz` and `extrinsic/lidar_to_body_rpy` define `T_body_lidar`, so they transform a point from LiDAR coordinates into body coordinates. RPY is in radians and uses yaw-pitch-roll composition:

```text
R = Rz(yaw) * Ry(pitch) * Rx(roll)
```

If `input/use_tf` is `true`, the node looks up `T_body_lidar` from TF using `lookupTransform(body_frame, lidar_frame, stamp)`. The default is `false`, so the YAML extrinsic is used.

## Debugging

Start with:

```bash
rostopic echo /wtb/map_debug_info
```

The debug string includes current LiDAR points, current world points, total occupancy voxels, occupied voxels, cloud-odom time difference, and processing time.

If the stitched cloud is doubled, thick, stretched, or tilted, check these first:

```text
LiDAR-to-body extrinsic direction and units
odom pose really means T_map_body
LiDAR point coordinates are in the expected lidar_frame
cloud and odom timestamps
RPY values are radians
world_frame is map in RViz
```

The first quick validation can use zero extrinsic. If the LiDAR is visibly offset or rotated relative to the UAV body, update `lidar_to_body_xyz` and `lidar_to_body_rpy`.

For the bundled `iris_mid360` simulation, Mid360 is mounted forward with a 22.5 degree pitch. The canonical `inspection.yaml` therefore uses the SDF pose `x=0.07 m`, `z=0.072 m`, `pitch=0.3925 rad` for `T_body_lidar`.
