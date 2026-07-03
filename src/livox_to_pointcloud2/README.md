# livox_to_pointcloud2

ROS1 node that subscribes to `livox_laser_simulation/CustomMsg`, applies the
Livox FOV/range crop, and publishes map-frame PointCloud2 debug topics:

- `/livox/lidar_filtered`: cropped cloud as `livox_laser_simulation/CustomMsg`.
- `/livox/lidar_pcl2`: uncropped input cloud as `sensor_msgs/PointCloud2`, transformed into `map`.
- `/livox/debug/lidar_filtered_pcl2`: cropped cloud as `sensor_msgs/PointCloud2`, transformed into `map`.

The default crop tests points in a body-aligned filter frame using the bundled
`iris_mid360` LiDAR mount pose (`x=0.07`, `z=0.072`, `pitch=0.3925`). This
keeps the crop region aligned with the UAV body instead of the tilted LiDAR.
The Livox CustomMsg output keeps the cropped point coordinates in the input
LiDAR frame for downstream consumers that still apply their own extrinsic. The
PointCloud2 outputs subscribe to odometry and write true `map` coordinates into
the `x/y/z` fields.

## Build and run

```bash
cd ~/WTBinspector_ws
catkin build livox_to_pointcloud2
source devel/setup.bash
roslaunch livox_to_pointcloud2 livox_to_pointcloud2.launch
```

The PointCloud2 outputs use fields `x`, `y`, `z` (`FLOAT32`), `t` (`UINT32`),
`intensity` (`FLOAT32`), `tag` (`UINT8`), and `line` (`UINT8`). The Livox output
preserves `CustomPoint` fields and message metadata.

## Parameters

| Parameter | Default | Meaning |
| --- | --- | --- |
| `input_topic` | `/livox/lidar` | `livox_laser_simulation/CustomMsg` input |
| `cropped_topic` | `/livox/lidar_filtered` | Cropped Livox CustomMsg |
| `map_pcl2_topic` | `/livox/lidar_pcl2` | Uncropped PointCloud2 transformed into `map` |
| `debug_pcl2_topic` | `/livox/debug/lidar_filtered_pcl2` | Cropped PointCloud2 transformed into `map` |
| `odom_topic` | `/wtb/odom` | Odometry used for `map` PointCloud2 outputs |
| `map_frame_id` | `map` | Frame id for map PointCloud2 outputs |
| `publish_debug_pcl2` | `true` | Publish `debug_pcl2_topic` |
| `publish_map_pcl2` | `true` | Publish `map_pcl2_topic` |
| `horizontal_fov_deg` | `80.0` | Total horizontal FOV, i.e. +/-40 degrees |
| `vertical_fov_deg` | `80.0` | Total vertical FOV, used only when `use_vertical_fov=true` |
| `use_vertical_fov` | `false` | Apply `vertical_fov_deg`; default keeps only horizontal sector + z/range crop |
| `min_range` | `0.0` | Minimum range in metres |
| `max_range` | `-1.0` | Maximum range in metres; non-positive disables the upper limit |
| `use_3d_range` | `false` | Use 3D range instead of horizontal XY range |
| `z_min`, `z_max` | very wide | Height limits in the filter frame |
| `x_min` | very negative | Minimum forward coordinate in the filter frame |
| `y_abs` | `-1.0` | Optional lateral half-width; non-positive disables it |
| `filter_frame_*` | `0.07, 0, 0.072, 0, 0.3925, 0` | `T_filter_lidar` used only for crop decisions |
| `lidar_to_body_*` | `0.07, 0, 0.072, 0, 0.3925, 0` | `T_body_lidar` used for map PointCloud2 outputs |
| `output_frame_id` | empty | Empty preserves the input frame |
| `queue_size` | `10` | Subscriber and publisher queue depth |

## RViz

RViz can display `/livox/lidar_pcl2` for the full map-frame cloud and
`/livox/debug/lidar_filtered_pcl2` for the cropped map-frame cloud. The mapper
can still consume `/livox/lidar_filtered`, which stays in Livox CustomMsg format.
