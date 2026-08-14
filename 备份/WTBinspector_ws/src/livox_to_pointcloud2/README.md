# livox_to_pointcloud2

ROS1 node that subscribes to `livox_laser_simulation/CustomMsg`, applies the
Livox FOV/range crop, and publishes one output topic:

- `/livox/lidar_filtered`: cropped cloud as `livox_laser_simulation/CustomMsg`.

The default crop tests points in a body-aligned filter frame using the bundled
`iris_mid360` LiDAR mount pose (`x=0.07`, `z=0.072`, `pitch=0.3925`). This
keeps the crop region aligned with the UAV body instead of the tilted LiDAR.
The Livox CustomMsg output keeps the cropped point coordinates in the input
LiDAR frame for downstream consumers that still apply their own extrinsic.

## Build and run

```bash
cd ~/WTBinspector_ws
catkin build livox_to_pointcloud2
source devel/setup.bash
roslaunch livox_to_pointcloud2 livox_to_pointcloud2.launch
```

The Livox output preserves `CustomPoint` fields and message metadata.

## Parameters

| Parameter | Default | Meaning |
| --- | --- | --- |
| `input_topic` | `/livox/lidar` | `livox_laser_simulation/CustomMsg` input |
| `cropped_topic` | `/livox/lidar_filtered` | Cropped Livox CustomMsg |
| `horizontal_fov_deg` | `80.0` | Total horizontal FOV, i.e. +/-40 degrees |
| `vertical_fov_deg` | `80.0` | Total vertical FOV, used only when `use_vertical_fov=true` |
| `vertical_min_angle_deg`, `vertical_max_angle_deg` | unset | Asymmetric elevation limits in degrees; positive points toward filter-frame `+Z`. When unset, the limits remain compatible with `vertical_fov_deg` as symmetric `+/- FOV/2`. The launch file sets `-7`, `52` for Mid-360. |
| `use_vertical_fov` | `false` | Apply `vertical_fov_deg`; default keeps only horizontal sector + z/range crop |
| `min_range` | `0.0` | Minimum range in metres |
| `max_range` | `70.0` | Maximum range in metres; points farther than this are removed. Non-positive disables the upper limit. |
| `use_3d_range` | `false` | Use 3D range instead of horizontal XY range |
| `z_min`, `z_max` | `-1.0`, very wide | Height limits in the filter frame; the default `z_min` removes ground points more than 1 m below the sensor/body-aligned frame. |
| `x_min` | very negative | Minimum forward coordinate in the filter frame |
| `y_abs` | `-1.0` | Optional lateral half-width; non-positive disables it |
| `filter_frame_*` | `0.07, 0, 0.072, 0, 0.3925, 0` | `T_filter_lidar` used only for crop decisions |
| `output_frame_id` | empty | Empty preserves the input frame |
| `queue_size` | `10` | Subscriber and publisher queue depth |

The mapper consumes `/livox/lidar_filtered`, which stays in Livox CustomMsg format.
