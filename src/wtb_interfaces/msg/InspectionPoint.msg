std_msgs/Header header
string path_id
string face_id
uint32 point_index
geometry_msgs/Point flight_point
# observation_point是无人机机头/相机朝向目标，不是位置目标。
geometry_msgs/Point observation_point
# 兼容工程原有“control point”命名；当前值与observation_point完全相同。
geometry_msgs/Point control_point
float64 progress_s
