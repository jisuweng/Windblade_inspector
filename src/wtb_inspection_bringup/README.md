# wtb_inspection_bringup

One launch file composes the mapping and control-point modules without nested
launch includes.

```bash
# Both modules (default)
roslaunch wtb_inspection_bringup wtb_inspection.launch

# Mapping only
roslaunch wtb_inspection_bringup wtb_inspection.launch use_control_point:=false

# Control-point generation only; input topics must already exist
roslaunch wtb_inspection_bringup wtb_inspection.launch use_mapping:=false

# No RViz
roslaunch wtb_inspection_bringup wtb_inspection.launch use_rviz:=false
```
