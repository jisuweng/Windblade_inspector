#!/bin/bash
gnome-terminal --window \
    --title="direct mavros takeoff 2m" --command "bash -c 'source /opt/ros/noetic/setup.bash; source ~/catkin_ws/devel/setup.bash 2>/dev/null || true; source ~/WTBinspector_ws/devel/setup.bash 2>/dev/null || true; cd ~/WTBinspector_ws; python3 scripts/direct_mavros_takeoff.py --ns iris_0 --height 2.0; exec bash'"
