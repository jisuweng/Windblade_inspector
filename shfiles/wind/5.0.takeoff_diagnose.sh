#!/bin/bash
gnome-terminal --window \
    --title="takeoff diagnose" --command "bash -c 'source /opt/ros/noetic/setup.bash; source ~/catkin_ws/devel/setup.bash 2>/dev/null || true; source ~/WTBinspector_ws/devel/setup.bash 2>/dev/null || true; cd ~/WTBinspector_ws; python3 scripts/diagnose_takeoff_state.py --ns iris_0 --sample 5; exec bash'"
