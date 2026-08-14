#!/bin/bash
gnome-terminal --window --title="风机指定停机角度" --command "bash -c 'source ~/WTBinspector_ws/devel/setup.bash; python3 ~/WTBinspector_ws/scripts/仿真环境启动/fan_stop_angle.py; exec bash'"
