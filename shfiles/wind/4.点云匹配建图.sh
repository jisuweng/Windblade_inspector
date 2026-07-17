#!/bin/bash

gnome-terminal --window --title="WTB建图与控制点" --command "bash -c 'source ~/WTBinspector_ws/devel/setup.bash;
      roslaunch wtb_inspection_bringup wtb_inspection.launch; exec bash'"
