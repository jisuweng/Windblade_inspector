#!/bin/bash

gnome-terminal --window --title="WTB建图" --command "bash -c 'source ~/WTBinspector_ws/devel/setup.bash;
      roslaunch wtb_pointcloud_mapping wtb_inspection.launch; exec bash'"
