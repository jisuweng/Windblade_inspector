#!/bin/bash
gnome-terminal --window\
    --title="连接mavros" --command "bash -c 'python3 ~/WTBinspector_ws/scripts/仿真环境启动/multirotor_communication.py iris 0; exec bash'" \
    --tab --title="开真值" --command "bash -c 'sleep 2; python3 ~/WTBinspector_ws/scripts/仿真环境启动/get_local_pose.py iris 1 ; exec bash'" \
   
    
    
   
    
    
    






