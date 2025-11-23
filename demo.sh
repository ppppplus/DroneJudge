#!/bin/bash

local_ip=$(ifconfig wlan0 | grep 'inet ' | awk '{print $2}')
echo "Local IP: $local_ip"
# 启动可视化界面
python3 scripts/ros_pyqt_visualizer.py --local_ip $local_ip