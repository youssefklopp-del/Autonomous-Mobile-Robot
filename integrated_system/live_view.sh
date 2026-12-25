#!/usr/bin/env bash
# live_view: camera + lane detection in the laptop browser (http://10.201.5.107:8080)
cd ~/Downloads/AMR_Integrated_System
source /opt/ros/jazzy/setup.bash; source ros2_ws/install/setup.bash
exec python3 -u live_view.py
