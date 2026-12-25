#!/usr/bin/env bash
# run2: Task 2 with the saved calibration (no calibration step). Car centred at the start of the RIGHT lane.
cd ~/Downloads/AMR_Integrated_System
source /opt/ros/jazzy/setup.bash; source ros2_ws/install/setup.bash
bash restart_amr.sh 2 >/dev/null; sleep 25
n=$(ls -d runs/run_* 2>/dev/null | wc -l); run=run_$((n+1))
(setsid nohup python3 rec_frames.py $run 100 >/tmp/rec_$run.log 2>&1 &)
sleep 2
timeout 100 python3 -u t1_record.py 92 2>&1 | grep --line-buffered -v WARN | grep --line-buffered -v "^  File\|^    \|Traceback\|^\s*\^"
pkill -INT -f "rec_frames.py $run"
