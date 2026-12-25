#!/usr/bin/env bash
# go2: one command for Task 2. Car centred + straight at the start of the RIGHT lane, motors powered, track clear.
# 1) start the stack  2) auto-calibrate the camera (pitch + scale + offsets)  3) restart  4) drive Task 2 and record
cd ~/Downloads/AMR_Integrated_System
source /opt/ros/jazzy/setup.bash; source ros2_ws/install/setup.bash
echo "== start"; bash restart_amr.sh 2 >/dev/null; sleep 25
echo "== camera calibration"
if ! timeout 280 python3 start_cal2.py 2 2>&1 | grep -v WARN; then echo "CALIBRATION FAILED - car not centred or tape not visible"; exit 1; fi
echo "== restart with the new calibration"; bash restart_amr.sh 2 >/dev/null; sleep 25
n=$(ls -d runs/go_* 2>/dev/null | wc -l); run=go_$((n+1))
echo "== drive ($run)"
(setsid nohup python3 rec_frames.py $run 100 >/tmp/rec_$run.log 2>&1 &)
sleep 2
timeout 100 python3 -u t1_record.py 92 2>&1 | grep --line-buffered -v WARN | grep --line-buffered -v "^  File\|^    \|Traceback\|^\s*\^"
pkill -INT -f "rec_frames.py $run"
