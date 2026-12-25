#!/usr/bin/env bash
# Stop the AMR launch + nodes (by PID) and start hardware task $1 (default 1) in the background. Log: /tmp/claude_launch.log
cd ~/Downloads/AMR_Integrated_System
pids=$(ps -eo pid,args | awk '/ros2 launch amr_system|install\/amr_(system|vision)\/lib/ && !/awk/ {print $1}')
[ -n "$pids" ] && kill -TERM $pids 2>/dev/null; sleep 4
pids=$(ps -eo pid,args | awk '/ros2 launch amr_system|install\/amr_(system|vision)\/lib/ && !/awk/ {print $1}')
[ -n "$pids" ] && kill -KILL $pids 2>/dev/null; sleep 1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 OPENCV_FOR_THREADS_NUM=1
setsid nohup bash tools/run_on_pi.sh hardware "${1:-1}" > /tmp/claude_launch.log 2>&1 < /dev/null &
echo "launched task ${1:-1}"
