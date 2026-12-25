#!/usr/bin/env bash
# set_speed.sh 045 | 060 : switch Task 1 and Task 2 to a saved speed profile (045 = proven 0.45 m/s)
cd ~/Downloads/AMR_Integrated_System/integration || exit 1
p=${1:?usage: bash set_speed.sh 045 or 060}
for t in 1 2; do cp final_cal/system.hardware.task$t.v$p.json system.hardware.task$t.json || exit 1; done
python3 -c "import json;[print(\"task\",t,\"speed\",json.load(open(\"system.hardware.task%d.json\"%t))[\"controller\"][\"speed\"]) for t in (1,2)]"
