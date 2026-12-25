#!/usr/bin/env bash
set -eo pipefail
cd "$HOME/Downloads/AMR_Integrated_System"
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
tmp=$(mktemp -d)
python3 - "$tmp" <<'PY'
import sys, pathlib, shutil, json
from amr_system import nodes
cfg=json.loads(pathlib.Path("integration/system.integration_test.json").read_text())
if cfg["mode"]!="hardware" or cfg["controller"]["sensors_verified"] or cfg["controller"]["track_verified"]:
    sys.exit("Expected unverified integration test configuration")
dest=pathlib.Path(sys.argv[1])/"amr_system"
shutil.copytree(pathlib.Path(nodes.__file__).resolve().parent,dest,ignore=shutil.ignore_patterns("__pycache__"))
p=dest/"nodes.py"
s=p.read_text()
def add(anchor,line):
    global s
    if s.count(anchor)!=1: sys.exit("Installed code differs: "+anchor)
    s=s.replace(anchor,anchor+"\n            "+line)
add("self.control.fail('state_frame_profile_or_stamp_mismatch')",'''self.get_logger().error(f"STATE_REJECT age_ms={age*1000:.3f} frame={m.header.frame_id!r} physical={m.physical} mode={self.mode} seq={m.feedback_seq} link={m.link_ready} fault={m.fault!r}", throttle_duration_sec=1.0)''')
add("self.driver.fault = 'invalid_or_stale_ros_command'\n            self.driver.armed = False",'''self.get_logger().error(f"CMD_REJECT age_ms={age*1000:.3f} frame={msg.header.frame_id!r} increasing={stamp>self.last_source_stamp} unused={unused}", throttle_duration_sec=1.0)''')
s=s.replace("def on_enable(self, msg):","def on_enable(self, msg):\n        if msg.data: return  # diagnostic session: never enable")
if s.count("diagnostic session: never enable")!=2: sys.exit("Unexpected enable callbacks")
compile(s,str(p),"exec")
p.write_text(s)
PY
export PYTHONPATH="$tmp:$PYTHONPATH"
python3 -c 'from amr_system import nodes; import sys,pathlib; print("Diagnostic module:",nodes.__file__);sys.exit(0 if pathlib.Path(sys.argv[1]) in pathlib.Path(nodes.__file__).resolve().parents else 1)' "$tmp"
exec ros2 launch amr_system system.launch.py mode:=hardware config_file:="$PWD/integration/system.integration_test.json"
