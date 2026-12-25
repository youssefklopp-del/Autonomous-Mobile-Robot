"""Run from the AMR project root on the Pi. Stationary bench trial only."""
import json
import sys
from pathlib import Path
sys.path.insert(0, str(Path("ros2_ws/src/amr_vision").resolve()))
from amr_vision.geometry import build_mapping, GroundMapping

folder = Path("integration")
def read(name):
    return json.loads((folder/name).read_text())

system = read("system.bench.task1.json")
vision = read(system["vision_config"])
assert vision["mount_id"] == "temporary_mount_A"
# Near left is from the previous image, on the tape centerline.
# Ground origin is below the lens, X forward and Y left, metres.
spec = dict(image_size=[640,480], pixel_space="raw", intrinsics_id="",
    image_points_px=[[46.93,235.87],[615.08,210.87],[119.36,158.11],[476.03,142.54]],
    ground_points_m=[[.4,.2],[.4,-.25],[.8,.25],[.8,-.25]],
    validation_image_px=[[116.89,182.94],[481.34,166.93]],
    validation_ground_m=[[.6,.2],[.6,-.2]], max_validation_error_m=.015,
    scope="bench", frame_id="bench_ground", mount_id=vision["mount_id"],
    mount_verified=False, on_robot_validated=False)
mapping = build_mapping(spec)
print("Maximum holdout error (mm):",1000*mapping["validation_max_error_m"])
out = folder/"bench_trial"
out.mkdir(exist_ok=True)
def save(name, data):
    (out/name).write_text(json.dumps(data,indent=2,allow_nan=False))
save("ground.json",mapping)
GroundMapping(str(out/"ground.json"))
vision.update(roi_top=.34,roi_bottom=.428,threshold=130, threshold_mode="manual",
              lookahead_m=.56,ground_file="ground.json")
save("vision.json",vision)
system["vision_config"]="vision.json"
save("system.json",system)
print("Created",out/"system.json")
