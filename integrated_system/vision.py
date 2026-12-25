#!/usr/bin/env python3
"""Bench-only USB-camera and vision starter; no actuator/control connection."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import time

import cv2 as cv
import numpy as np


def write_json(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, indent=2, allow_nan=False), encoding="utf-8")


def save_image(path, image):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    if not cv.imwrite(str(path), image):
        raise RuntimeError(f"Cannot write {path}")


def preview_enabled(headless):
    return not headless and (sys.platform != "linux" or bool(os.getenv("DISPLAY") or os.getenv("WAYLAND_DISPLAY")))


def open_source(source, width=640, height=480, fps=15):
    device = str(source).isdigit() or str(source).startswith("/dev/")
    src = int(source) if str(source).isdigit() else str(source)
    backend = cv.CAP_V4L2 if device and sys.platform == "linux" else cv.CAP_ANY
    cap = cv.VideoCapture(src, backend)
    if not cap.isOpened():
        raise RuntimeError(f"Cannot open {source}. Check v4l2-ctl --list-devices, permissions and competing camera apps.")
    if device:
        cap.set(cv.CAP_PROP_FRAME_WIDTH, width)
        cap.set(cv.CAP_PROP_FRAME_HEIGHT, height)
        cap.set(cv.CAP_PROP_FPS, fps)
        cap.set(cv.CAP_PROP_BUFFERSIZE, 1)
    return cap, device


def prepare_calibration(path, shape):
    if not path:
        return None
    value = json.loads(Path(path).read_text(encoding="utf-8"))
    if list(value["image_size"]) != [shape[1], shape[0]]:
        raise ValueError("Calibration image size differs from input. Use the same camera mode and resolution.")
    return np.asarray(value["camera_matrix"], dtype=float), np.asarray(value["distortion_coefficients"], dtype=float)


def capture(args):
    out = Path(args.out) / time.strftime("%Y%m%d_%H%M%S")
    out.mkdir(parents=True, exist_ok=False)
    cap, _ = open_source(args.source, args.width, args.height, args.fps)
    show = preview_enabled(args.headless)
    writer = None
    count = saved = 0
    actual_size = None
    start = time.monotonic()
    last_saved = -float("inf")
    print(f"Saving to {out.resolve()}. Preview: {show}. S: save, Q: quit.")
    try:
        with (out / "frames.jsonl").open("w", encoding="utf-8") as log:
            while time.monotonic() - start < args.seconds:
                ok, frame = cap.read()
                received_ns, now = time.time_ns(), time.monotonic()
                if not ok:
                    raise RuntimeError("Camera read failed; check device, power and USB connection.")
                count += 1
                actual_size = [frame.shape[1], frame.shape[0]]
                if writer is None and args.record:
                    writer = cv.VideoWriter(str(out / "capture.avi"), cv.VideoWriter_fourcc(*"MJPG"), args.fps, (frame.shape[1], frame.shape[0]))
                    if not writer.isOpened():
                        raise RuntimeError("MJPG AVI writer is unavailable.")
                if writer is not None:
                    writer.write(frame)
                key = -1
                if show:
                    cv.imshow("USB camera - S save / Q quit", frame)
                    key = cv.waitKey(1) & 255
                filename = None
                if (args.every > 0 and now - last_saved >= args.every) or key == ord("s"):
                    filename = f"frame_{count:06d}.png"
                    save_image(out / "images" / filename, frame)
                    saved += 1
                    last_saved = now
                log.write(json.dumps({"frame": count, "host_received_unix_ns": received_ns, "host_elapsed_s": now-start, "saved_image": filename}) + "\n")
                if key == ord("q"):
                    break
    finally:
        elapsed = time.monotonic() - start
        cap.release()
        if writer is not None:
            writer.release()
        if show:
            cv.destroyAllWindows()
        summary = {"frames": count, "saved_images": saved, "elapsed_s": elapsed, "host_read_fps": count/max(elapsed, 1e-9), "requested_size": [args.width,args.height], "requested_fps": args.fps, "actual_size": actual_size, "timing_note": "Host receipt timestamps, not sensor exposure times. AVI uses requested FPS; consult frames.jsonl for actual timing."}
        write_json(out / "summary.json", summary)
        print(json.dumps(summary, indent=2))


def calibrate_directory(directory, cols, rows, square_mm):
    if cols < 3 or rows < 3 or square_mm <= 0:
        raise ValueError("Use at least 3x3 inner corners and a positive measured square size.")
    files = sorted(p for p in Path(directory).glob("*") if p.suffix.lower() in {".png", ".jpg", ".jpeg"})
    object_points, image_points, used, skipped = [], [], [], []
    grid = np.zeros((cols*rows, 3), np.float32)
    grid[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * (square_mm/1000.0)
    size = None
    for path in files:
        gray = cv.imread(str(path), cv.IMREAD_GRAYSCALE)
        if gray is None:
            skipped.append({"file": path.name, "reason": "unreadable"})
            continue
        current_size = (gray.shape[1], gray.shape[0])
        if size is not None and size != current_size:
            raise ValueError("Mixed resolutions in calibration folder. Separate camera modes into different folders.")
        size = current_size
        found, corners = cv.findChessboardCorners(gray, (cols, rows), cv.CALIB_CB_ADAPTIVE_THRESH | cv.CALIB_CB_NORMALIZE_IMAGE)
        if not found:
            skipped.append({"file": path.name, "reason": "pattern not found"})
            continue
        corners = cv.cornerSubPix(gray, corners, (11, 11), (-1, -1), (cv.TERM_CRITERIA_EPS | cv.TERM_CRITERIA_MAX_ITER, 40, 0.001))
        object_points.append(grid.copy())
        image_points.append(corners)
        used.append(path.name)
    if len(used) < 12:
        raise ValueError(f"Only {len(used)} usable images. Collect at least 12; aim for 20-30 varied sharp views.")
    rms, matrix, distortion, rotations, translations = cv.calibrateCamera(object_points, image_points, size, None, None)
    if not np.isfinite(matrix).all() or not np.isfinite(distortion).all() or not math.isfinite(rms):
        raise ValueError("Non-finite calibration result.")
    errors = []
    for obj, img, rot, trans, name in zip(object_points, image_points, rotations, translations, used):
        projected, _ = cv.projectPoints(obj, rot, trans, matrix, distortion)
        errors.append({"file": name, "rms_px": float(np.sqrt(np.mean(np.sum((img-projected)**2, axis=2))))})
    value = {"image_size": list(size), "inner_corners": [cols,rows], "measured_square_mm": square_mm, "camera_matrix": matrix.tolist(), "distortion_coefficients": distortion.ravel().tolist(), "rms_reprojection_px": float(rms), "per_view_errors": errors, "used_images": used, "skipped_images": skipped, "quality_status": "REQUIRES_REVIEW", "notes": "RMS alone does not certify calibration. Review diverse coverage, independent straight lines/scale and camera focus/mode stability. No base-frame extrinsics are estimated here."}
    value["calibration_id"] = hashlib.sha256(json.dumps(value, sort_keys=True).encode()).hexdigest()[:16]
    return value


def runs(binary_row):
    indices = np.flatnonzero(binary_row)
    if not len(indices):
        return []
    groups = np.split(indices, np.flatnonzero(np.diff(indices) > 1)+1)
    return [float(np.mean(g)) for g in groups if 2 <= len(g) <= max(8, len(binary_row)*0.07)]


def detect_lane(frame, threshold=75, roi_top=0.55, roi_bottom=0.92):
    """Conservative straight two-boundary baseline. No metric heading or offset."""
    h, w = frame.shape[:2]
    if not (math.isfinite(roi_top) and math.isfinite(roi_bottom) and 0 <= roi_top < roi_bottom <= 1):
        raise ValueError("ROI requires 0 <= roi-top < roi-bottom <= 1.")
    first_row = int(roi_top*h)
    last_row = min(h-1, int(roi_bottom*h))
    if last_row-first_row < 32:
        raise ValueError("ROI must span at least 32 image rows.")
    gray = cv.cvtColor(frame, cv.COLOR_BGR2GRAY)
    mask = np.uint8(cv.GaussianBlur(gray, (5,5), 0) < threshold) * 255
    mask[:first_row] = 0
    mask[last_row+1:] = 0
    ys = np.linspace(first_row, last_row, 16).astype(int)
    samples = []
    ambiguous = 0
    for y in ys:
        centers = runs(mask[y] > 0)
        if len(centers) > 2:
            ambiguous += 1
        if len(centers) == 2 and 0.18*w < centers[1]-centers[0] < 0.95*w:
            samples.append((y, centers[0], centers[1]))
    result = {"valid": False, "reason": "insufficient_two_boundary_evidence", "confidence": 0.0, "confidence_kind": "uncalibrated_heuristic", "lateral_error_px": None, "heading_image_rad": None, "lateral_error_m": None, "heading_error_rad": None, "frame_id": "image", "metric_valid": False, "metric_reason": "ground_mapping_and_base_alignment_required"}
    overlay = frame.copy()
    result.update(roi_top_fraction=float(roi_top), roi_bottom_fraction=float(roi_bottom), roi_rows_px=[first_row,last_row], boundary_rows=len(samples), sampled_rows=len(ys))
    cv.rectangle(overlay,(0,first_row),(w-1,last_row),(255,200,0),1)
    if ambiguous >= 3:
        result["reason"] = "multiple_boundaries_or_clutter"
    elif len(samples) >= 12:
        samples = np.asarray(samples)
        left = np.polyfit(samples[:,0], samples[:,1], 1)
        right = np.polyfit(samples[:,0], samples[:,2], 1)
        residual = float(max(np.sqrt(np.mean((samples[:,1]-np.polyval(left,samples[:,0]))**2)),np.sqrt(np.mean((samples[:,2]-np.polyval(right,samples[:,0]))**2))))
        near_y, far_y = float(ys[-1]), float(ys[0])
        center = (left+right)/2
        near_x, far_x = float(np.polyval(center, near_y)), float(np.polyval(center,far_y))
        confidence = (len(samples)/len(ys)) * max(0.0, 1.0-residual/10.0)
        if residual <= 6.0 and confidence >= 0.6:
            result.update(valid=True, reason="ok", confidence=float(confidence), lateral_error_px=float((w-1)/2-near_x), heading_image_rad=float(math.atan2(near_x-far_x,near_y-far_y)), sample_row_px=near_y, boundary_fit_rms_px=residual)
            for fit in (left,right,center):
                a=(round(np.polyval(fit,far_y)),round(far_y));b=(round(np.polyval(fit,near_y)),round(near_y))
                cv.line(overlay,a,b,(0,200,0) if fit is not center else (0,0,255),2)
            cv.circle(overlay,(round(near_x),round(near_y)),5,(0,0,255),-1)
        else:
            result.update(reason="unstable_boundary_geometry",confidence=float(confidence))
    label = f"valid={result['valid']} {result['reason']}"
    cv.rectangle(overlay,(0,0),(w-1,min(35,h-1)),(0,0,0),-1)
    cv.putText(overlay,label,(10,25),cv.FONT_HERSHEY_SIMPLEX,0.55,(0,0,255),1,cv.LINE_AA)
    return result, overlay, mask


def lanes(args):
    source_path = Path(args.source)
    single_image = source_path.suffix.lower() in {".png", ".jpg", ".jpeg"}
    cap = None
    if single_image:
        frame = cv.imread(str(source_path))
        if frame is None:
            raise ValueError(f"Cannot read {source_path}")
    else:
        cap, device = open_source(args.source,args.width,args.height,args.fps)
    out = Path(args.out) / time.strftime("%Y%m%d_%H%M%S")
    out.mkdir(parents=True,exist_ok=False)
    show = preview_enabled(args.headless)
    start=time.monotonic();count=0;calibration=None;last_report=0.0
    try:
        with (out/"lane.jsonl").open("w",encoding="utf-8") as log:
            while time.monotonic()-start < args.seconds:
                if not single_image:
                    ok,frame=cap.read()
                    if not ok:
                        if device:
                            raise RuntimeError("Live camera read failed; output stream terminated.")
                        break
                received_ns=time.time_ns();count+=1
                if count==1:
                    calibration=prepare_calibration(args.calibration,frame.shape)
                if calibration is not None:
                    frame=cv.undistort(frame,*calibration)
                process_start=time.perf_counter()
                result,overlay,mask=detect_lane(frame,args.threshold,args.roi_top,args.roi_bottom)
                result.update(frame=count,host_received_unix_ns=received_ns,processing_ms=(time.perf_counter()-process_start)*1000)
                log.write(json.dumps(result,allow_nan=False)+"\n")
                if count==1 or time.monotonic()-last_report>=1:
                    save_image(out/"latest_overlay.png",overlay);save_image(out/"latest_mask.png",mask)
                    print(json.dumps(result,allow_nan=False));last_report=time.monotonic()
                if show:
                    cv.imshow("Lane baseline - Q quit",overlay)
                    if cv.waitKey(1)&255 == ord("q"):
                        break
                if single_image:
                    break
    finally:
        if cap is not None:
            cap.release()
        if show:
            cv.destroyAllWindows()
    print(f"Processed {count} frames. Outputs: {out.resolve()}")


def road_image(offset=0, tilt=0, lines=2):
    image=np.full((480,640,3),220,np.uint8)
    near_center=319.5-offset
    if lines:
        for sign in ([-1,1] if lines>=2 else [-1]):
            bottom=(round(near_center+sign*175),479)
            top=(round(near_center+tilt+sign*70),230)
            cv.line(image,top,bottom,(15,15,15),8,cv.LINE_AA)
    if lines==3:
        cv.line(image,(round(near_center),230),(round(near_center),479),(15,15,15),8)
    return image


def demo(args):
    out=Path(args.out)
    for name,offset,tilt,n in [("centered",0,0,2),("lane_left",45,0,2),("lane_right",-45,0,2),("tilted",0,-35,2),("one_boundary",0,0,1),("no_lane",0,0,0),("three_boundaries",0,0,3)]:
        image=road_image(offset,tilt,n)
        result,overlay,mask=detect_lane(image)
        save_image(out/f"{name}.png",image)
        save_image(out/f"{name}_overlay.png",overlay)
        save_image(out/f"{name}_mask.png",mask)
        write_json(out/f"{name}.json",result)
        print(name,result["valid"],result["lateral_error_px"],result["reason"])
    print("Synthetic unit cases only; no real-camera performance claim.")


def board(args):
    # 10x7 squares => 9x6 INNER corners. A4 at 100% gives 20 mm squares.
    parts=['<svg xmlns="http://www.w3.org/2000/svg" width="210mm" height="297mm" viewBox="0 0 210 297">','<rect width="210" height="297" fill="white"/>']
    for y in range(7):
        for x in range(10):
            if (x+y)%2==0:
                parts.append(f'<rect x="{5+20*x}" y="{45+20*y}" width="20" height="20" fill="black"/>')
    parts.append('<text x="10" y="205" font-size="4">9 x 6 inner corners. Print A4 at 100%. Measure squares.</text></svg>')
    Path(args.out).parent.mkdir(parents=True,exist_ok=True)
    Path(args.out).write_text("\n".join(parts),encoding="utf-8")
    print(args.out)


def positive(value):
    number=float(value)
    if not math.isfinite(number) or number<=0:
        raise argparse.ArgumentTypeError("Enter a positive finite value")
    return number


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    commands=parser.add_subparsers(dest="command",required=True)
    for name,fn in [("capture",capture),("lanes",lanes)]:
        p=commands.add_parser(name);p.set_defaults(fn=fn)
        p.add_argument("--source",default="/dev/video0")
        p.add_argument("--width",type=int,default=640);p.add_argument("--height",type=int,default=480)
        p.add_argument("--fps",type=positive,default=15);p.add_argument("--seconds",type=positive,default=30)
        p.add_argument("--out",default=f"runs/{name}");p.add_argument("--headless",action="store_true")
        if name=="capture":
            p.add_argument("--every",type=float,default=0,help="Automatic image interval in seconds; 0 disables")
            p.add_argument("--record",action="store_true")
        else:
            p.add_argument("--threshold",type=int,choices=range(1,256),default=75,metavar="1..255")
            p.add_argument("--calibration")
            p.add_argument("--roi-top",type=float,default=0.55,help="Top of scan band as fraction of image height")
            p.add_argument("--roi-bottom",type=float,default=0.92,help="Bottom of scan band as fraction of image height")
    p=commands.add_parser("calibrate");p.set_defaults(fn=lambda a: calibration_command(a))
    p.add_argument("--images",required=True);p.add_argument("--cols",type=int,default=9);p.add_argument("--rows",type=int,default=6)
    p.add_argument("--square-mm",type=positive,required=True);p.add_argument("--out",default="calibration/camera.json")
    p=commands.add_parser("demo");p.set_defaults(fn=demo);p.add_argument("--out",default="runs/synthetic")
    p=commands.add_parser("board");p.set_defaults(fn=board);p.add_argument("--out",default="calibration/chessboard_A4.svg")
    args=parser.parse_args()
    try:
        args.fn(args)
    except (RuntimeError,ValueError,OSError,cv.error) as error:
        parser.exit(1,f"ERROR: {error}\n")


def calibration_command(args):
    value=calibrate_directory(args.images,args.cols,args.rows,args.square_mm)
    write_json(args.out,value)
    print(f"Used {len(value['used_images'])} images. RMS={value['rms_reprojection_px']:.4f} px. Review quality before use. Saved: {args.out}")


if __name__=="__main__":
    main()
