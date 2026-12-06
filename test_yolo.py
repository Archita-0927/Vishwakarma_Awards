#!/usr/bin/env python3
"""
test_yolo.py - test a YOLO model on pictures from the Pi camera.

Assumes the Ultralytics package (pip package "ultralytics") with a model file such as yolov8n.pt.
Only one program can use the camera at a time, so stop rover_pi.py or any preview first.

Examples
  python3 test_yolo.py --model yolov8n.pt                  # take a photo, run YOLO, save the result
  python3 test_yolo.py --model yolov8n.pt --image test.jpg # run YOLO on an existing photo
  python3 test_yolo.py --model yolov8n.pt --live           # keep watching the camera (Ctrl+C to stop)

Outputs go to ~/yolo_tests/ (the photo, the annotated image and, in live mode, person snapshots).
"""

import argparse
import os
import time
from datetime import datetime

import cv2


def take_photo(path, size=(1280, 960)):
    from picamera2 import Picamera2
    cam = Picamera2()
    if not Picamera2.global_camera_info():
        raise SystemExit("No camera detected - check the ribbon cable (rpicam-hello --list-cameras).")
    cam.configure(cam.create_still_configuration(main={"size": size}))
    cam.start()
    time.sleep(2)                      # let exposure settle
    cam.capture_file(path)
    cam.stop()
    cam.close()
    print(f"[camera] saved {path}")


def describe(result, wanted=None):
    """Print one line per detection and return the number of detections of the wanted class."""
    names = result.names
    count = 0
    if len(result.boxes) == 0:
        print("  no objects detected")
        return 0
    for box in result.boxes:
        cls = int(box.cls[0])
        conf = float(box.conf[0])
        x1, y1, x2, y2 = [int(v) for v in box.xyxy[0]]
        print(f"  {names[cls]:<14} conf={conf:.2f}  box=({x1},{y1})-({x2},{y2})")
        if wanted is None or names[cls] == wanted:
            count += 1
    return count


def run_single(model, image_path, out_dir, args):
    result = model.predict(source=image_path, conf=args.conf, imgsz=args.imgsz, verbose=False)[0]
    print(f"[yolo] {os.path.basename(image_path)}")
    people = describe(result, "person")
    sp = result.speed
    print(f"  speed: preprocess {sp['preprocess']:.0f} ms, inference {sp['inference']:.0f} ms, "
          f"postprocess {sp['postprocess']:.0f} ms")
    print(f"  people found: {people}")
    out = os.path.join(out_dir, "annotated_" + os.path.basename(image_path))
    cv2.imwrite(out, result.plot())
    print(f"[yolo] annotated image saved to {out}")


def run_live(model, out_dir, args):
    from picamera2 import Picamera2
    cam = Picamera2()
    if not Picamera2.global_camera_info():
        raise SystemExit("No camera detected - check the ribbon cable.")
    cam.configure(cam.create_preview_configuration(main={"size": (640, 480), "format": "RGB888"}))
    cam.start()
    time.sleep(1)
    last_save = 0.0
    n = 0
    t0 = time.time()
    print("[live] running, press Ctrl+C to stop")
    try:
        while True:
            frame = cam.capture_array()            # BGR order, as OpenCV and Ultralytics expect
            result = model.predict(source=frame, conf=args.conf, imgsz=args.imgsz, verbose=False)[0]
            n += 1
            people = [b for b in result.boxes if result.names[int(b.cls[0])] == "person"]
            if people and time.time() - last_save > args.cooldown:
                last_save = time.time()
                best = max(float(b.conf[0]) for b in people)
                path = os.path.join(out_dir, f"person_{int(last_save)}.jpg")
                cv2.imwrite(path, result.plot())
                print(f"[live] {len(people)} person(s), best conf {best:.2f} -> {path}")
            if n % 20 == 0:
                print(f"[live] about {n / (time.time() - t0):.1f} frames per second")
    except KeyboardInterrupt:
        print("\n[live] stopped")
    finally:
        cam.stop()
        cam.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", default="yolov8n.pt", help="path to your YOLO model file")
    ap.add_argument("--image", help="use this photo instead of taking a new one")
    ap.add_argument("--live", action="store_true", help="continuous camera mode")
    ap.add_argument("--conf", type=float, default=0.25, help="confidence cut-off (0 to 1)")
    ap.add_argument("--imgsz", type=int, default=640, help="inference size, try 320 or 416 for speed")
    ap.add_argument("--cooldown", type=float, default=3.0, help="seconds between saved snapshots in live mode")
    args = ap.parse_args()

    from ultralytics import YOLO
    out_dir = os.path.expanduser("~/yolo_tests")
    os.makedirs(out_dir, exist_ok=True)
    model = YOLO(args.model)
    print(f"[yolo] loaded {args.model}")

    if args.live:
        run_live(model, out_dir, args)
        return
    image = args.image
    if image is None:
        image = os.path.join(out_dir, datetime.now().strftime("photo_%Y%m%d_%H%M%S.jpg"))
        take_photo(image)
    run_single(model, image, out_dir, args)


if __name__ == "__main__":
    main()
