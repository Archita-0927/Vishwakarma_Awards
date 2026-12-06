#!/usr/bin/env python3
"""
rover_pi_yolo.py - run the ESP8266 sensors and YOLO person detection together on the Raspberry Pi 5.

  * The ESP8266 (rover_sensors.ino) is plugged into the Pi over USB and streams CSV lines:
        t_ms,ax,ay,az,amag,vib_state,vib_edges,sound_pp
  * A background thread runs the camera and YOLO, so slow detections never delay the sensor log.
  * Sensor events (sound, vibration, acceleration) and person detections are written to
    ~/rover_logs/<date_time>/  as  sensors.csv, events.log and snapshot JPEGs.

Keep this file in the same folder as rover_pi.py (it re-uses the event detector from there).

Run:
  python3 rover_pi_yolo.py --model /home/pi/yolov8n.pt --port /dev/ttyUSB0
  python3 rover_pi_yolo.py --model /home/pi/yolov8n.pt --no-camera      (sensors only)

Stop with Ctrl+C. Keep the rover still and the room quiet for the first 3 seconds.
"""

import argparse
import csv
import os
import queue
import threading
import time
from datetime import datetime

import cv2
import serial

from rover_pi import EventDetector, FIELDS


# ----------------------------------------------------------------------------
# ESP8266 serial reader: keeps every record (a queue), so none are skipped
# ----------------------------------------------------------------------------
class SensorThread(threading.Thread):
    def __init__(self, port, baud=115200):
        super().__init__(daemon=True)
        self.port = port
        self.baud = baud
        self.running = True
        self.q = queue.Queue(maxsize=2000)
        self.good = 0
        self.bad = 0

    def _put(self, rec):
        try:
            self.q.put_nowait(rec)
        except queue.Full:
            try:
                self.q.get_nowait()
                self.q.put_nowait(rec)
            except queue.Empty:
                pass

    def run(self):
        while self.running:
            try:
                with serial.Serial(self.port, self.baud, timeout=1) as ser:
                    print(f"[sensors] connected to {self.port}")
                    ser.reset_input_buffer()
                    while self.running:
                        raw = ser.readline().decode("utf-8", errors="ignore").strip()
                        if not raw or raw.startswith("#"):
                            continue
                        parts = raw.split(",")
                        if len(parts) != len(FIELDS):
                            self.bad += 1        # boot text right after a reset is normal
                            continue
                        try:
                            rec = dict(zip(FIELDS, (float(p) for p in parts)))
                        except ValueError:
                            self.bad += 1
                            continue
                        rec["pi_time"] = time.time()
                        self.good += 1
                        self._put(rec)
            except serial.SerialException as exc:
                print(f"[sensors] serial problem: {exc} - retrying in 2 s")
                time.sleep(2)


# ----------------------------------------------------------------------------
# Camera + YOLO in its own thread
# ----------------------------------------------------------------------------
class VisionThread(threading.Thread):
    def __init__(self, model_path, conf=0.4, imgsz=416, size=(640, 480)):
        super().__init__(daemon=True)
        self.model_path = model_path
        self.conf = conf
        self.imgsz = imgsz
        self.size = size
        self.running = True
        self.error = None
        self.fps = 0.0
        self._lock = threading.Lock()
        self._frame = None
        self._person = None        # (count, best_conf, annotated_image)

    def snapshot(self):
        with self._lock:
            return None if self._frame is None else self._frame.copy()

    def take_person_event(self):
        with self._lock:
            ev, self._person = self._person, None
        return ev

    def run(self):
        try:
            from ultralytics import YOLO
            from picamera2 import Picamera2
            model = YOLO(self.model_path)
            cam = Picamera2()
            if not Picamera2.global_camera_info():
                raise RuntimeError("no camera detected - check the ribbon cable")
            cam.configure(cam.create_preview_configuration(
                main={"size": self.size, "format": "RGB888"}))
            cam.start()
            time.sleep(1.0)
        except Exception as exc:               # a camera or model problem must not stop the sensors
            self.error = str(exc)
            print(f"[vision] could not start: {exc}")
            return
        print("[vision] camera and YOLO running")
        n = 0
        t0 = time.time()
        try:
            while self.running:
                frame = cam.capture_array()    # BGR order, as OpenCV and Ultralytics expect
                res = model.predict(source=frame, conf=self.conf, imgsz=self.imgsz, verbose=False)[0]
                persons = [b for b in res.boxes if res.names[int(b.cls[0])] == "person"]
                with self._lock:
                    self._frame = frame
                    if persons:
                        best = max(float(b.conf[0]) for b in persons)
                        self._person = (len(persons), best, res.plot())
                n += 1
                if n % 10 == 0:
                    self.fps = n / (time.time() - t0)
        finally:
            cam.stop()
            cam.close()


# ----------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", default="yolov8n.pt", help="path to your YOLO model file")
    ap.add_argument("--port", default="/dev/ttyUSB0", help="ESP8266 serial port")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--no-camera", action="store_true", help="sensors only")
    ap.add_argument("--conf", type=float, default=0.4, help="YOLO confidence cut-off")
    ap.add_argument("--imgsz", type=int, default=416, help="YOLO input size (320 is faster)")
    ap.add_argument("--cooldown", type=float, default=5.0,
                    help="seconds between repeated events of the same type")
    ap.add_argument("--outdir", default=os.path.expanduser("~/rover_logs"))
    args = ap.parse_args()

    run_dir = os.path.join(args.outdir, datetime.now().strftime("%Y%m%d_%H%M%S"))
    os.makedirs(run_dir, exist_ok=True)
    print(f"[main] logging to {run_dir}")
    events_f = open(os.path.join(run_dir, "events.log"), "a", buffering=1)
    sensors_f = open(os.path.join(run_dir, "sensors.csv"), "w", newline="")
    writer = csv.writer(sensors_f)
    writer.writerow(["pi_time"] + FIELDS)

    def log_event(kind, msg):
        line = f"{datetime.now().isoformat(timespec='seconds')} [{kind}] {msg}"
        print(line)
        events_f.write(line + "\n")

    sensors = SensorThread(args.port, args.baud)
    sensors.start()
    detector = EventDetector()
    vision = None
    if not args.no_camera:
        vision = VisionThread(args.model, args.conf, args.imgsz)
        vision.start()

    last_event = {}
    last_status = time.time()
    print("[main] Keep the rover still and the room quiet for the first ~3 seconds.")
    try:
        while True:
            try:
                rec = sensors.q.get(timeout=0.05)
            except queue.Empty:
                rec = None
            now = time.time()

            if rec is not None:
                writer.writerow([f"{rec['pi_time']:.3f}"] + [rec[f] for f in FIELDS])
                for kind, msg in detector.update(rec):
                    if kind == "info":
                        log_event(kind, msg)
                    elif now - last_event.get(kind, 0) >= args.cooldown:
                        last_event[kind] = now
                        log_event(kind, msg)
                        if vision is not None:
                            frame = vision.snapshot()
                            if frame is not None:
                                cv2.imwrite(os.path.join(run_dir, f"{int(now)}_{kind}.jpg"), frame)

            if vision is not None:
                ev = vision.take_person_event()
                if ev and now - last_event.get("person", 0) >= args.cooldown:
                    count, best, img = ev
                    last_event["person"] = now
                    log_event("person", f"{count} person(s), best confidence {best:.2f}")
                    cv2.imwrite(os.path.join(run_dir, f"{int(now)}_person.jpg"), img)

            if now - last_status >= 5:
                last_status = now
                cam = f"{vision.fps:.1f}" if vision is not None else "off"
                print(f"[status] sensor lines ok={sensors.good} bad={sensors.bad}  camera fps~{cam}")
    except KeyboardInterrupt:
        print("\n[main] stopping")
    finally:
        sensors.running = False
        if vision is not None:
            vision.running = False
            vision.join(timeout=5)
        sensors_f.close()
        events_f.close()


if __name__ == "__main__":
    main()
