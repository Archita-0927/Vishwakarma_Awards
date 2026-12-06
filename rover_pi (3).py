#!/usr/bin/env python3
"""
rover_pi.py - Raspberry Pi 5 side of the rover.

What it does
  1. Reads the CSV stream from the ESP8266 (rover_sensors.ino) over USB serial:
         t_ms,ax,ay,az,amag,vib_state,vib_edges,sound_pp
  2. Learns a quiet baseline for the first few seconds, then flags sound,
     vibration and acceleration events.
  3. Watches the camera (Picamera2) for people using OpenCV's built-in HOG detector.
  4. Writes sensors.csv, events.log and snapshot JPEGs into ~/rover_logs/<timestamp>/

Setup (Raspberry Pi OS 64-bit, Bookworm):
  sudo apt update
  sudo apt install -y python3-picamera2 python3-opencv python3-serial
  sudo usermod -a -G dialout $USER      # then log out/in (or reboot)

Run:
  python3 rover_pi.py                       # camera + sensors, headless
  python3 rover_pi.py --no-camera           # sensors only
  python3 rover_pi.py --port /dev/ttyUSB0 --show   # with a preview window (needs desktop)

Stop with Ctrl+C.
"""

import argparse
import csv
import os
import statistics
import threading
import time
from datetime import datetime

import serial  # python3-serial

FIELDS = ["t_ms", "ax", "ay", "az", "amag", "vib_state", "vib_edges", "sound_pp"]


# ----------------------------------------------------------------------------
# Sensor stream from the ESP8266
# ----------------------------------------------------------------------------
class SensorReader(threading.Thread):
    """Background thread that parses CSV lines from the ESP8266."""

    def __init__(self, port, baud=115200):
        super().__init__(daemon=True)
        self.port = port
        self.baud = baud
        self.running = True
        self.latest = None
        self.good_lines = 0
        self.bad_lines = 0
        self._lock = threading.Lock()

    def get(self):
        with self._lock:
            return None if self.latest is None else dict(self.latest)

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
                            self.bad_lines += 1   # boot garbage right after reset is normal
                            continue
                        try:
                            rec = dict(zip(FIELDS, (float(p) for p in parts)))
                        except ValueError:
                            self.bad_lines += 1
                            continue
                        rec["pi_time"] = time.time()
                        with self._lock:
                            self.latest = rec
                            self.good_lines += 1
            except serial.SerialException as exc:
                print(f"[sensors] serial problem: {exc} - retrying in 2 s")
                time.sleep(2)


class EventDetector:
    """Learns a quiet baseline, then flags changes. Keep the rover still and the
    room quiet for the first calib_samples readings (about 3 seconds)."""

    def __init__(self, calib_samples=60, k=4.0, min_sound_margin=25.0,
                 accel_margin=1.5, min_edges=2):
        self.calib_n = calib_samples
        self.k = k
        self.min_sound_margin = min_sound_margin
        self.accel_margin = accel_margin
        self.min_edges = min_edges
        self._amag = []
        self._sound = []
        self.ready = False
        self.base_amag = 0.0
        self.sound_thr = 1e9

    def update(self, rec):
        """Returns a list of (event_type, message)."""
        if not self.ready:
            self._amag.append(rec["amag"])
            self._sound.append(rec["sound_pp"])
            if len(self._amag) >= self.calib_n:
                self.base_amag = statistics.mean(self._amag)
                s_mean = statistics.mean(self._sound)
                s_std = statistics.pstdev(self._sound)
                self.sound_thr = s_mean + max(self.k * s_std, self.min_sound_margin)
                self.ready = True
                return [("info", f"baseline ready: |a|={self.base_amag:.2f} m/s^2, "
                                 f"sound threshold={self.sound_thr:.0f}")]
            return []

        events = []
        if rec["sound_pp"] > self.sound_thr:
            events.append(("sound", f"sound_pp={rec['sound_pp']:.0f} "
                                    f"(threshold {self.sound_thr:.0f})"))
        if abs(rec["amag"] - self.base_amag) > self.accel_margin:
            events.append(("accel", f"|a|={rec['amag']:.2f} m/s^2 "
                                    f"(baseline {self.base_amag:.2f})"))
        if rec["vib_edges"] >= self.min_edges:
            events.append(("vibration", f"vib_edges={rec['vib_edges']:.0f}"))
        return events


# ----------------------------------------------------------------------------
# Camera + person detection
# ----------------------------------------------------------------------------
class PersonCamera:
    def __init__(self, width=640, height=480, detect_width=320):
        import cv2
        from picamera2 import Picamera2

        self.cv2 = cv2
        self.detect_width = detect_width
        self.picam2 = Picamera2()
        if not Picamera2.global_camera_info():
            raise RuntimeError("No camera detected - check the ribbon cable and adapter")
        cfg = self.picam2.create_preview_configuration(
            main={"size": (width, height), "format": "RGB888"})
        self.picam2.configure(cfg)
        self.picam2.start()
        time.sleep(1.0)  # let auto-exposure settle

        self.hog = cv2.HOGDescriptor()
        self.hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())

    def frame(self):
        # Picamera2 "RGB888" arrays are already in BGR order, which OpenCV expects
        return self.picam2.capture_array()

    def detect_people(self, frame, min_conf=0.6):
        cv2 = self.cv2
        h, w = frame.shape[:2]
        dh = int(h * self.detect_width / w)
        small = cv2.resize(frame, (self.detect_width, dh))
        rects, weights = self.hog.detectMultiScale(
            small, winStride=(8, 8), padding=(8, 8), scale=1.05)
        sx = w / self.detect_width
        sy = h / dh
        people = []
        for (x, y, rw, rh), wt in zip(rects, weights):
            conf = float(wt)
            if conf >= min_conf:
                people.append((int(x * sx), int(y * sy), int(rw * sx), int(rh * sy), conf))
        return people

    def draw(self, frame, people):
        cv2 = self.cv2
        out = frame.copy()
        for x, y, w, h, conf in people:
            cv2.rectangle(out, (x, y), (x + w, y + h), (0, 255, 0), 2)
            cv2.putText(out, f"person {conf:.2f}", (x, max(15, y - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
        return out

    def save(self, path, frame):
        self.cv2.imwrite(path, frame)

    def close(self):
        self.picam2.stop()


# ----------------------------------------------------------------------------
# Main
# ----------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/ttyUSB0", help="ESP8266 serial port")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--no-camera", action="store_true", help="sensors only")
    ap.add_argument("--show", action="store_true", help="show a preview window")
    ap.add_argument("--detect-every", type=int, default=3,
                    help="run person detection every N frames")
    ap.add_argument("--min-conf", type=float, default=0.6, help="HOG confidence cut-off")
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

    sensors = SensorReader(args.port, args.baud)
    sensors.start()
    detector = EventDetector()

    cam = None
    if not args.no_camera:
        try:
            cam = PersonCamera()
            print("[camera] started")
        except Exception as exc:  # camera problems should not stop the sensor log
            print(f"[camera] could not start: {exc}\n[camera] continuing with sensors only")

    last_t = None
    last_frame = None
    last_event_time = {}
    last_status = time.time()
    frames = 0
    print("[main] Keep the rover still and the room quiet for the first ~3 seconds.")

    try:
        while True:
            now = time.time()

            # ---- sensors ----
            rec = sensors.get()
            if rec and rec["t_ms"] != last_t:
                last_t = rec["t_ms"]
                writer.writerow([f"{rec['pi_time']:.3f}"] + [rec[f] for f in FIELDS])
                for kind, msg in detector.update(rec):
                    if kind == "info":
                        log_event(kind, msg)
                    elif now - last_event_time.get(kind, 0) >= args.cooldown:
                        last_event_time[kind] = now
                        log_event(kind, msg)
                        if cam is not None and last_frame is not None:
                            snap = os.path.join(run_dir, f"{int(now)}_{kind}.jpg")
                            cam.save(snap, last_frame)

            # ---- camera ----
            if cam is not None:
                frame = cam.frame()
                last_frame = frame
                frames += 1
                people = []
                if frames % args.detect_every == 0:
                    people = cam.detect_people(frame, args.min_conf)
                    if people and now - last_event_time.get("person", 0) >= args.cooldown:
                        last_event_time["person"] = now
                        best = max(p[4] for p in people)
                        log_event("person", f"{len(people)} person(s), best confidence {best:.2f}")
                        cam.save(os.path.join(run_dir, f"{int(now)}_person.jpg"),
                                 cam.draw(frame, people))
                if args.show:
                    cam.cv2.imshow("rover", cam.draw(frame, people))
                    if cam.cv2.waitKey(1) & 0xFF == ord("q"):
                        break
            else:
                time.sleep(0.02)

            # ---- status line ----
            if now - last_status >= 5:
                last_status = now
                fps = frames / 5.0 if cam is not None else 0.0
                frames = 0
                print(f"[status] sensor lines ok={sensors.good_lines} "
                      f"bad={sensors.bad_lines}  camera fps~{fps:.1f}")

    except KeyboardInterrupt:
        print("\n[main] stopping")
    finally:
        sensors.running = False
        if cam is not None:
            cam.close()
        sensors_f.close()
        events_f.close()


if __name__ == "__main__":
    main()
