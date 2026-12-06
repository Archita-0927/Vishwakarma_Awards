#!/usr/bin/env python3
"""
camera_test.py - check that the Pi camera is detected and takes a picture.

Setup:  sudo apt install -y python3-picamera2
Run:    python3 camera_test.py        (saves test.jpg in the current folder)

Quick alternative from the terminal:  rpicam-hello   or   rpicam-still -o test.jpg
"""
import sys
import time

from picamera2 import Picamera2

cameras = Picamera2.global_camera_info()
if not cameras:
    print("No camera detected.")
    print("- Power the Pi off, then reseat the ribbon cable (contacts facing the right way).")
    print("- On a Pi 5 an older 15-pin camera needs a 15-pin to 22-pin adapter cable.")
    sys.exit(1)

print("Found camera(s):", cameras)

picam2 = Picamera2()
config = picam2.create_still_configuration(main={"size": (2592, 1944)})  # 5MP
picam2.configure(config)
picam2.start()
time.sleep(2)                       # let exposure settle
picam2.capture_file("test.jpg")
picam2.stop()
print("Saved test.jpg")
print("In the dark, the picture stays black unless the infrared LEDs are on.")
