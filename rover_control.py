#!/usr/bin/env python3
"""Drive the rover from the Raspberry Pi terminal.

Keys:  w forward   s back   a left   d right
       q left side only     e right side only
       x or SPACE stop      + / - speed (steps of 50, max 900)
       Esc or Ctrl-C quit (sends stop)

Usage: python3 rover_control.py [port]
       port defaults to the first of /dev/ttyUSB0, /dev/ttyACM0, /dev/serial0
Sensor CSV lines from the ESP are saved to sensor_log.csv (not printed).
"""
import os
import select
import sys
import termios
import time
import tty

import serial

PORTS = ["/dev/ttyUSB0", "/dev/ttyACM0", "/dev/serial0"]
DRIVE_KEYS = set("wasdqe")
HEARTBEAT_S = 0.4          # ESP stops motors after 2 s without a command


def find_port():
    if len(sys.argv) > 1:
        return sys.argv[1]
    for p in PORTS:
        if os.path.exists(p):
            return p
    sys.exit("No serial port found. Check the cable, then run: ls /dev/tty*")


def main():
    port = find_port()
    ser = serial.Serial(port, 115200, timeout=0)
    print(f"Opened {port}. Waiting for the ESP to reboot...")
    time.sleep(2)               # opening the port can reset the ESP
    ser.reset_input_buffer()
    print(__doc__)

    log = open("sensor_log.csv", "a")
    fd = sys.stdin.fileno()
    old_term = termios.tcgetattr(fd)
    tty.setcbreak(fd)

    last_cmd = None
    last_send = 0.0
    buf = b""
    try:
        while True:
            now = time.time()

            # keyboard
            ready, _, _ = select.select([sys.stdin], [], [], 0.05)
            if ready:
                k = sys.stdin.read(1)
                if k == "\x1b":
                    break
                if k in DRIVE_KEYS:
                    last_cmd = k
                    ser.write(k.encode())
                    last_send = now
                elif k in ("x", " "):
                    last_cmd = None
                    ser.write(b"x")
                elif k in ("+", "-"):
                    ser.write(k.encode())

            # heartbeat so the ESP safety timeout does not stop the motors
            if last_cmd and now - last_send > HEARTBEAT_S:
                ser.write(last_cmd.encode())
                last_send = now

            # serial from the ESP
            data = ser.read(256)
            if data:
                buf += data
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    text = line.decode(errors="ignore").strip()
                    if text.startswith("#"):
                        print(text)
                    elif text:
                        log.write(text + "\n")
    except KeyboardInterrupt:
        pass
    finally:
        ser.write(b"x")
        time.sleep(0.1)
        ser.close()
        log.close()
        termios.tcsetattr(fd, termios.TCSADRAIN, old_term)
        print("\nStopped.")


if __name__ == "__main__":
    main()
