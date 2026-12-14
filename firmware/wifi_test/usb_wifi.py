#!/usr/bin/env python3
"""Set the robot's Wi-Fi over USB (firmware 1.3): asks for the password, reboots the ESP32, prints its IP.

    python3 usb_wifi.py "<ssid>" [--port /dev/ttyUSB0]        (needs pyserial)
"""
import argparse
import getpass
import time
import urllib.parse

import serial

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("ssid")
ap.add_argument("--port", default="/dev/ttyUSB0")
a = ap.parse_args()
pw = getpass.getpass(f"Password of {a.ssid} (empty = open network): ")
q = lambda t: urllib.parse.quote(t, safe="")
s = serial.Serial()
s.port, s.baudrate, s.timeout, s.dtr, s.rts = a.port, 115200, 0.2, False, False
s.open()
time.sleep(5)                                           # opening the port may have reset the board
s.reset_input_buffer()
s.write(f"\nWIFI SET {q(a.ssid)} {q(pw) if pw else '-'}\n".encode())
time.sleep(1)
s.write(b"REBOOT\n")
t = time.time()
while time.time() - t < 40:
    line = s.readline().decode("utf8", "replace").strip()
    if line.startswith(("ACK", "NACK", "ERR", "[NET]", "@")):
        print(line)
    if line.startswith("[NET] mode="):
        break
