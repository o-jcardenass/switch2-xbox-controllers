#!/usr/bin/env python3
"""Reset the board and print its log: serial_log.py [seconds] [port]"""
import sys, time, serial
secs = float(sys.argv[1]) if len(sys.argv) > 1 else 10
s = serial.Serial(sys.argv[2] if len(sys.argv) > 2 else "/dev/ttyACM0", 115200, timeout=0.2)
s.dtr = False
s.rts = True; time.sleep(0.1); s.rts = False  # reset
end = time.time() + secs
while time.time() < end:
    sys.stdout.write(s.read(4096).decode("utf-8", "replace")); sys.stdout.flush()
