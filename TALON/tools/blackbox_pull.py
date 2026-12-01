#!/usr/bin/env python3
# Copyright (c) 2026 Team Lanzones. Partnered by Koogs Robotics. All rights reserved.
"""Download TALON's blackbox logs over USB.

Plug the robot in (motors off is fine), then:

    python blackbox_pull.py              # auto-detects the port
    python blackbox_pull.py --port COM3  # or name it
    python blackbox_pull.py --list       # just print the session summaries

Each session is saved into ./blackbox/ as
    <session>_<KIND>_<name>.csv   every 50 ms snapshot + every event, opens in Excel
    <session>_<KIND>_<name>.txt   summary + every setting and the strategy that ran

CSV columns (one row per snapshot "F", or per event "E"):
    t_ms            time since the session started
    state/phase/action  what the engine was doing (action = phase type,
                    EDGE-ESCAPE, GIVE-UP, COUNTDOWN, MANUAL ...)
    SL..SR_mm       enemy sensors in mm (-1 nothing in range, -2 not answering)
    SL..SR_raw      raw readings (mV on the ESP32 board)
    enemy_mm        nearest enemy inside Detect range (-1 none)
    steer_sensor    which sensor PID steering was aiming at (2 = center)
    cmd_L/R         motor % the strategy asked for
    out_L/R         motor % actually sent (after trim, accel, min duty, invert)
    edge_raw_L/R    edge inputs as read; edge_L/R after per-side mode + filter
    boost/slip/pid/escaping/giving_up/flipped/impact/tilt/batt_V/match_left_s
    event/detail    for E rows: what happened and why

Opening the port resets the robot (normal for ESP32 boards). Logs are in
flash, so nothing is lost.
"""
import argparse
import os
import re
import sys
import time

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    sys.exit("Needs pyserial:  python -m pip install pyserial")


def find_port():
    for p in serial.tools.list_ports.comports():
        if (p.vid, p.pid) in ((0x10C4, 0xEA60), (0x1A86, 0x7523), (0x0403, 0x6001)):
            return p.device
    ports = [p.device for p in serial.tools.list_ports.comports()]
    if len(ports) == 1:
        return ports[0]
    sys.exit("Couldn't pick a port automatically, use --port. Found: %s" % ports)


def safe(s):
    return re.sub(r"[^A-Za-z0-9_-]+", "_", s).strip("_") or "x"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port")
    ap.add_argument("--out", default="blackbox")
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--fast", action="store_true",
                    help="download at 921600 baud (can corrupt big logs; default 115200)")
    a = ap.parse_args()
    port = a.port or find_port()

    s = serial.Serial(port, 115200, timeout=0.5)
    print("Waiting for the robot to boot on %s ..." % port)
    time.sleep(7)  # opening the port resets the ESP32; skip the splash
    s.reset_input_buffer()

    if a.list:
        s.write(b"$")
        end = time.time() + 5
        while time.time() < end:
            line = s.readline().decode("utf-8", "replace").rstrip()
            if line:
                print(line)
        return

    fast = a.fast
    s.write(b"&" if fast else b"%")
    if fast:  # robot switches to 921600 after announcing it
        end = time.time() + 5
        while time.time() < end:
            if b"921600" in s.readline():
                break
        time.sleep(0.1)
        s.baudrate = 921600
        s.reset_input_buffer()

    os.makedirs(a.out, exist_ok=True)
    cur = None
    csv_lines, txt_lines, part = [], [], None
    saved = 0
    deadline = time.time() + 600
    while time.time() < deadline:
        raw = s.readline()
        if not raw:
            continue
        line = raw.decode("utf-8", "replace").rstrip("\r\n")
        if line.startswith("===BB_ALL_BEGIN"):
            print("Robot has %s session(s)" % line.split()[1].strip("="))
        elif line.startswith("===BB_BEGIN"):
            seq, kind, name = line.strip("=").split()[1:4]
            cur = "%s_%s_%s" % (seq, kind, safe(name))
            csv_lines, txt_lines, part = [], [], "head"
        elif line.startswith("===BB_END") and cur:
            with open(os.path.join(a.out, cur + ".csv"), "w", newline="") as f:
                f.write("\n".join(csv_lines) + "\n")
            with open(os.path.join(a.out, cur + ".txt"), "w") as f:
                f.write("\n".join(txt_lines) + "\n")
            print("  saved %s  (%d rows)" % (cur, max(0, len(csv_lines) - 1)))
            saved += 1
            cur = None
        elif line.startswith("===BB_ALL_DONE"):
            break
        elif cur:
            if line == "---config---":
                part = "config"
            elif line == "---csv---":
                part = "csv"
            elif part == "csv":
                csv_lines.append(line)
            else:
                txt_lines.append(line)
    print("Done: %d session(s) in %s/" % (saved, os.path.abspath(a.out)))


if __name__ == "__main__":
    main()
