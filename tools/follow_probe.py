#!/usr/bin/env python3
"""
follow_probe.py -- watch the UDP packets from MaixCAM-Pro, no ROS needed

It only listens on port 5000 and never publishes a command, so it is safe to
run while the car is moving.

Usage:
    python3 follow_probe.py             # 2 lines per second
    python3 follow_probe.py --hz 1      # 1 line per second
    python3 follow_probe.py --port 5001 # different port

What to look at:
    rx    packet rate, should be close to 15/s (DETECT_HZ on the camera)
    drop  seq gaps, a growing number means WiFi packet loss
    d/yb  distance and foot row, sanity check against the tape measure

Expected output:
    [15:16:42] rx=14.9/s drop=  0  d= 1443mm yb=203 x=0.50 from=192.168.110.47
"""

import argparse
import json
import socket
import time

ap = argparse.ArgumentParser()
ap.add_argument("--port", type=int, default=5000)
ap.add_argument("--hz", type=float, default=2.0, help="prints per second")
args = ap.parse_args()

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
sock.bind(("0.0.0.0", args.port))
sock.settimeout(0.2)
print("listening udp 0.0.0.0:%d    (Ctrl-C to quit)" % args.port)

n_win = 0
n_drop = 0
last_seq = None
last_obj = None
src_ip = "-"
t_print = time.time()

try:
    while True:
        data = None
        try:
            data, addr = sock.recvfrom(4096)
        except socket.timeout:
            pass
        now = time.time()

        if data is not None:
            n_win += 1
            src_ip = addr[0]
            try:
                p = json.loads(data.decode("utf-8", "ignore"))
            except Exception:
                p = None
            if p:
                seq = p.get("seq")
                if isinstance(seq, int):
                    if isinstance(last_seq, int) and seq > last_seq + 1:
                        n_drop += seq - last_seq - 1
                    last_seq = seq
                objs = p.get("objs") or []
                last_obj = max(objs, key=lambda o: o.get("w", 0) * o.get("h", 0)) if objs else None

        win = now - t_print
        if win >= 1.0 / args.hz:
            rate = n_win / win if win > 0 else 0.0
            n_win = 0
            t_print = now
            ts = time.strftime("%H:%M:%S")

            if rate < 1.0:
                print("[%s] NO PACKET   camera not sending / wrong IP / port busy" % ts)
            elif last_obj is None:
                print("[%s] rx=%4.1f/s drop=%3d  NO TARGET" % (ts, rate, n_drop))
            else:
                d = last_obj.get("d", -1)
                yb = last_obj.get("y", 0) + last_obj.get("h", 0)
                xc = (last_obj.get("x", 0) + last_obj.get("w", 0) / 2.0) / 640.0
                print("[%s] rx=%4.1f/s drop=%3d  d=%s yb=%3d x=%.2f from=%s"
                      % (ts, rate, n_drop,
                         "  --  " if d is None or d < 0 else "%5dmm" % d,
                         yb, xc, src_ip))
except KeyboardInterrupt:
    print("\nbye")
