#!/usr/bin/env python3
# Two-point ground-range calibration for the RDK X5 follow car.
# Pure ASCII on purpose: the device has a fragile locale.

import json
import os
import re
import shutil
import socket
import statistics
import sys
import time

PORT = 5000
SECS = 6.0
CAM_H = 0.123
FS_NOMINAL = 75.0   # f*H of the reference calibration, px*m
NODE = os.path.expanduser('~/ros_ws2/src/follow_node.py')
BAK = os.path.expanduser('~/ros_ws2/archive/follow_node.py.bak5')


def wait_enter(msg):
    try:
        input(msg)
    except EOFError:
        print(msg)
        print('  (stdin is not a tty, waiting 8 s instead)')
        time.sleep(8.0)


def grab():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        s.bind(('0.0.0.0', PORT))
    except OSError as e:
        print('  cannot bind udp %d : %s' % (PORT, e))
        print('  is follow_node.py still running?  pkill -f follow_node.py')
        sys.exit(1)
    s.settimeout(0.25)
    vals = []
    t0 = time.time()
    while time.time() - t0 < SECS:
        try:
            data, _ = s.recvfrom(4096)
        except socket.timeout:
            continue
        try:
            p = json.loads(data.decode('utf-8', 'ignore'))
        except Exception:
            continue
        objs = p.get('objs') or []
        if not objs:
            continue
        o = max(objs, key=lambda q: float(q.get('w', 0)) * float(q.get('h', 0)))
        yb = float(o.get('y', 0)) + float(o.get('h', 0))
        if yb > 1.0:
            vals.append(yb)
    s.close()
    return vals


def measure(dist):
    wait_enter('\n  >> stand at %.2f m, face the car, stand straight,'
               ' then press Enter ...' % dist)
    v = grab()
    if len(v) < 30:
        print('  only %d frames. camera sending? person in view? node stopped?'
              % len(v))
        sys.exit(1)
    med = statistics.median(v)
    print('     n=%-3d  yb_med=%.1f  range %d..%d'
          % (len(v), med, min(v), max(v)))
    return med


print('')
print('=' * 64)
print(' two-point ground calibration')
print('=' * 64)
print(' measure with a tape. toes on the line. keep still during capture.')

d1 = 1.00
d2 = 2.50
y1 = measure(d1)
y2 = measure(d2)

fs = (y2 - y1) / (1.0 / d2 - 1.0 / d1)
v0 = y1 - fs / d1
fy = fs / CAM_H
dmin = fs / (480.0 - v0)
dev = abs(fs - FS_NOMINAL) / FS_NOMINAL * 100.0

print('')
print('  ---------------- result ----------------')
print('  YB_V0 = %8.1f' % v0)
print('  f*H   = %8.2f' % fs)
print('  FY_PX = %8.1f' % fy)
print('  d_min = %8.2f m (blind spot below this)' % dmin)
print('  f*H shift = %.1f %%' % dev)
if dev > 15.0:
    print('  ** more than 15%%: the camera pitch moved, not just an offset.')
    print('     check the lens before trusting close range.')
print('  ---------------------------------------')

if 'y' in input('\n  write these two numbers back to follow_node.py? [y/N] ').lower():
    if not os.path.exists(NODE):
        print('  %s not found' % NODE)
    else:
        if not os.path.exists(BAK):
            shutil.copy2(NODE, BAK)
            print('  backup -> %s' % BAK)
        s = open(NODE).read()
        s2 = re.sub(r'(?m)^YB_V0\s*=.*$',
                    'YB_V0           = %.1f   # ground row, re-solved' % v0, s)
        s2 = re.sub(r'(?m)^FY_PX\s*=.*$',
                    'FY_PX           = %.1f   # focal length in px, re-solved' % fy, s2)
        open(NODE, 'w').write(s2)
        print('  written. restart follow_node.py to take effect.')

if 'y' in input('\n  run the five-point check now? [y/N] ').lower():
    print('')
    print('   tape    read     error')
    errs = []
    for d in (0.60, 1.00, 1.50, 2.00, 2.50):
        yb = measure(d)
        den = yb - v0
        est = fs / den if den > 6.0 else 99.0
        e = est - d
        errs.append(abs(e))
        print('   %.2f    %.2f    %+.2f m  (%+.0f%%)'
              % (d, est, e, e / d * 100.0))
    print('')
    print('  mean |err| = %.2f m    max = %.2f m'
          % (statistics.mean(errs), max(errs)))
