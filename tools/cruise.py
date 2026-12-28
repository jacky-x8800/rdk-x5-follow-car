#!/usr/bin/env python3
"""
cruise.py -- hold ONE fixed velocity for a fixed time, for bench tests.

    python3 cruise.py  0.20  3      forward  0.20 m/s for 3 s
    python3 cruise.py -0.20  3      reverse  0.20 m/s for 3 s
    python3 cruise.py -0.45  3      reverse  0.45 m/s for 3 s

Publishes a STEADY stream at 50 Hz, exactly the way the keyboard teleop does,
then holds 0 for 2 s so the cart is definitely stopped before you measure it.

Put a tape mark at the front of the car before each run, run one command, then
measure how far the car actually travelled from that mark.  Every run starts
from rest, from the same mark.

Why this exists: to separate "the number is too small" from "the command
stream is chopped".  It sends one constant value and never interrupts it.  If
this is fast at -0.20 while the follower at -0.45 feels slow, the chassis is
fine and the problem is how the follower publishes.
"""

import argparse
import time

import rclpy
from rclpy.node import Node
from interfaces.msg import Vel

RATE_HZ = 50.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('v', type=float, help='speed in m/s, negative = reverse')
    ap.add_argument('t', type=float, nargs='?', default=3.0, help='seconds, default 3')
    args = ap.parse_args()

    rclpy.init()
    node = Node('cruise')
    pub = node.create_publisher(Vel, '/vel_to_car', 10)

    msg = Vel()
    msg.x = args.v
    msg.y = 0.0
    msg.z = 0.0

    period = 1.0 / RATE_HZ
    print('cruise: x=%+.3f for %.1f s at %.0f Hz' % (args.v, args.t, RATE_HZ))

    end = time.time() + args.t
    n = 0
    while time.time() < end:
        pub.publish(msg)
        n += 1
        time.sleep(period)

    msg.x = 0.0
    stop_end = time.time() + 2.0
    while time.time() < stop_end:
        pub.publish(msg)
        time.sleep(period)

    print('cruise: stopped, %d frames sent. Go measure.' % n)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
