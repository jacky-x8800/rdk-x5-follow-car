#!/usr/bin/env python3
"""
driver.py -- /vel_to_car -> serial frame for the two-wheel balance cart.

Frame format (unchanged from the original, 11 bytes, 115200 8N1):

    [0] 0x7B           header
    [1] 0x00           always 0
    [2] 0x00           always 0
    [3] x high byte    signed int16, big endian, unit = 0.001 m/s
    [4] x low  byte
    [5] y high byte    always 0
    [6] y low  byte
    [7] z high byte    signed int16, big endian, unit = 0.001 rad/s
    [8] z low  byte
    [9] checksum       XOR of bytes [0]..[8]
    [10] 0x7D          tail

x > 0 drives forward, x < 0 drives backward.
z > 0 turns RIGHT on this chassis (measured 2026-12-26).

This is a standalone replacement for the driver inside the car_driver package.
It lives outside the colcon workspace on purpose: nothing under ~/ros_ws is
touched, no colcon build is needed, and the installed packages stay exactly as
they were.  It only imports interfaces.msg.Vel, so source the workspace first:

    source /opt/ros/humble/setup.bash
    source ~/ros_ws/install/setup.bash
    python3 ~/ros_ws2/src/driver_local.py --ros-args -p rev_gain:=1.5

Never run this and `ros2 run car_driver driver` at the same time -- they fight
over the same serial port.  This one retries the port every OPEN_RETRY seconds
and says so, rather than spamming at 50 Hz.

Why it exists:
  1. REV_GAIN -- a per-chassis fudge factor on backward commands only.  The
     cart delivers less speed per unit of negative setpoint than per unit of
     positive setpoint.  Compensating here rather than raising V_BACK inside
     follow_node matters: follow_node's brake lead is (speed * BACK_LEAD), so
     raising V_BACK lengthens the lead by the same factor and cancels itself
     out.  Here the compensation happens after that maths, which stays valid.
  2. Serial refresh raised from 10 Hz to 50 Hz.  follow_node runs at 30 Hz and
     ramps its output; feeding that into a 10 Hz latch sampled the ramp in
     coarse 100 ms steps and added up to 100 ms of extra latency.
  3. int(round()) instead of int().  msg.x is float32: 0.45 arrives as
     0.449999988, and truncation turned that into 449 instead of 450.
  4. Commands are clamped to int16.  The original packed (x*1000) straight
     into two bytes, so any |x| above 32.767 m/s silently flipped the sign.
  5. Deadman.  If /vel_to_car goes quiet for DEADMAN seconds the cart is
     commanded to 0 and kept there.  The original latched the last command
     forever: killing follow_node mid-reverse left the cart reversing.
  6. A failed serial write no longer kills the node; it reopens the port and
     resumes as soon as the device is back.
"""

import threading
import time

import rclpy
from rclpy.node import Node
from interfaces.msg import Vel
import serial

# ---------------- defaults ----------------
PORT       = '/dev/serial/by-id/usb-1a86_USB_Single_Serial_5896113354-if00'
BAUD       = 115200
RATE_HZ    = 50.0    # was 10.0 in the original timer
SCALE      = 1000.0  # m/s -> integer unit on the wire
REV_GAIN   = 1.00    # multiply negative x by this; 1.00 = no compensation
DEADMAN    = 0.30    # seconds without a message before commanding 0
OPEN_RETRY = 2.00    # seconds between attempts to open a missing serial port
INT16_MAX  = 32767
INT16_MIN  = -32768
# ------------------------------------------


def build_frame(x_mps, z_rps):
    """Return the 11 bytes for one command, as a bytes object."""
    x = int(round(x_mps * SCALE))
    z = int(round(z_rps * SCALE))
    x = max(INT16_MIN, min(INT16_MAX, x))
    z = max(INT16_MIN, min(INT16_MAX, z))

    d = bytearray(11)
    d[0] = 0x7B
    d[1] = 0x00
    d[2] = 0x00
    d[3] = (x >> 8) & 0xFF
    d[4] = x & 0xFF
    d[5] = 0x00
    d[6] = 0x00
    d[7] = (z >> 8) & 0xFF
    d[8] = z & 0xFF

    chk = 0
    for k in range(9):
        chk ^= d[k]
    d[9] = chk & 0xFF
    d[10] = 0x7D
    return bytes(d)


class Driver(Node):
    def __init__(self):
        super().__init__('driver')

        self.declare_parameter('port', PORT)
        self.declare_parameter('baud', BAUD)
        self.declare_parameter('rate_hz', RATE_HZ)
        self.declare_parameter('rev_gain', REV_GAIN)
        self.declare_parameter('deadman', DEADMAN)
        self.declare_parameter('verbose', False)

        self.port_name = self.get_parameter('port').value
        self.baud = int(self.get_parameter('baud').value)
        self.rate_hz = float(self.get_parameter('rate_hz').value)
        self.rev_gain = float(self.get_parameter('rev_gain').value)
        self.deadman = float(self.get_parameter('deadman').value)
        self.verbose = bool(self.get_parameter('verbose').value)

        self.lock = threading.Lock()
        self.x_in = 0.0
        self.z_in = 0.0
        self.t_rx = 0.0
        self.tx = 0.0
        self.sent = 0
        self.bytes_last = b''
        self.was_dead = False

        self.ser = None
        self.t_open_try = 0.0
        self.complained = False
        self._open()

        self.create_subscription(Vel, 'vel_to_car', self.on_vel, 10)
        self.create_timer(1.0 / max(self.rate_hz, 1.0), self.send)
        self.create_timer(1.0, self.report)

        self.get_logger().info(
            'port=%s baud=%d rate=%.0fHz rev_gain=%.2f deadman=%.2fs'
            % (self.port_name, self.baud, self.rate_hz, self.rev_gain, self.deadman))

    # ---------------- serial ----------------
    def _open(self):
        self.t_open_try = time.time()
        try:
            self.ser = serial.Serial(self.port_name, self.baud, timeout=0.05)
            self.complained = False
            self.get_logger().info('serial open: %s' % self.port_name)
        except Exception as e:
            self.ser = None
            if not self.complained:
                self.get_logger().error('serial open failed: %s' % e)
                self.get_logger().error('(another driver still holding the port?)')
                self.complained = True

    def _write(self, frame):
        if self.ser is None:
            if (time.time() - self.t_open_try) > OPEN_RETRY:
                self._open()
            if self.ser is None:
                return
        try:
            self.ser.write(frame)
            self.tx = time.time()
            self.sent += 1
            self.bytes_last = frame
        except Exception as e:
            self.get_logger().error('serial write failed: %s' % e)
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None

    # ---------------- ros ----------------
    def on_vel(self, msg):
        with self.lock:
            self.x_in = float(msg.x)
            self.z_in = float(msg.z)
            self.t_rx = time.time()

    def send(self):
        now = time.time()
        with self.lock:
            x = self.x_in
            z = self.z_in
            t = self.t_rx

        # deadman: no publisher -> stop, and keep stopping
        if t == 0.0 or (now - t) > self.deadman:
            x = 0.0
            z = 0.0
            if not self.was_dead and t != 0.0:
                self.get_logger().warn('no /vel_to_car for %.2fs -> commanding 0'
                                       % (now - t))
            self.was_dead = True
        else:
            self.was_dead = False

        if x < 0.0:
            # read live so rev_gain can be tuned with ros2 param set, no restart
            x *= float(self.get_parameter('rev_gain').value)

        self._write(build_frame(x, z))

    def report(self):
        if self.ser is None:
            self.get_logger().error('SERIAL DOWN -- nothing is reaching the cart')
            return
        if not self.verbose and self.sent == 0:
            self.get_logger().warn('nothing sent to the cart yet')
            return
        with self.lock:
            age = (time.time() - self.t_rx) if self.t_rx else 9.99
        x = self.x_in if age <= self.deadman else 0.0
        z = self.z_in if age <= self.deadman else 0.0
        xa = x * float(self.get_parameter('rev_gain').value) if x < 0.0 else x
        self.get_logger().info(
            'in x=%+.3f z=%+.3f age=%.2f | out x=%+.3f | wire %s'
            % (x, z, age, xa, self.bytes_last.hex(' ')))


def main(args=None):
    rclpy.init(args=args)
    node = Driver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node._write(build_frame(0.0, 0.0))
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
