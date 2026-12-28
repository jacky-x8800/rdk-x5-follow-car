# Chassis serial protocol

The cart's balance board takes an 11-byte frame at 115200 8N1 and **never
answers**. That single fact shapes the whole project: there is no wheel
feedback, no odometry, no error to read — so every velocity in
`follow_node.py` is open loop, and the only thing that can notice a mistake is
the camera.

Device: `/dev/serial/by-id/usb-1a86_USB_Single_Serial_5896113354-if00`
(CH340 bridge; the by-id path is used so that `/dev/ttyUSB0` renumbering after
a replug does not matter).

## Frame

| byte | value | meaning |
|---|---|---|
| 0 | `0x7B` | header |
| 1 | `0x00` | always 0 |
| 2 | `0x00` | always 0 |
| 3 | `x >> 8` | linear, signed int16, big endian, unit 0.001 m/s |
| 4 | `x & 0xFF` | |
| 5 | `0x00` | y, always 0 |
| 6 | `0x00` | |
| 7 | `z >> 8` | angular, signed int16, big endian, unit 0.001 rad/s |
| 8 | `z & 0xFF` | |
| 9 | XOR of bytes 0..8 | checksum |
| 10 | `0x7D` | tail |

Signs, measured on the actual cart on 2026-12-26:

* **`x > 0` drives forward**, `x < 0` backward.
* **`z > 0` turns RIGHT.** This is the opposite of the ROS convention, so the
  flip happens once, in `driver_local._send`: `z = -w`, where `w` is positive
  left inside the controller. There is exactly one place in the code base that
  performs this negation — converting in two places is how a sign bug survives
  testing.

Worked example, `x = +0.450 m/s`, `z = 0`:

```
7b 00 00 01 c2 00 00 00 00 b8 7d
                                ^^ checksum = 7b^00^00^01^c2^00^00^00^00 = b8
```

## Why `driver_local.py` instead of the stock `car_driver`

`car_driver` and `interfaces` are installed inside the colcon workspace
`~/ros_ws`. That workspace is shared with the first project and must keep
building exactly as it was. So this repo ships a **standalone** node that lives
in the deploy directory and is started with `python3`, needing nothing but
`interfaces.msg.Vel` from the workspace. Six concrete reasons it is not simply
the stock driver:

1. **`rev_gain`** — a per-chassis factor applied to negative `x` only. This
   cart delivers less speed per unit of negative set-point than per positive.
   Compensating here rather than raising `V_BACK` in the follower matters:
   the follower's brake lead is `speed * BACK_LEAD`, so raising `V_BACK`
   lengthens the lead by the same factor and cancels itself. Here the
   compensation happens *after* that maths, which therefore stays valid.
   Read live via `get_parameter`, so it can be tuned with
   `ros2 param set` without a restart.
2. **50 Hz instead of 10 Hz.** The follower runs at 30 Hz and ramps its output;
   feeding a ramp into a 10 Hz latch samples it in 100 ms steps and adds up to
   100 ms of pure latency.
3. **`int(round())` instead of `int()`.** `msg.x` is float32: 0.45 arrives as
   0.449999988, and truncation turned that into 449 instead of 450.
4. **Clamping to int16.** The original packed `x * 1000` straight into two
   bytes, so any |x| above 32.767 m/s silently flipped the sign.
5. **Deadman.** If `/vel_to_car` goes quiet for `deadman` seconds (default
   0.30, run with 0.5) the cart is commanded 0 and *kept* at 0. The original
   latched the last command forever: killing the follower mid-reverse left the
   cart reversing across the room.
6. **Write failures do not kill the node.** It reopens the port every
   2 s and resumes when the device comes back, instead of dying at the first
   unplug.

## Rules of operation

* Only **one** publisher on `/vel_to_car` at a time. Check with
  `ros2 topic info /vel_to_car -v | grep -i "publisher count"`. Two publishers
  means two nodes arithmetically fighting over the same serial port.
* Never run `ros2 run car_driver driver` and `driver_local.py` together.
* Silence is not a stop: the deadman handles it, but the follower also
  publishes zero continuously rather than going quiet when it has nothing to
  do.
* The board starts balancing the instant it is powered. Do not test with the
  wheels off the ground, and do not walk away from a powered cart.

## Parameters

| parameter | default | note |
|---|---|---|
| `port` | the by-id path above | |
| `baud` | 115200 | |
| `rate_hz` | 50.0 | |
| `rev_gain` | 1.00 | negative `x` multiplier; tune per chassis |
| `deadman` | 0.30 | seconds of silence before forcing 0 |
| `verbose` | false | per-command logging |

```bash
python3 ~/ros_ws2/src/driver_local.py \
    --ros-args -p rev_gain:=1.0 -p deadman:=0.5
```
