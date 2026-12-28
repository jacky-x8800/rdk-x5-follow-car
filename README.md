# rdk-x5-follow-car  
**English** | [简体中文](README.zh-CN.md)

A two-wheel self-balancing cart that follows a person around, built on a
**D-Robotics RDK X5** (ROS 2 Humble) with a **MaixCAM-Pro** doing the person
detection. Second project of the same cart; the first one (gesture-driven
motion) lives in [rdk-x5-gesture-car](https://github.com/jacky-x8800/rdk-x5-gesture-car).

The cart keeps 1.4 m behind you, backs off when you walk into it, turns to keep
you centred, spins in place to find you after losing you, and ignores other
people once it has locked onto one.

<img src="docs/images/cart-rig.jpg" width="420" alt="the cart">

## Demo

https://github.com/user-attachments/assets/5e1142c9-9d35-49e5-b9ee-3f7727a71e8b

*One person, flat floor, indoor light, no obstacles: the cart holds 1.4 m behind
the person, backs off when they walk in, and spins in place to re-acquire after
the frame is lost. 21 s, unedited.*

```mermaid
flowchart TB
    subgraph CAM["MaixCAM-Pro · SG2002"]
        C["camera 640x480<br/>yolov8n on NPU<br/>person boxes out"]
    end
    subgraph X5["RDK X5 · ROS 2 Humble"]
        F["follow_node.py  30 Hz<br/>foot-row ranging<br/>filters + control law"]
        G["driver_local.py  50 Hz<br/>/vel_to_car to 11-byte frame"]
    end
    C -->|"UDP :5000, JSON 15 Hz"| F
    F -->|"/vel_to_car"| G
    G -->|"serial 115200 8N1"| CH["balance chassis<br/>x = m/s, z = rad/s"]
```

USB camera (UVC, mounted upside down): `/dev/video0` -> `usb_cam` ->
`rotate180.py` -> `/image_raw_upright` -> `web_video_server` :8080
(browser preview only).

## Control flow, one tick at 30 Hz

Each tick runs the two halves below in this order; the label on the left of each
box is the state name the 1 Hz log line prints. Every failure path in the first
half returns early and publishes zero (or an in-place spin), so the second half
only runs when a person is actually in the frame. Where one box lists several
states, they share the same position in the tick and the condition that picks
between them is written beside the name.

**Half 1 - link and target lock**

```mermaid
flowchart TB
    A["S0  INIT"] --> B{"packet age<br/>≤ 0.30 s ?"}
    B -->|"no"| C["S1  NO PKT<br/>v = 0, filters reset"]
    B -->|"yes"| D{"locked person<br/>in frame ?"}
    D -->|"no"| E["S2  LOST-HOLD    gap ≤ 0.50 s<br/>S3  SEARCH    gap ≤ 6.5 s, w = ±1.20 rad/s<br/>S4  SEARCH-OUT    beyond 6.5 s<br/>all three: v = 0"]
    D -->|"yes"| J["S5  RANGE<br/>yb median of 9<br/>d, e = d - 1.40"]
```

**Half 2 - motion law**

```mermaid
flowchart TB
    K["S5  RANGE<br/>e = d - 1.40"] --> L{"reverse latch<br/>engaged ?"}
    L -->|"yes"| M["S6  BACK / NEAR<br/>v = -0.25 m/s<br/>until d_back ≥ 1.40 m"]
    L -->|"no"| N["S7  HOLD    e ≤ 0.18 m, v = 0<br/>S8  FWD    v = 1.1 · (e - 0.18), cap 0.30 m/s"]
    M --> R["S9  OUT<br/>w x 0.25 below 0.80 m<br/>ramp, publish /vel_to_car"]
    N --> R
```

The reverse branch (S6) is a latch, not a proportional law: it engages on 10 cm
of error *and* a closing trend measured over a 1.20 s window, and only lets go
when the lead-compensated error reaches zero. That two-part condition is what
separates "the person is walking at the cart" from "the chassis is rocking",
which the raw reading alone cannot tell apart.

## Repo layout

```
src/follow_node.py          the controller: UDP in, /vel_to_car out
src/driver_local.py         /vel_to_car -> serial, standalone (no colcon build)
src/camera_640.launch.py    usb_cam + rotate180 + web_video_server
src/rotate180.py            flips the upside-down camera to /image_raw_upright
tools/calib2.py             two-point calibration of the range equation
tools/cruise.py             hold one fixed velocity for N seconds (bench)
tools/follow_probe.py       print the UDP packets, no ROS needed (bench)
maixcam/follow_tx.py        camera side: yolo + UDP sender  (runs on MaixCAM)
interfaces/msg/Vel.msg      float32 x / y / z
docs/follow-design.md       ranging math, filters, control law, measurements
docs/chassis-protocol.md    the serial frame and why this driver exists
docs/images/                two photos and the calibration figure
```

## Hardware

| Part | Note |
|---|---|
| RDK X5 | Ubuntu 22.04 + ROS 2 Humble, 4x A55 + 2x A78 |
| MaixCAM-Pro | SG2002, yolov8n int8 on the NPU, ~15 fps at 640x480 |
| Balance chassis | two-wheel self-balancing, torque-mode serial input |
| USB-serial | CH340 (`1a86:...`), `/dev/serial/by-id/usb-1a86_USB_Single_Serial_*` |
| USB camera | UVC MJPEG 640x480@30, lens **0.123 m** above the floor, mounted upside down |
| WiFi | both boards on the same 2.4 GHz AP |

The camera sits low on purpose: the field of view has to contain the person's
feet for the ranging to work. See `docs/follow-design.md` for why.

## Install

```bash
sudo apt install ros-humble-usb-cam ros-humble-web-video-server ros-humble-cv-bridge
mkdir -p ~/ros_ws2
cp -r src tools maixcam docs interfaces ~/ros_ws2/
```

`follow_node.py` imports `interfaces.msg.Vel`. If you already have that package
from the other project, you are done. Otherwise build the copy in this repo:

```bash
mkdir -p ~/ros_ws/src && cp -r interfaces ~/ros_ws/src/
cd ~/ros_ws && colcon build --packages-select interfaces
source ~/ros_ws/install/setup.bash
```

Every terminal that runs a node needs both:

```bash
source /opt/ros/humble/setup.bash
source ~/ros_ws/install/setup.bash
```

The camera side: copy `maixcam/follow_tx.py` to `/root/follow_tx.py` on the
MaixCAM, set `PEER = ("<cart IP>", 5000)`, run it from MaixVision.

## Calibrate before the first run

The distance comes from the row where the person's feet touch the frame,
`d = f*H / (yb - YB_V0)`. `YB_V0` is specific to how the camera is bolted on,
so measure it once and after every mechanical touch:

```bash
pkill -f follow_node.py                       # the tool binds :5000 itself
python3 ~/ros_ws2/tools/calib2.py             # stand at 1.00 m, then 2.50 m
```

It prints `YB_V0`, `f*H` and the blind spot, offers to write the numbers back
(it backs the file up first), then runs a five-point check at
0.60 / 1.00 / 1.50 / 2.00 / 2.50 m. A `f*H shift` above 15 % means the lens
physically moved, not just the pitch.

## Run

Four terminals, in this order.

```bash
# 1 camera + preview
ros2 launch ~/ros_ws2/src/camera_640.launch.py
#    preview: http://<cart ip>:8080/  topic /image_raw_upright

# 2 chassis driver (50 Hz, deadman 0.5 s)
python3 ~/ros_ws2/src/driver_local.py --ros-args -p deadman:=0.5

# 3 follower, parser only -- check the numbers first
python3 ~/ros_ws2/src/follow_node.py --dry

# 4 follower, live
python3 ~/ros_ws2/src/follow_node.py
```

Do **not** run `ros2 run car_driver driver` and `driver_local.py` together:
they fight over the same serial port. Only one node may publish `/vel_to_car`
at a time; check with

```bash
ros2 topic info /vel_to_car -v | grep -i "publisher count"
```

Stop in this order: follower `Ctrl-C` (publishes zero), then the driver, then
the camera. The chassis keeps balancing while powered, so hold it.

## Bench tools

```bash
python3 ~/ros_ws2/tools/follow_probe.py            # UDP alive? d sane?
python3 ~/ros_ws2/tools/cruise.py 0.20 3           # forward 0.20 m/s, 3 s
python3 ~/ros_ws2/tools/cruise.py -0.20 3          # reverse, measure the tape
python3 ~/ros_ws2/src/follow_node.py --step        # square wave, no camera
```

`cruise.py` exists to tell "the command is too small" apart from "the command
stream is chopped": it publishes one constant value at 50 Hz and never
interrupts it.

## Tuning

All of these are at the top of `src/follow_node.py`.

| Constant | Value | What it does |
|---|---|---|
| `D_KEEP` | 1.40 m | standing follow distance |
| `D_DEAD` | 0.18 m | dead band half width around `D_KEEP` |
| `V_MAX` / `V_BACK` | 0.30 / 0.25 m/s | forward / reverse speed |
| `KV` | 1.10 | distance error -> speed |
| `T_PRED` | 0.40 s | look-ahead; brakes early, kills overshoot |
| `ACC_LIM` / `ACC_BACK` | 0.50 / 2.50 m/s² | forward trickles up, reverse snaps up |
| `BACK_IN` / `BACK_LEAD` | 0.10 m / 0.10 s | reverse latch and its lead term |
| `CLOSE_WIN` / `CLOSE_RATE` | 1.20 s / 0.18 m/s | "walking in" vs "the cart rocking" |
| `W_MAX` / `KW` / `X_DEAD` | 0.60 / 1.40 / 0.05 | heading loop |
| `TOO_CLOSE_STEER` | 0.80 m | below this, heading command is scaled to 25 % |
| `FY_PX` / `CAM_H_M` / `YB_V0` | 609.8 / 0.123 / 237.0 | ranging, per-cart |
| `LOST_HOLD` / `SEARCH_W` | 0.50 s / 1.20 rad/s | search behaviour |

## Known limitations

* **No odometry.** The chassis serial port is write-only, so there is no wheel
  feedback anywhere. Every velocity is open loop; the only feedback is the
  camera.
* **Single-frame detector.** The camera sends boxes without tracking ids, so
  "the same person" is matched by position prediction and box area. Once the
  locked person leaves the frame for more than 0.5 s the car spins to search,
  and **the first person it then sees becomes the new target** — a passer-by
  can be picked up during that window.
* **Range noise.** The reading carries ±5 cm of jitter and lags by ~15 cm at
  0.45 m/s. Both are handled by the median, the low pass and the lead terms,
  not by gain.
* **Blind spot below ~0.32 m.** The foot row leaves the bottom of the frame.
* Distance is a single geometric cue. It is good enough to hold 1.4 m, not good
  enough to be a safety device.

## Safety

* The chassis balances the moment it is powered. **Never test with the wheels
  off the ground**, and never leave it standing unattended.
* Keep a hand on the cart for every first run of a new parameter set.
* `driver_local.py` has a deadman: 0.5 s of silence on `/vel_to_car` commands
  zero and holds zero. `Ctrl-C` on the follower is therefore a real stop.
* The ultrasonic input in the packet is parsed but disabled (`USE_US = False`);
  the sensor on this cart is too noisy to gate motion with.

## Acknowledgements

Thanks to [@lixiaoming909](https://github.com/lixiaoming909) and
[@cj210217-byte](https://github.com/cj210217-byte), who helped with the range
calibration: walking the tape, holding the 1.00 m and 2.50 m marks while the
foot-row numbers were read out, and running the five-point re-check afterwards.
The final `YB_V0 = 237.0` in `src/follow_node.py` and the calibration figure in
`docs/follow-design.md` both come out of those sessions.

## License

MIT, see [LICENSE](LICENSE).

