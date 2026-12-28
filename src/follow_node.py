#!/usr/bin/env python3
"""
follow_node.py -- follow controller on the RDK X5 (project 2)

Input : MaixCAM-Pro -> X5, UDP JSON on port 5000
    {"seq":12,"t":1766.1,"yaw":0.0,"us":[0,0,0],"lost":0,
     "objs":[{"c":0,"p":0.91,"x":280,"y":0,"w":86,"h":203,"d":1443}]}

    The camera ended up LEVEL, so its own ground ranging is dead (d is always
    -1). Distance is derived here from the foot row instead.

Output: /vel_to_car  interfaces/msg/Vel   (float32 x / y / z)
    x = linear  m/s    positive = forward
    z = angular rad/s  positive = turn RIGHT (this chassis, measured)

Usage:
    python3 follow_node.py --dry    parse only, publish nothing (run first)
    python3 follow_node.py          live follow
    python3 follow_node.py --step   square wave for the motor, no camera

NOTE 1: only one node may publish /vel_to_car at a time.
        check: ros2 topic info /vel_to_car -v | grep -i "publisher count"

NOTE 2: car_driver has no watchdog. This node keeps publishing 0 when there
        is no data and never exits silently.
"""

import argparse
import json
import math
import socket
import threading
import time

import rclpy
from rclpy.node import Node
from interfaces.msg import Vel

IMG_W = 640

# ==================== camera geometry ====================
# The lens was pushed from 6.5 deg down to level by vibration (2026-12-26).
# With a level camera the foot row gives distance directly:
#     d[m] = f * cam_h / (yb - v0)
# Calibrated against two tape-measured points, so the two constants below are
# all that matters -- PSI is irrelevant now.
FY_PX           = 609.8   # focal length in px, re-solved
CAM_H_M        = 0.123     # lens height above ground, metres
YB_V0           = 237.0   # ground row, re-solved
D_MAX_CAM      = 3.50      # clamp for very far targets

# ==================== follow behaviour ====================
D_KEEP         = 1.40      # desired follow distance, metres
D_NEAR         = 1.05      # closer than this -> back off
D_DEAD         = 0.18      # half width of the dead band (was 0.18; tighter = stops closer)
V_MAX          = 0.30      # max forward speed, m/s (was 0.18)
V_BACK         = 0.25      # reverse speed, deliberately above V_MAX
KV             = 1.10      # distance error -> speed (was 0.55)
T_PRED         = 0.40      # seconds of look-ahead; brakes early, kills overshoot
ACC_LIM        = 0.50      # m/s^2 ramp limit for forward motion (feels right)
ACC_BACK       = 2.50      # m/s^2 ramp limit for backward motion (must be crisp)
BACK_IN        = 0.10      # start reversing when the person is this much too close
BACK_OUT       = 0.00      # stop reversing when the error is back inside this band
BACK_LEAD      = 0.10      # s; how far ahead to look while reversing (own speed x this)
CLOSE_WIN       = 1.20   # s; window longer than one chassis rock period
CLOSE_RATE      = 0.18   # m/s; closing faster than this is a real walk-in
BACK_HARD       = 0.95   # m; reverse unconditionally below this
TAU_D_NEAR     = 0.20      # fast distance filter, used only by the backward branch
YB_MED_N       = 9         # frames of median on the foot row (odd number)
TOO_CLOSE_STEER = 0.80     # closer than this, the heading command is unreliable
CLOSE_STEER_SCALE = 0.25   # ... so scale it down instead of trusting it

W_MAX          = 0.60      # max angular speed, rad/s
KW             = 1.40      # lateral offset -> angular speed
X_DEAD         = 0.05      # lateral dead band, normalised

TAU_D          = 0.45      # low pass on distance, seconds (was 0.80)
TAU_X          = 0.22      # low pass on lateral offset
TAU_DD         = 0.35      # low pass on the closure rate

# ==================== multi-person handling ====================
# Lock the FIRST person seen and ignore everyone else from then on.  The lock
# is released only when the locked box has been missing for LOST_HOLD seconds;
# then the next person to appear becomes the new target.
# The camera sends no tracking id, so "the same person" has to be recognised by
# where the box is heading and how big it is.
LOCK_X_TOL     = 0.12      # allowed distance between the box and its predicted position
LOCK_AREA_LO   = 0.60      # ... and its area may change by this factor between frames
LOCK_AREA_HI   = 1.70

# ==================== link and safety ====================
UDP_PORT       = 5000
PKT_TIMEOUT    = 0.30
LOST_HOLD      = 0.50
SEARCH_W       = 1.20      # rad/s, in-place spin; 0.30 was far too slow
SEARCH_FLIP    = 3.00      # s; still lost after this -> sweep the other way
SEARCH_TIMEOUT = 6.00
USE_US         = False
US_STOP_MM     = 250
# =========================================================


def clamp(x, lo, hi):
    return lo if x < lo else (hi if x > hi else x)


class FollowNode(Node):
    def __init__(self, dry=False, step=False):
        super().__init__("follow_node")
        self.dry = dry
        self.step = step

        # default QoS (RELIABLE, depth 10).
        # car_driver subscribes RELIABLE; a BEST_EFFORT publisher is silently dropped.
        self.pub = self.create_publisher(Vel, "/vel_to_car", 10)

        # ---- shared with the rx thread ----
        self.lock = threading.Lock()
        self.pkt = None
        self.pkt_t = 0.0
        self.n_rx = 0

        # ---- filter state ----
        self.d_f = None
        self.d_fast = None
        self.yb_hist = []
        self.backing = False
        self.d_prev = None
        self.ddot_f = 0.0
        self.x_f = 0.5
        self.t_prev = time.time()
        self.t_seen = 0.0
        self.seen_any = False
        self.last_x = 0.5      # normalised centre where the target was last seen

        # ---- target lock (multi-person) ----
        self.tgt = None        # {"x": centre, "a": area, "v": centre speed}

        # ---- output state ----
        self.v_out = 0.0
        self.v_cmd = 0.0
        self.w_cmd = 0.0
        self.state = "INIT"
        self.n_obj = 0

        self.running = True
        if not step:
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self.sock.bind(("0.0.0.0", UDP_PORT))
            self.sock.settimeout(0.2)
            self.th = threading.Thread(target=self._rx_loop, daemon=True)
            self.th.start()
            self.get_logger().info("UDP listening on 0.0.0.0:%d" % UDP_PORT)
        else:
            self.sock = None

        self.create_timer(1.0 / 30.0, self._tick)
        self.create_timer(1.0, self._log)
        self.get_logger().info(
            "D_KEEP=%.2f D_NEAR=%.2f D_DEAD=%.2f V_MAX=%.2f KV=%.2f T_PRED=%.2f dry=%s"
            % (D_KEEP, D_NEAR, D_DEAD, V_MAX, KV, T_PRED, dry))

    # ---------------- udp rx thread ----------------
    def _rx_loop(self):
        while self.running:
            try:
                data, _ = self.sock.recvfrom(4096)
            except socket.timeout:
                continue
            except OSError:
                break
            try:
                obj = json.loads(data.decode("utf-8", "ignore"))
            except Exception:
                continue
            with self.lock:
                self.pkt = obj
                self.pkt_t = time.time()
                self.n_rx += 1

    # ---------------- publish ----------------
    def _send(self, v, w):
        # internal: w > 0 = turn LEFT (ROS standard)
        # hardware: Vel.z > 0 = turn RIGHT
        # measured on the car 2026-12-26: z=+0.20 turned RIGHT, so flip here
        z = -w
        self.v_cmd = v
        self.w_cmd = z
        if self.dry:
            return
        m = Vel()
        m.x = float(v)
        m.y = 0.0
        m.z = float(z)
        self.pub.publish(m)

    def _reset_filters(self):
        self.d_f = None
        self.d_fast = None
        self.yb_hist = []
        self.backing = False
        self.d_prev = None
        self.ddot_f = 0.0
        self.x_f = 0.5
        self.v_out = 0.0

    # ---------------- multi-person target selection ----------------
    @staticmethod
    def _area(o):
        return o.get("w", 0) * o.get("h", 0)

    @staticmethod
    def _cx(o):
        return (o.get("x", 0) + o.get("w", 0) / 2.0) / float(IMG_W)

    def _pick_target(self, objs, dt):
        """Lock the first person seen, then hold that lock.

        Returns None when the locked person is not in this frame -- even if
        other people are walking around.  Nobody steals the lock by being
        bigger or closer; that is the whole point.

        Matching is by dead reckoning: the box is expected where the locked
        person was heading, not merely where it was last seen.  Without that,
        two people walking past each other look identical for a few frames and
        the lock silently hops over.
        """
        if self.tgt is None:
            # nobody locked yet: the first frame with a person takes the one
            # with the largest box (closest to the car)
            o = max(objs, key=self._area)
            self.tgt = {"x": self._cx(o), "a": max(self._area(o), 1.0), "v": 0.0}
            return o

        pred = self.tgt["x"] + self.tgt["v"] * dt
        best, best_err = None, 1e9
        for o in objs:
            cx = self._cx(o)
            ar = self._area(o) / self.tgt["a"]
            if ar < LOCK_AREA_LO or ar > LOCK_AREA_HI:
                continue
            err = abs(cx - pred)
            if err > LOCK_X_TOL:
                continue
            if err < best_err:
                best, best_err = o, err

        if best is None:
            return None

        cx = self._cx(best)
        vx = (cx - self.tgt["x"]) / max(dt, 1e-3)
        self.tgt["v"] += 0.5 * (vx - self.tgt["v"])
        self.tgt["x"] = cx
        self.tgt["a"] = max(self._area(best), 1.0)
        return best

    # ---------------- 30 Hz main loop ----------------
    def _tick(self):
        now = time.time()
        dt = clamp(now - self.t_prev, 1e-3, 0.2)
        self.t_prev = now

        # square wave self test: 2 s stop, 2 s forward
        if self.step:
            phase = int(now / 2.0) % 2
            self._send(0.10 if phase else 0.0, 0.0)
            self.state = "STEP"
            return

        with self.lock:
            pkt = self.pkt
            ts = self.pkt_t

        # 1) link timeout -- keep publishing 0, never go silent
        if pkt is None or (now - ts) > PKT_TIMEOUT:
            self._reset_filters()
            self._send(0.0, 0.0)
            self.state = "NO PKT"
            return

        objs = pkt.get("objs") or []
        self.n_obj = len(objs)

        # 2) find the locked person.  None covers both "empty frame" and
        #    "the frame only contains strangers" -- both mean the target is gone.
        o = self._pick_target(objs, dt) if objs else None

        if o is None:
            gap = now - self.t_seen
            if gap > LOST_HOLD:
                self.tgt = None          # release the lock; next person gets it
                self.d_hist = []
            if not self.seen_any or gap <= LOST_HOLD:
                self._send(0.0, 0.0)
                self.state = "LOST-HOLD"
            elif gap <= LOST_HOLD + SEARCH_TIMEOUT:
                # spin in place toward the side the target disappeared on:
                # it left through the right edge -> turn right, and vice versa.
                # If it is still gone after SEARCH_FLIP seconds the guess was
                # wrong, so sweep back the other way instead of hunting a
                # full circle in the same direction.
                s = -1.0 if self.last_x > 0.5 else 1.0
                if (gap - LOST_HOLD) > SEARCH_FLIP:
                    s = -s
                self._send(0.0, s * SEARCH_W)
                self.state = "SEARCH-R" if s < 0.0 else "SEARCH-L"
            else:
                self._send(0.0, 0.0)
                self.state = "SEARCH-OUT"
            return

        self.seen_any = True
        self.t_seen = now

        xc = self._cx(o)
        self.last_x = xc           # kept after the target is lost, drives SEARCH
        yb = o.get("y", 0) + o.get("h", 0)
        self.y_top = o.get("y", 0)
        self.box_h = o.get("h", 0)

        # 3.4) median on the foot row first.  A single frame of box jitter is
        # worth 16 cm at 1.3 m; the median throws the spikes away without the
        # lag a low pass would add.
        self.yb_hist.append(yb)
        if len(self.yb_hist) > YB_MED_N:
            self.yb_hist.pop(0)
        yb_m = sorted(self.yb_hist)[len(self.yb_hist) // 2]

        # 3.5) distance from the foot row (camera is level, its own d is dead)
        denom = yb_m - YB_V0
        if denom > 6.0:
            d_raw = min(FY_PX * CAM_H_M / denom, D_MAX_CAM)
        else:
            d_raw = D_MAX_CAM

        # 4) low pass on distance.  Keeps the original 0.45 s lag and feeds the
        # forward branch only -- it is what makes the car roll in smoothly and
        # settle near D_KEEP instead of stopping at the edge of the band.
        if self.d_f is None:
            self.d_f = d_raw
        else:
            a = 1.0 - math.exp(-dt / TAU_D)
            self.d_f += a * (d_raw - self.d_f)

        # 4.2) second, fast filter, read by the backward branch only.
        # "A person is walking at me" must be answered in ~0.1 s; with 0.45 s
        # of lag the car kept crawling forward straight into them.
        if self.d_fast is None:
            self.d_fast = d_raw
        else:
            a = 1.0 - math.exp(-dt / TAU_D_NEAR)
            self.d_fast += a * (d_raw - self.d_fast)

        # 4.5) closure rate, positive = moving away
        if self.d_prev is None:
            d_dot = 0.0
        else:
            d_dot = (self.d_f - self.d_prev) / dt
        self.d_prev = self.d_f
        a2 = 1.0 - math.exp(-dt / TAU_DD)
        self.ddot_f += a2 * (d_dot - self.ddot_f)

        # look-ahead: brake early when closing, never accelerate, and cap the
        # correction so that yb noise cannot swing the command
        corr = clamp(T_PRED * min(self.ddot_f, 0.0), -0.25, 0.0)
        d_ctrl = max(0.30, self.d_f + corr)
        d_ctrl_fast = max(0.30, self.d_fast + corr)

        # 5) low pass on lateral offset
        a = 1.0 - math.exp(-dt / TAU_X)
        self.x_f += a * (xc - self.x_f)

        # 6) angular: target on the right -> turn right
        ex = self.x_f - 0.5
        if abs(ex) < X_DEAD:
            w = 0.0
        else:
            w = -KW * (ex - math.copysign(X_DEAD, ex))
        w = clamp(w, -W_MAX, W_MAX)

        d_keep = D_KEEP


        # 6.5) at arm's length the box fills the frame and its centre swings by
        # tens of pixels on noise alone.  Steering on that made the car swerve
        # sideways when someone got within ~15 cm, so back off the heading and
        # let the reverse branch do the work.
        if d_ctrl_fast < TOO_CLOSE_STEER:
            w *= CLOSE_STEER_SCALE

        # 7) linear speed, split into two branches on purpose.
        # Forward: smooth filter, original gain, original 12 cm band -- that
        # part already felt right on the car, so it is left alone.
        # Backward: fast filter, 5 cm band -- a person walking at the car has
        # to be answered in about a tenth of a second, not faded in.
        e = d_ctrl - d_keep
        e_fast = d_ctrl_fast - d_keep

        # backward: a latch, not a proportional law.  The range signal carries
        # +-5 cm of jitter even after the median, so any gain that is fast
        # enough to feel responsive is also fast enough to make the whole car
        # shudder.  Latch in at 8 cm of error, drop out at zero, and drive the
        # reverse at one fixed speed.
        # The range reading trails the real distance by ~15 cm at 0.45 m/s
        # (median window + low pass).  Without a lead term the car keeps
        # reversing until the lag has unwound, which is a 30 cm overshoot.
        # ---- walking in, or just rocking? ----
        # The chassis holds its balance by rocking 2-4 cm at about 0.7 s
        # per cycle, and the camera rides along, so the reading sweeps the
        # whole dead band once per cycle.  Over a window LONGER than one
        # rock period that sweep cancels out (net displacement is zero),
        # while a person walking in keeps pushing the same direction.
        if not hasattr(self, "d_hist"):
            self.d_hist = []
        self.d_hist.append((now, d_ctrl_fast))
        while len(self.d_hist) > 2 and (now - self.d_hist[0][0]) > CLOSE_WIN:
            self.d_hist.pop(0)
        trend = 0.0
        if len(self.d_hist) > 5:
            t0, d0 = self.d_hist[0]
            span = now - t0
            if span > 0.6 * CLOSE_WIN:
                trend = (d_ctrl_fast - d0) / span
        closing = trend < -CLOSE_RATE

        d_back = d_ctrl_fast + max(-self.v_out, 0.0) * BACK_LEAD
        if self.backing:
            if d_back > d_keep - BACK_OUT:
                self.backing = False
        elif (e_fast < -BACK_IN and closing) or d_ctrl_fast < BACK_HARD:
            self.backing = True

        if self.backing:
            v = -V_BACK
            st = "NEAR" if d_ctrl_fast < D_NEAR else "BACK"
        elif e > 0.0:
            if e < D_DEAD:
                v, st = 0.0, "HOLD"
            else:
                v = clamp(KV * (e - D_DEAD), 0.0, V_MAX)
                st = "FWD"
        else:
            v, st = 0.0, "HOLD"

        # 8) slow down while turning hard
        if abs(w) > 0.6 * W_MAX:
            v *= 0.4

        # 9) ultrasonic guard (skipped while USE_US is False)
        if USE_US:
            us = pkt.get("us", [])
            valid = [u for u in us if u and u > 0]
            if valid and min(valid) < US_STOP_MM:
                v = 0.0
                st += "+US"

        # 10) ramp limit: forward trickles up, backward snaps up.
        # Crossing from +0.30 to -0.45 at 0.50 m/s^2 took 1.5 s of nothing
        # happening; at 2.50 m/s^2 it is 0.30 s.
        # note: braking is judged on where the output is going, not on the sign
        # of the target.  A target of 0 while reversing used to fall through to
        # ACC_LIM and take 0.9 s to unwind, which is what made the car sail past
        # the stop point.
        lim = (ACC_BACK if (v < 0.0 or self.v_out < 0.0) else ACC_LIM) * dt
        dv = clamp(v - self.v_out, -lim, lim)
        v = self.v_out + dv
        self.v_out = v

        self._send(v, w)
        self.state = st

    # ---------------- 1 Hz log ----------------
    def _log(self):
        age = time.time() - self.pkt_t if self.pkt_t else 9.99
        d = "--" if self.d_f is None else "%.2f" % self.d_f
        self.get_logger().info(
            "[%s] d=%s dd=%+.2f x=%.2f v=%+.2f w=%+.2f yt=%3d h=%3d age=%.2f rx=%d n=%d%s"
            % (self.state, d, self.ddot_f, self.x_f, self.v_cmd, self.w_cmd,
               getattr(self, "y_top", 0), getattr(self, "box_h", 0),
               age, self.n_rx, self.n_obj, "  DRY" if self.dry else ""))


    def stop_all(self):
        self.running = False
        try:
            self._send(0.0, 0.0)
        except Exception:
            pass


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dry", action="store_true", help="parse only, publish nothing")
    ap.add_argument("--step", action="store_true", help="square wave, no camera needed")
    args = ap.parse_args()

    rclpy.init()
    node = FollowNode(dry=args.dry, step=args.step)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_all()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
