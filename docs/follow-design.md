# Follow design

Everything the controller does, and the numbers it was tuned against. Written
after the fact from the logs, so the constants below are the ones that survived
on the real cart, not the ones that looked good on paper.

## 1. What the camera sends

The MaixCAM-Pro runs `yolov8n` on its NPU at 640x480 and sends one JSON packet
per detection frame over UDP to port 5000, at about 15 Hz:

```json
{"seq": 1731, "t": 1766.1, "yaw": 0.0, "us": [0, 0, 0], "lost": 0,
 "objs": [{"c": 0, "p": 0.91, "x": 280, "y": 0, "w": 86, "h": 203, "d": -1}]}
```

| key | meaning |
|---|---|
| `x, y, w, h` | person box in pixels, `y + h` is the foot row |
| `p` | detector confidence |
| `d` | camera-side distance in mm, **always -1** on this rig |
| `us` | three ultrasonic channels, unused |
| `lost` | frames since the last detection, camera side |

`d` is -1 because the camera ended up level after vibration, so its own
ground-projection ranging has no solution. All distance is computed on the X5.

Only the largest-area box is used if several are sent. The controller never
trusts a packet older than `PKT_TIMEOUT` (0.30 s), and the receive thread does
nothing but parse and stamp.

## 2. Ranging from the foot row

The lens is **0.123 m** above the floor and looks slightly down. A point at
distance `d` on the ground projects to image row

```
yb = YB_V0 + f * H / d
```

so inverting it gives

```
d = f*H / (yb - YB_V0)
```

where `f*H = FY_PX * CAM_H_M = 609.8 * 0.123 = 75.0 px*m`, and `YB_V0` is the
row where the ground would be at infinity. Both are per-cart.

<img src="images/cart-rear.jpg" width="380" alt="camera and board stack">

The camera hangs under the board stack, lens 0.123 m above the floor, tilted a
few degrees down. The MaixCAM-Pro points the other way.

`calib2.py` measures the foot row at two tape distances and solves the two
unknowns exactly. On this cart:

| tape | `yb_med` (9-frame median) |
|---|---|
| 1.00 m | 317.0 |
| 2.50 m | 272.0 |

which solved to `f*H = 75.00`, `YB_V0 = 242.0`, and a `f*H` shift of only
**0.8 %** against the older reference. That small shift is what makes the
diagnosis readable: the lens height had not moved, the **pitch** had been
rotated by about 1.9 deg (19 px / 577 px-per-rad), which is exactly what a
single offset constant can absorb. So the far range was re-solved with one
constant only:

```
YB_V0 = 237.0
```

The five-point recheck after that:

| tape | read | error |
|---|---|---|
| 0.60 | 0.61 | +0.01 |
| 1.00 | 0.97 | -0.03 |
| 1.40 | 1.39 | -0.01 |
| 1.50 | 1.50 | 0.00 |
| 1.60 | 1.61 | +0.01 |

Blind spot (`yb` reaching the bottom row 480) is about **0.32 m**, and
`D_MAX_CAM = 3.50 m`.

<img src="images/calibration.png" width="720" alt="calibration: yb vs 1/d, and the five-point residual">

Left: the foot row against `1/d`, which is a straight line — that is the whole
calibration. Right: the five-point check after the single offset was re-solved.
The 3 cm dip at 1.00 m is the box-bottom bias below, not a calibration error.


Two known biases, both accepted rather than corrected: the detector box reaches
a few pixels below the toes, so the reading sits a couple of centimetres closer
than the tape; and, standing within 3.3 m at this lens height, the box top is
clipped by the top of the frame, which is why nothing in the controller may key
off `y` or `h`.

## 3. Filtering

Three stages, each answering a different failure:

1. **9-frame median on `YB_V0`'s input (`yb`)** — kills single-frame detector
   jumps (a box briefly losing the feet). Odd window, ~0.6 s at 15 Hz.
2. **Low pass on distance**, `TAU_D = 0.45 s` for control, plus a second copy
   at `TAU_D_NEAR = 0.20 s` used only by the reverse branch, because a person
   walking into the cart has to be answered in a tenth of a second.
3. **Look-ahead, not gain.** The closure rate `ddot` is low-passed at
   `TAU_DD = 0.35 s` and used as a brake term:

```
corr   = clamp(T_PRED * min(ddot, 0), -0.25, 0)     # T_PRED = 0.40 s
d_ctrl = max(0.30, d_f    + corr)
```

Braking early is what removed the overshoot; raising `KV` never did. The
correction is capped at 25 cm so that range noise cannot swing the command.

## 4. Telling "walking in" from "rocking"

The chassis holds itself upright by rocking 2–4 cm at about 0.7 s per cycle,
and the camera rides along. On a stationary target the reading therefore
sweeps the whole dead band once per cycle, and the derivative of that sweep
looks exactly like somebody walking in — which made the cart reverse whenever
the person stood still.

The fix is a **windowed trend longer than one rock period**:

```
window  CLOSE_WIN  = 1.20 s          (> 0.7 s rock period)
trend   = (d_now - d_oldest) / span
closing = trend < -CLOSE_RATE (0.18 m/s)
```

Over a full rock period the sweep cancels out (net displacement zero); a
person walking in keeps pushing one direction. Result on the cart: 32 seconds
of a person standing at 1.4 m with **zero** spurious `BACK` states.

## 5. Control law

**Forward.** Proportional on the dead-banded error, ramped:

```
e = d_ctrl - D_KEEP            (D_KEEP = 1.40 m, D_DEAD = 0.18 m)
v = clamp(KV * (e - D_DEAD), 0, V_MAX)     KV = 1.10, V_MAX = 0.30 m/s
```

Forward ramps at `ACC_LIM = 0.50 m/s²` so the cart does not lurch.

**Reverse.** A latch, not a proportional law — the range signal carries ±5 cm
of jitter after the median, and any gain fast enough to feel responsive is
also fast enough to make the whole cart shudder.

```
latch IN   : e_fast < -BACK_IN (0.10 m)  and  closing   ,  or  d_ctrl < BACK_HARD (0.95 m)
latch OUT  : d_back > d_keep - BACK_OUT (0.00 m)
d_back     = d_ctrl_fast + max(-v_out, 0) * BACK_LEAD (0.10 s)
v          = -V_BACK (0.25 m/s)     -- deliberately above V_MAX
```

The lead term exists because the reading trails the true distance by ~15 cm at
0.45 m/s; without it the cart keeps reversing until the lag unwinds, which is
a 30 cm overshoot. Reverse ramps at `ACC_BACK = 2.50 m/s²`: crossing from
+0.30 to −0.45 at 0.50 m/s² took 1.5 s of nothing happening.

Braking is judged on **where the output is going**, not on the sign of the
target, otherwise a target of 0 while reversing falls through to the gentle
forward ramp and takes 0.9 s to unwind.

**Heading.**

```
ex = x_f - 0.5                       x_f = low-passed box centre, TAU_X = 0.22 s
w  = -KW * (ex - copysign(X_DEAD, ex))     KW = 1.40, X_DEAD = 0.05, W_MAX = 0.60
```

Below `TOO_CLOSE_STEER = 0.80 m` the heading command is **scaled to 25 %**
instead of being trusted: at arm's length the box fills the frame and its
centre swings by tens of pixels on noise alone, which made the cart swerve
sideways when someone got within ~15 cm. Scaling is right here; reducing `KW`
globally was not (it just made the cart slow to recentre at normal range).

**Turn-and-slow.** Above 60 % of `W_MAX` the linear command is multiplied by
0.4.

## 6. Multi-person locking

The camera sends no tracking ids, so identity is reconstructed:

1. **First lock**: the first frame containing a person takes the largest box.
2. **Hold**: while locked, the box is matched against a dead-reckoned
   prediction of where the locked person was heading (`LOCK_X_TOL = 0.12` in
   normalised x, area may change by `LOCK_AREA_LO..HI = 0.60..1.70`). Nobody
   steals the lock by being bigger or closer — that is the entire point.
3. **Release**: only after `LOST_HOLD = 0.50 s` with no match.
4. **Search**: spin at `SEARCH_W = 1.20 rad/s`, flip direction after
   `SEARCH_FLIP = 3.00 s`, give up after `SEARCH_TIMEOUT = 6.00 s`.

Step 3 is also the known hole: once the lock is released, the *next* person to
appear is taken, so somebody crossing the room during a search can be adopted.
The ordering here is deliberate — the alternative (never re-acquire) strands
the cart.

## 7. State machine

| state | entered when | motion |
|---|---|---|
| `FWD` | `e > D_DEAD` | forward, ramped |
| `HOLD` | inside the dead band, or no fresh packet | zero, still published |
| `BACK` | reverse latch set, target further than `D_NEAR` | −`V_BACK` |
| `NEAR` | reverse latch set, target closer than `D_NEAR` | −`V_BACK` |
| `SEARCH` | no packet or no target for `LOST_HOLD` | spin in place |
| `HOLD+US` | ultrasonic guard tripped (disabled) | zero |

Zero is published continuously when there is nothing to do. The chassis has no
watchdog of its own, so silence is not a stop.

## 8. Measured on the cart

* Follow loop, person walking in and out: `NEAR 0.91–1.01` ->
  `BACK 1.14–1.27` -> `HOLD 1.33–1.51`, i.e. the whole hysteresis ring works
  and settles at 1.4 m.
* Stationary target, 32 s continuous: zero false `BACK` states after the
  trend judge replaced the derivative threshold.
* Packet rate from the camera over WiFi: 15 Hz, no drops at 2 m indoors.

## 9. What did not work

* **Height / box-top as a posture cue.** At 0.123 m lens height a standing
  adult's box top is clipped to row 0 anywhere beyond 3.3 m, so `y`, `h` and
  `h/w` carry no information about stance at the distances that matter. The
  whole branch that tried to detect a crouching person was deleted rather than
  disabled, because a disabled branch still runs and still sends velocity.
* **Raising the detection rate 15 -> 30 Hz.** No change. A single
  `yolov8n` inference at 320x224 costs ~69 ms on the SG2002, so 15 Hz is the
  hardware ceiling, not a configuration mistake.
* **Reducing the steering gain to stop near-range head sway.** It trades
  precision at 1.4 m for comfort at 0.8 m; scaling only inside
  `TOO_CLOSE_STEER` is the local fix.
* **Raising `V_BACK` inside the follower to make reverse feel faster.** It
  lengthens the brake lead by the same factor and cancels itself out. The
  per-chassis compensation now lives in `driver_local.py` (`rev_gain`), after
  that maths.
* **A plain derivative threshold for "walking in".** The chassis rock fakes a
  distance derivative; the windowed trend in section 4 replaces it.
* **Frame-rate-driven latency reduction in the web preview.** The preview is
  for eyes only; it is never in the control path.
