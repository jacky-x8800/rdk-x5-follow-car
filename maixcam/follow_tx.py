#!/usr/bin/env python3
# follow_tx.py  v9
# MaixCAM-Pro 人体检测 + 地面测距 + UDP 发送
#
# 当前安装：镜头离地 12.3 cm，下俯约 7°（只能看到小腿，属于正常）
# 内参已标定：FY=597, V0=220 (640x480)，永久有效，永远不要改。
#
# 距离语义（下游必须遵守）：
#   d >= 0   有效距离，单位毫米
#   d == -1  不可测（脚出画 / 太近 / 太远）-> 必须按"目标很近"处理
#
# ★ 方向自检：纸写大字正对镜头
#     字正 -> H0 V0 / 左右反 -> H1 V0 / 上下倒 -> H0 V1 / 又反又倒 -> H1 V1

import json, math, socket, time
from maix import camera, display, image, nn, app

# ============== 参数区 ==============
MODE       = "car"                       # "desk" 只显示 / "car" 发 UDP
PEER       = ("192.168.110.88", 5000)     # 小车的 IP

FLIP_H     = True                         # 左右镜像
FLIP_V     = True                         # 上下翻转

RANGE_MODE = "ground"                     # 当前安装用 "ground"
CAM_H      = 0.123                        # 相机镜头中心离地（米）
PSI_DEG    = 6.5                          # 下俯角（度）：站 1.5 m 调到 d=1500

# 下面两个只在改用上仰 16° 的新支架后才用到
PERSON_H   = 1.75
D_HEIGHT   = 4.0
# ====================================

MODEL        = "yolov8n"
IMG_W, IMG_H = 640, 480
DETECT_HZ    = 15
CONF_TH      = 0.40
IOU_TH       = 0.45
FY           = 597.0     # 已标定，永远不变
V0           = 220.0     # 已标定，永远不变
MIN_W, MIN_H = 40, 60
ASPECT       = (0.20, 0.95)
MAX_OBJS     = 3
CLIP_ROWS    = 3
D_MIN, D_MAX = 0.50, 3.50   # 有效距离窗口，超出判不可测
FOOT_OFFSET  = 0.0          # 鞋尖 -> 脚踝补偿，标定期间保持 0

PSI = PSI_DEG * math.pi / 180.0


def make_detector(name):
    if name == "yolov5s":
        return nn.YOLOv5(model="/root/models/yolov5s.mud", dual_buff=True)
    if name == "yolov8n":
        return nn.YOLOv8(model="/root/models/yolov8n.mud", dual_buff=True)
    if name == "yolo11n":
        return nn.YOLO11(model="/root/models/yolo11n.mud", dual_buff=True)
    raise ValueError("unknown model: " + name)


def ground_dist(y_bottom):
    """框底边（脚）-> 距离（米）。"""
    ang = PSI + math.atan2(y_bottom - V0, FY)
    if ang <= 0.02:
        return -1.0
    d = CAM_H / math.tan(ang) + FOOT_OFFSET
    return d if D_MIN < d <= D_MAX else -1.0


def height_dist(h_px):
    """框高 -> 距离（米）。仅新支架（上仰16°、全身入画）时可用。"""
    if h_px < 60:
        return -1.0
    d = FY * PERSON_H / h_px
    return d if D_MIN < d <= D_HEIGHT else -1.0


def obj_dist(o):
    """按当前模式算距离；不可测返回 -1。"""
    feet = o.y + o.h
    if feet >= IMG_H - CLIP_ROWS:
        return -1.0                       # 脚被画面底边切掉，最近处
    if RANGE_MODE == "height":
        if o.y <= CLIP_ROWS:
            return -1.0                   # 头被切掉，框高不可信
        return height_dist(o.h)
    return ground_dist(feet)


def iou(a, b):
    ax, ay, aw, ah = a
    bx, by, bw, bh = b
    ix = max(0, min(ax + aw, bx + bw) - max(ax, bx))
    iy = max(0, min(ay + ah, by + bh) - max(ay, by))
    inter = ix * iy
    union = aw * ah + bw * bh - inter
    return inter / union if union > 0 else 0.0


det    = make_detector(MODEL)
PERSON = det.labels.index("person") if "person" in det.labels else 0

cam = camera.Camera(IMG_W, IMG_H)
cam.hmirror(1 if FLIP_H else 0)      # 强制写死，不残留旧状态
cam.vflip(1 if FLIP_V else 0)        # 强制写死，不残留旧状态

disp = display.Display()
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM) if MODE == "car" else None

print("[INIT] %s classes=%d input=%dx%d"
      % (MODEL, len(det.labels), det.input_width(), det.input_height()))
print("[CFG ] MODE=%s PEER=%s" % (MODE, str(PEER)))
print("[CFG ] FLIP_H=%s FLIP_V=%s" % (FLIP_H, FLIP_V))
print("[CFG ] RANGE_MODE=%s CAM_H=%.3f PSI=%.1f D=[%.1f,%.1f]"
      % (RANGE_MODE, CAM_H, PSI_DEG, D_MIN, D_MAX))

period   = 1.0 / DETECT_HZ
last_box = None
seq      = 0
lost     = 0
fps      = 0.0
n_txerr  = 0
t_stat   = time.time()

while not app.need_exit():
    t_loop = time.time()
    img    = cam.read()
    objs   = det.detect(img, conf_th=CONF_TH, iou_th=IOU_TH)

    cands = [o for o in objs
             if o.class_id == PERSON
             and o.w >= MIN_W and o.h >= MIN_H
             and ASPECT[0] < o.w / o.h < ASPECT[1]]

    if cands:
        def score(o):
            s = 0.0
            if last_box is not None:
                s += 2.0 * iou((o.x, o.y, o.w, o.h), last_box)
            s += 0.6 * (o.w * o.h) / (IMG_W * IMG_H) * 10
            s -= 0.5 * abs((o.x + o.w / 2) - IMG_W / 2) / IMG_W
            return s

        cands.sort(key=score, reverse=True)
        best     = cands[0]
        last_box = (best.x, best.y, best.w, best.h)
        lost     = 0
    else:
        best = None
        lost += 1

    seq += 1
    payload = {"seq": seq, "t": round(time.time(), 3), "yaw": 0.0,
               "us": [0, 0, 0], "lost": lost, "objs": []}

    for o in cands[:MAX_OBJS]:
        dv = obj_dist(o)
        payload["objs"].append({
            "c": PERSON, "p": round(o.score, 3),
            "x": o.x, "y": o.y, "w": o.w, "h": o.h,
            "d": -1 if dv < 0 else int(dv * 1000)
        })

    # ---------------- 屏幕显示 ----------------
    img.draw_string(6, 6, "%s h=%.3f psi=%.1f" % (RANGE_MODE, CAM_H, PSI_DEG),
                    color=image.COLOR_BLUE, scale=1.0)
    img.draw_string(6, 22, "flip H%d V%d" % (int(FLIP_H), int(FLIP_V)),
                    color=image.COLOR_PURPLE, scale=1.0)

    d_show = None
    if best is not None:
        dv     = obj_dist(best)
        d_show = dv
        yb     = best.y + best.h
        img.draw_rect(best.x, best.y, best.w, best.h, image.COLOR_RED, 2)
        img.draw_string(best.x, max(0, best.y - 16),
                        "conf=%.2f" % best.score,
                        color=image.COLOR_RED, scale=1.0)

        if dv < 0:
            img.draw_string(6, IMG_H - 88, "d=--",
                            color=image.COLOR_ORANGE, scale=2.0)
        else:
            img.draw_string(6, IMG_H - 88, "d=%dmm" % int(dv * 1000),
                            color=image.COLOR_WHITE, scale=2.0)

        img.draw_string(6, IMG_H - 50, "yb=%d h=%d" % (yb, best.h),
                        color=image.COLOR_YELLOW, scale=2.0)
    else:
        img.draw_string(10, IMG_H // 2, "LOST",
                        color=image.COLOR_YELLOW, scale=2.0)

    img.draw_string(IMG_W - 160, 6, "%.0ffps n=%d" % (fps, len(cands)),
                    color=image.COLOR_GREEN, scale=1.0)
    disp.show(img)

    if sock:
        try:
            sock.sendto(json.dumps(payload, separators=(",", ":")).encode(), PEER)
        except OSError:
            n_txerr += 1

    if time.time() - t_stat >= 5.0:
        print("[STAT] seq=%d fps=%.1f person=%d lost=%d yb=%s d=%s txerr=%d"
              % (seq, fps, len(cands), lost,
                 "--" if best is None else "%d" % (best.y + best.h),
                 "--" if d_show is None or d_show < 0 else "%.2fm" % d_show,
                 n_txerr))
        t_stat = time.time()

    dt = time.time() - t_loop
    if dt < period:
        time.sleep(period - dt)
    fps = 0.9 * fps + 0.1 / max(time.time() - t_loop, 1e-3)
