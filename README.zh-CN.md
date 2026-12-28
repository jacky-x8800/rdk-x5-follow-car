# rdk-x5-follow-car

[English](README.md) | **简体中文**

一台会跟着人走的两轮自平衡小车，主控是 **D-Robotics RDK X5**（ROS 2 Humble），
人体检测放在 **MaixCAM-Pro** 上跑。这是同一台车的第二个项目；第一个（手势控制
运动）在 [rdk-x5-gesture-car](https://github.com/jacky-x8800/rdk-x5-gesture-car)。

它会在你身后保持 1.4 m，你往它身上走它就后退，跑偏了会转向把人对回画面中间，
目标丢失后原地转圈找回来，锁定一个人之后就不再理会旁边路过的人。

<img src="docs/images/cart-rig.jpg" width="420" alt="the cart">

## 演示

https://github.com/user-attachments/assets/5e1142c9-9d35-49e5-b9ee-3f7727a71e8b

*一个人、平地、室内照明、无遮挡：小车稳定保持 1.4 m 跟随距离，人往里走时后退，
丢失画面后原地转向重新搜索目标。21 秒，未剪辑。*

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

USB 摄像头（UVC，倒装）：`/dev/video0` -> `usb_cam` -> `rotate180.py` ->
`/image_raw_upright` -> `web_video_server` :8080（只用于浏览器预览）。

## 单周期控制流程（30 Hz）

每个控制周期都按下面两段的顺序执行；每个框左侧的标签就是 1 Hz 日志里打印的状态名。
前半段的所有失败分支都会提前返回并发布 0（或原地转向），所以后半段只在画面里确实
有目标时才执行。有些框里并列了多个状态，说明它们处在周期的同一个位置上，靠框内
写的条件区分。

**前半段 —— 链路与目标锁定**

```mermaid
flowchart TB
    A["S0  INIT"] --> B{"packet age<br/>≤ 0.30 s ?"}
    B -->|"no"| C["S1  NO PKT<br/>v = 0, filters reset"]
    B -->|"yes"| D{"locked person<br/>in frame ?"}
    D -->|"no"| E["S2  LOST-HOLD    gap ≤ 0.50 s<br/>S3  SEARCH    gap ≤ 6.5 s, w = ±1.20 rad/s<br/>S4  SEARCH-OUT    beyond 6.5 s<br/>all three: v = 0"]
    D -->|"yes"| J["S5  RANGE<br/>yb median of 9<br/>d, e = d - 1.40"]
```

**后半段 —— 速度律**

```mermaid
flowchart TB
    K["S5  RANGE<br/>e = d - 1.40"] --> L{"reverse latch<br/>engaged ?"}
    L -->|"yes"| M["S6  BACK / NEAR<br/>v = -0.25 m/s<br/>until d_back ≥ 1.40 m"]
    L -->|"no"| N["S7  HOLD    e ≤ 0.18 m, v = 0<br/>S8  FWD    v = 1.1 · (e - 0.18), cap 0.30 m/s"]
    M --> R["S9  OUT<br/>w x 0.25 below 0.80 m<br/>ramp, publish /vel_to_car"]
    N --> R
```

后退分支（S6）用的是锁存，不是比例控制：必须同时满足「误差超过 10 cm」和
「1.20 s 窗口内距离确实在持续减小」两条才会进入，而且只有经过前馈补偿的误差回到零
才退出。这两条缺一不可——单看距离读数，根本分不出「人朝车走来」和「车体自稳在晃」。

## 目录结构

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

`docs/` 下两篇是英文详细文档（测距数学、滤波器、控制律推导，以及串口帧格式），
中文版不重复翻译，直接点进去看。

## 硬件

| 部件 | 说明 |
|---|---|
| RDK X5 | Ubuntu 22.04 + ROS 2 Humble，4×A55 + 2×A78 |
| MaixCAM-Pro | SG2002，yolov8n int8 跑在 NPU 上，640×480 下约 15 fps |
| 平衡底盘 | 两轮自平衡，串口下发力矩模式指令 |
| USB 转串口 | CH340（`1a86:...`），`/dev/serial/by-id/usb-1a86_USB_Single_Serial_*` |
| USB 摄像头 | UVC MJPEG 640×480@30，镜头离地 **0.123 m**，倒装 |
| WiFi | 两块板接同一个 2.4 GHz AP |

摄像头故意装得很低：视场里必须能看到人的脚，脚底线测距才成立。原因写在
`docs/follow-design.md` 里。

## 安装

```bash
sudo apt install ros-humble-usb-cam ros-humble-web-video-server ros-humble-cv-bridge
mkdir -p ~/ros_ws2
cp -r src tools maixcam docs interfaces ~/ros_ws2/
```

`follow_node.py` 依赖 `interfaces.msg.Vel`。如果另一个项目里已经装过这个包，这步
就跳过去；否则把仓库里这份编译一遍：

```bash
mkdir -p ~/ros_ws/src && cp -r interfaces ~/ros_ws/src/
cd ~/ros_ws && colcon build --packages-select interfaces
source ~/ros_ws/install/setup.bash
```

每个要跑节点的终端都需要 source 这两条：

```bash
source /opt/ros/humble/setup.bash
source ~/ros_ws/install/setup.bash
```

相机侧：把 `maixcam/follow_tx.py` 拷到 MaixCAM 的 `/root/follow_tx.py`，把
`PEER = ("<cart IP>", 5000)` 改成小车 IP，在 MaixVision 里运行。

## 首次运行前必须做标定

距离来自人脚踩在地上的那一行像素，`d = f*H / (yb - YB_V0)`。`YB_V0` 只取决于
摄像头怎么固定在车上，所以第一次装好要测一次，之后每次动过机械结构都要重测：

```bash
pkill -f follow_node.py                       # the tool binds :5000 itself
python3 ~/ros_ws2/tools/calib2.py             # stand at 1.00 m, then 2.50 m
```

它会打印 `YB_V0`、`f*H` 和盲区，问你要不要把数值写回文件（写之前会先备份），然后
自动跑五点复核：0.60 / 1.00 / 1.50 / 2.00 / 2.50 m。如果 `f*H shift` 超过 15 %，
说明是镜头位置真的动了，不只是俯仰角变了。

## 运行

四个终端，按这个顺序开。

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

不要同时跑 `ros2 run car_driver driver` 和 `driver_local.py`，两个会抢同一个串口。
同一时间只允许一个节点发布 `/vel_to_car`，用这条确认：

```bash
ros2 topic info /vel_to_car -v | grep -i "publisher count"
```

停车顺序：先 `Ctrl-C` 跟随节点（它会发布 0），再停驱动，最后停相机。底板上电就
一直保持平衡，所以整个过程都要扶住车。

## 台架工具

```bash
python3 ~/ros_ws2/tools/follow_probe.py            # UDP alive? d sane?
python3 ~/ros_ws2/tools/cruise.py 0.20 3           # forward 0.20 m/s, 3 s
python3 ~/ros_ws2/tools/cruise.py -0.20 3          # reverse, measure the tape
python3 ~/ros_ws2/src/follow_node.py --step        # square wave, no camera
```

`cruise.py` 的用途是把两件事分开：「下发的指令本身太小」和「指令流被切碎了」。
它以 50 Hz 持续发布同一个固定值，中间绝不打断。

## 调参

下面这些常量都在 `src/follow_node.py` 开头。

| 常量 | 取值 | 作用 |
|---|---|---|
| `D_KEEP` | 1.40 m | 站立跟随距离 |
| `D_DEAD` | 0.18 m | `D_KEEP` 周围的死区半宽 |
| `V_MAX` / `V_BACK` | 0.30 / 0.25 m/s | 前进 / 后退速度 |
| `KV` | 1.10 | 距离误差转速度的增益 |
| `T_PRED` | 0.40 s | 前视时间；提前刹车，压掉超调 |
| `ACC_LIM` / `ACC_BACK` | 0.50 / 2.50 m/s² | 前进缓加速，后退立刻响应 |
| `BACK_IN` / `BACK_LEAD` | 0.10 m / 0.10 s | 后退锁存门限和它的前馈项 |
| `CLOSE_WIN` / `CLOSE_RATE` | 1.20 s / 0.18 m/s | 区分「人在走近」和「车在晃」 |
| `W_MAX` / `KW` / `X_DEAD` | 0.60 / 1.40 / 0.05 | 转向环 |
| `TOO_CLOSE_STEER` | 0.80 m | 比这个更近时，转向指令缩到 25 % |
| `FY_PX` / `CAM_H_M` / `YB_V0` | 609.8 / 0.123 / 237.0 | 测距三个参数，每台车不同 |
| `LOST_HOLD` / `SEARCH_W` | 0.50 s / 1.20 rad/s | 丢失后的保持与搜索 |

## 已知限制

* **没有里程计。** 底盘串口是只写的，全车没有任何轮速反馈，所有速度都是开环，
  唯一的反馈是摄像头。
* **检测器只给单帧框。** 相机发来的是检测框，没有跨帧跟踪 ID，所以「是不是同一个
  人」只能靠位置预测和框面积来判断。锁定的人离开画面超过 0.5 s 小车会原地转圈搜索，
  而**这之后第一个进入画面的人会成为新目标**——那个窗口里路过的人会被误锁。
* **测距有噪声。** 读数带 ±5 cm 抖动，0.45 m/s 时还会滞后约 15 cm。这两点靠中位数、
  低通和前馈项处理，不是靠加大增益。
* **约 0.32 m 以内是盲区。** 脚的底线会掉出画面底部。
* 距离只是一个几何线索。够用来稳住 1.4 m，但不够当作安全装置。

## 安全

* 底盘一上电就开始自稳。**绝对不要离地空转测试**，也不要让它自己立着没人看。
* 任何一套新参数第一次上车，手都要一直扶在车上。
* `driver_local.py` 带死人开关：`/vel_to_car` 上安静 0.5 s 就下发 0 并保持 0，所以在
  跟随节点上按 `Ctrl-C` 是真的会停。
* 报文里的超声波字段会解析但不使用（`USE_US = False`），这台车上的那颗传感器噪声
  太大，不能用来卡运动。

## 致谢

感谢 [@lixiaoming909](https://github.com/lixiaoming909) 和
[@cj210217-byte](https://github.com/cj210217-byte) 一起完成测距标定：拉卷尺、站在
1.00 m 和 2.50 m 位上读数、事后跑五点复核。`src/follow_node.py` 里最终的
`YB_V0 = 237.0` 和 `docs/follow-design.md` 里的标定图都出自那几次现场。

## 许可证

MIT，详见 [LICENSE](LICENSE)。


> 本文件是 README.md 的中文翻译，结构逐节对应。两者如有不一致，以英文版为准。
