# Road Rever — Autonomous Pothole-Detection Rover

> **A multi-node embedded + AI system for autonomous road-surface surveying.**

---

## Table of Contents
1. [System Overview](#1-system-overview)
2. [Network Architecture](#2-network-architecture)
3. [Software Setup](#3-software-setup)
4. [Wiring: BTS7960 + 6 DC Motors](#4-wiring-bts7960--6-dc-motors)
5. [SLAM Freeze Rationale](#5-slam-freeze-rationale)
6. [YOLOv8 Model Notes](#6-yolov8-model-notes)
7. [Quick-Start Checklist](#7-quick-start-checklist)

---

## 1. System Overview

```
┌────────────────────────────────────────────────────────────┐
│                     Road Rever Nodes                       │
│                                                            │
│  ┌──────────────┐   UDP (video)   ┌───────────────────┐   │
│  │ Raspberry    │ ──────────────► │                   │   │
│  │ Pi 5         │  port 5000      │  Master Laptop    │   │
│  │ (USB Camera) │                 │                   │   │
│  └──────────────┘                 │  • YOLOv8         │   │
│                                   │  • SLAM           │   │
│  ┌──────────────┐   UDP (LiDAR)   │  • Decision engine│   │
│  │ ESP32 #1     │ ──────────────► │                   │   │
│  │ (LiDAR)      │  port 5001      │  laptop/master_brain.py │   │
│  └──────────────┘                 └────────┬──────────┘   │
│                                            │              │
│                           UDP (commands)   │ port 4210    │
│                                            ▼              │
│                                   ┌───────────────────┐   │
│                                   │ ESP32 #2          │   │
│                                   │ (Motor Controller)│   │
│                                   │ motor_muscle/motor_muscle.ino│   │
│                                   └────────┬──────────┘   │
│                                            │ PWM / GPIO   │
│                                            ▼              │
│                                   ┌───────────────────┐   │
│                                   │  BTS7960          │   │
│                                   │  H-Bridge Driver  │   │
│                                   └────────┬──────────┘   │
│                                            │              │
│                              ┌─────────────┴──────────┐   │
│                              │                        │   │
│                        LEFT motors (×3)    RIGHT motors (×3)│
└────────────────────────────────────────────────────────────┘
```

---

## 2. Network Architecture

> All nodes **must be on the same WiFi subnet** (e.g. `192.168.1.0/24`).  
> Assign **static IPs** to avoid address changes on reconnect.

| Node | Suggested Static IP | Sends to | Receives on |
|------|---------------------|----------|-------------|
| Raspberry Pi 5 (camera) | `192.168.1.100` | Laptop `:5000` | — |
| ESP32 #1 (LiDAR) | `192.168.1.101` | Laptop `:5001` | — |
| Master Laptop | `192.168.1.200` | ESP32 #2 `:4210` | `:5000`, `:5001` |
| ESP32 #2 (motors) | `192.168.1.102` | — | `:4210` |

### UDP Command Vocabulary (Laptop → ESP32 #2)

| Command | Behaviour |
|---------|-----------|
| `ROAM_FWD` | Both sides forward at cruise speed |
| `TURN_LEFT` | Left backward · Right forward (tank pivot) |
| `TURN_RIGHT` | Right backward · Left forward (tank pivot) |
| `STOP` | All motors off (coast) |

---

## 3. Software Setup

### 3.1 Master Laptop (Python)

**Requirements:**

Install dependencies using the provided [requirements.txt](file:///C:/Users/irsha/.gemini/antigravity/brain/44d09849-4de1-4be9-b8dc-88bb600ca97e/laptop/requirements.txt):

```bash
pip install -r requirements.txt
```

**Optional full SLAM:**

```bash
# Follow installation guide at https://github.com/luigifreda/pyslam
# Then uncomment the pyslam lines inside SLAMInterface.__init__()
```

**Run:**

```bash
python laptop/master_brain.py
```

Press `Q` in the display window to quit gracefully.

---

### 3.2 Raspberry Pi 5 — Video Sender

Use the provided script [camera_sender.py](file:///C:/Users/irsha/.gemini/antigravity/brain/44d09849-4de1-4be9-b8dc-88bb600ca97e/rpi/camera_sender.py).

Run with: `python3 camera_sender.py`

---

### 3.3 ESP32 #1 — LiDAR Sender (example for TF-Luna / UART LiDAR)

Use the provided sketch [lidar_sender.ino](file:///C:/Users/irsha/.gemini/antigravity/brain/44d09849-4de1-4be9-b8dc-88bb600ca97e/lidar_sender/lidar_sender.ino).
Flashed to ESP32 #1. It reads from Serial2 (GPIO 16/17) and unicasts to the laptop.

---

### 3.4 ESP32 #2 — Motor Controller

Open `motor_muscle/motor_muscle.ino` in **Arduino IDE**.

1. Install board support: *Tools → Board Manager → search "esp32" → install Espressif*
2. Set **WIFI_SSID** and **WIFI_PASSWORD** at the top of the file.
3. Set **MOTOR_ESP32_IP** in `laptop/master_brain.py` to match the IP shown on the ESP32 Serial Monitor after boot.
4. Flash at **115200 baud**, then open Serial Monitor to confirm WiFi connection and UDP port status.

---

## 4. Wiring: BTS7960 + 6 DC Motors

> [!CAUTION]
> The BTS7960 can source up to **43 A peak**. Use appropriately rated wire
> (≥ 16 AWG for motor lines) and a **fused power supply**. Wiring mistakes
> can permanently damage the driver or cause fire.

### BTS7960 Module Pinout

```
BTS7960 Pin  │ Connect to
─────────────┼──────────────────────────────────────────
VCC          │ 5 V (logic supply from ESP32 5V pin)
GND          │ Common ground (ESP32 GND + battery GND)
R_EN (A)     │ ESP32 GPIO 25  ← Channel A = LEFT  side
L_EN (A)     │ ESP32 GPIO 26
RPWM (A)     │ ESP32 GPIO 27  ← LEFT  forward PWM
LPWM (A)     │ ESP32 GPIO 14  ← LEFT  backward PWM
─────────────┼──────────────────────────────────────────
R_EN (B)     │ ESP32 GPIO 32  ← Channel B = RIGHT side
L_EN (B)     │ ESP32 GPIO 33
RPWM (B)     │ ESP32 GPIO 18  ← RIGHT forward PWM
LPWM (B)     │ ESP32 GPIO 19  ← RIGHT backward PWM
─────────────┼──────────────────────────────────────────
M+  (A)      │ LEFT  motors (+) terminal (all 3 in parallel)
M−  (A)      │ LEFT  motors (−) terminal (all 3 in parallel)
M+  (B)      │ RIGHT motors (+) terminal (all 3 in parallel)
M−  (B)      │ RIGHT motors (−) terminal (all 3 in parallel)
B+           │ Battery positive (7–24 V, rated for your motors)
B−           │ Battery negative (common GND)
```

### Parallel Motor Wiring (Per Side)

```
Battery (+) ──── BTS7960 M+ ─────┬──── Motor 1 (+)
                                  ├──── Motor 2 (+)
                                  └──── Motor 3 (+)

Battery (−) ──── BTS7960 M− ─────┬──── Motor 1 (−)
                                  ├──── Motor 2 (−)
                                  └──── Motor 3 (−)
```

> [!IMPORTANT]
> All three motors on each side **must be identical** (same rated voltage &
> current). Mixing motor specs in a parallel bank causes imbalanced current
> draw and can overheat the weaker motor.

> [!WARNING]
> **Common ground is mandatory.** The ESP32 ground, BTS7960 GND, and the
> motor battery negative must all share a single ground point. Without this,
> PWM signals will be unreliable and the LEDC peripheral may behave erratically.

### Recommended Power Budget (example: 12 V system)

| Component | Current (approx.) |
|-----------|-------------------|
| 1 DC motor (stall) | ~3–5 A each |
| 3 LEFT motors (stall) | ~9–15 A |
| 3 RIGHT motors (stall) | ~9–15 A |
| BTS7960 (continuous) | 43 A rated |
| **Fuse rating** | **≥ 30 A slow-blow** |

---

## 5. SLAM Freeze Rationale

When the rover detects a pothole and issues a `STOP` command, the rover
physically stops moving for 10 seconds. During this period:

- **Optical-flow SLAM** would see zero motion and accumulate numerical drift
  or incorrectly update the map with a "stationary" feature set that conflicts
  with the rover's last known trajectory.
- **ORB-SLAM / pyslam** may lose tracking if it expects continuous frame
  variation and instead receives static frames.

**Solution:** The `slam_frozen` flag is set to `True` the instant the
pothole is confirmed. Inside `SLAMInterface.process_frame()`, when
`frozen=True`, no pose update or map-point insertion occurs — the last
valid pose is held constant. After the 10-second timer expires, the flag
is cleared and SLAM resumes from that frozen pose, allowing seamless
continued mapping.

---

## 6. YOLOv8 Model Notes

`laptop/master_brain.py` defaults to `yolov8n.pt` (COCO nano weights) with
`POTHOLE_CLASS_ID = 0`. For production use:

1. **Train a custom model** on a pothole dataset (e.g. from
   [Roboflow Universe](https://universe.roboflow.com) — search "pothole").
2. Export as `best.pt` and set:
   ```python
   YOLO_MODEL_PATH  = "path/to/best.pt"
   POTHOLE_CLASS_ID = 0   # or whatever class index your model uses
   POTHOLE_CONF_MIN = 0.55
   ```
3. For faster inference on the laptop, export to ONNX:
   ```bash
   yolo export model=best.pt format=onnx
   ```
   Then load with `YOLO("best.onnx")`.

---

## 7. Quick-Start Checklist

- [ ] All nodes connected to the same WiFi network
- [ ] Static IPs assigned and matching values in `laptop/master_brain.py` / `motor_muscle/motor_muscle.ino`
- [ ] `pip install ultralytics opencv-python numpy` on Laptop
- [ ] `motor_muscle.ino` flashed to ESP32 #2 with correct credentials
- [ ] BTS7960 wired per Section 4; common ground confirmed
- [ ] `rpi/camera_sender.py` running on Raspberry Pi 5
- [ ] LiDAR sender running on ESP32 #1
- [ ] `python laptop/master_brain.py` launched on Laptop
- [ ] Serial Monitor on ESP32 #2 shows `[WiFi] Connected!` and correct IP
- [ ] First frame appears in the Master Brain window → rover begins roaming
