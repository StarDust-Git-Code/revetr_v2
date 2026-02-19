# Road Rever Rover: Setup & Usage Guide

This guide provides a step-by-step walkthrough to set up the **Road Rever** autonomous pothole-detection rover.

---

## 📋 Prerequisites

### Hardware
1.  **Master Laptop** (Windows/Linux) – Brain of the operation.
2.  **Raspberry Pi 5** – Camera sender.
3.  **ESP32 #1** – LiDAR sender.
4.  **ESP32 #2** – Motor controller (connected to BTS7960 & Motors).
5.  **WiFi Router or Hotspot** – Dedicated network for the rover (recommended 5GHz for video).

### Software
*   **Python 3.8+** on Laptop and Pi.
*   **Arduino IDE** for flashing ESP32s.

---

## 🛠️ Step 1: Network Configuration (CRITICAL)

All devices **MUST** be on the same WiFi network. You should assign **Static IPs** to ensure devices can always find each other.

**Recommended IP Map:**
| Device | IP Address | Port |
| :--- | :--- | :--- |
| **Master Laptop** | `192.168.1.200` | RX: `5000` (Video), `5001` (LiDAR)<br>TX: Sends to `192.168.1.102:4210` |
| **Raspberry Pi** | `192.168.1.100` | TX: Sends to `192.168.1.200:5000` |
| **ESP32 #1 (LiDAR)** | `192.168.1.101` | TX: Sends to `192.168.1.200:5001` |
| **ESP32 #2 (Motors)**| `192.168.1.102` | RX: Listens on `4210` |

> ⚠️ **Action:** If your network uses a different subnet (e.g., `192.168.0.x`), you **MUST** update all scripts (`master_brain.py`, `camera_sender.py`, `.ino` files) to match your actual IP ranges.

---

## ⚙️ Step 2: Flash the ESP32s

### 1. Motor Controller (ESP32 #2)
1.  Open `RR_v2/motor_muscle/motor_muscle.ino` in Arduino IDE.
2.  **Edit Configuration:**
    *   Change `WIFI_SSID` and `WIFI_PASSWORD` to your network credentials.
    *   Ensure `UDP_PORT` is `4210`.
3.  **Upload** to the ESP32 connected to the motor driver.
4.  Open **Serial Monitor (115200 baud)** and confirm it prints:
    ```text
    [WiFi] IP address: 192.168.1.102  (or your assigned IP)
    [UDP] Listening on port 4210
    ```

### 2. LiDAR Sender (ESP32 #1)
1.  Open `RR_v2/lidar_sender/lidar_sender.ino`.
2.  **Edit Configuration:**
    *   Set `SSID` / `PASSWORD`.
    *   Set `LAPTOP_IP` to your Laptop's IP (e.g., `192.168.1.200`).
3.  **Upload** to the ESP32 connected to the LiDAR.

---

## 📷 Step 3: Start the Camera (Raspberry Pi)

1.  Transfer `rpi/camera_sender.py` to the Raspberry Pi.
2.  Open the file and **Verify Configuration**:
    *   `LAPTOP_IP`: Must match your master laptop's IP.
3.  Run the sender:
    ```bash
    python3 camera_sender.py
    ```
4.  You should see: `[CAM] Streaming to 192.168.1.200:5000`.

---

## 🧠 Step 4: Launch Master Brain (Laptop)

1.  Open a terminal in the `RR_v2/laptop` folder on your laptop.
2.  **Install Dependencies:**
    ```bash
    pip install -r requirements.txt
    ```
    *(Note: For GPU acceleration with YOLO, ensure you have the correct PyTorch/CUDA version installed).*

3.  **Configure `master_brain.py`:**
    *   Open `master_brain.py`.
    *   Update `MOTOR_ESP32_IP` to match ESP32 #2 (e.g., `192.168.1.102`).
    *   Verify `VIDEO_LISTEN_IP` is `0.0.0.0` (listens on all interfaces).

4.  **Run the Brain:**
    ```bash
    python master_brain.py
    ```
5.  **Windows Firewall Warning:** If Windows asks, **Allow Access** for Python to communicate on Private/Public networks. This is crucial for UDP to work.

---

## 🚀 Operation & Verification

1.  **Video Feed:** `master_brain.py` will wait for the first video frame. Once received, a window "Road Rever — Master Brain" will open.
2.  **Telemetry:**
    *   **LiDAR:** If the LiDAR is active, the "Obs=" text on the HUD will toggle YES/NO based on distance (< 40cm).
    *   **SLAM:** The `Pos(x, y)` coordinates should change as the camera sees movement (simulated via optical flow).
3.  **Pothole Detection:**
    *   Show the camera an image of a pothole (or a real one).
    *   **Expected Behavior:**
        *   YOLO detects "pothole".
        *   Terminal prints `[YOLO] *** POTHOLE DETECTED ***`.
        *   Rover sends `STOP` command.
        *   System pauses for 10 seconds.
4.  **Motor Response:**
    *   Watch the ESP32 #2 Serial Monitor. You should see `[MOTOR] ROAM_FWD`, `TURN_LEFT`, etc., updating in real-time.

---

## ❓ Troubleshooting

| Issue | Solution |
| :--- | :--- |
| **No Video Feed** | 1. Check Pi camera connection (`libcamera-hello`).<br>2. Disable Laptop Firewall temporarily.<br>3. Ensure Pi and Laptop are on same WiFi. |
| **Motors don't move** | 1. Check BTS7960 wiring (12V connected?).<br>2. Verify `MOTOR_ESP32_IP` in Python matches ESP32's actual IP.<br>3. Check ESP32 Watchdog (is Python sending commands?). |
| **"Expected exactly one compiler job"** | Ensure `.ino` files are in their own folders (e.g., `motor_muscle/motor_muscle.ino`). |
| **Laggy Video** | reduce `resolution` in `camera_sender.py` or switch to 5GHz WiFi. |
