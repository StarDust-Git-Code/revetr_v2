"""
master_brain.py — Road Rever Master Laptop Controller
=====================================================
Responsibilities:
  1. Receive UDP video stream from Raspberry Pi 5 camera
  2. Run YOLOv8 pothole detection on each frame
  3. Run a lightweight SLAM loop (ORB-SLAM / PySLAM) for mapping & navigation
  4. Send movement commands (ROAM_FWD, TURN_LEFT, TURN_RIGHT, STOP) to
     ESP32 #2 via UDP
  5. On pothole detection → STOP for 10 seconds, freeze SLAM updates,
     then resume

Dependencies (pip install):
    ultralytics opencv-python numpy

For full SLAM, additionally install pyslam:
    https://github.com/luigifreda/pyslam

Author: Road Rever System  |  Date: 2026-02-19
"""

import socket
import struct
import threading
import time
import cv2
import numpy as np
from ultralytics import YOLO

# ─────────────────────────────────────────────
#  CONFIGURATION  (edit these to match your LAN)
# ─────────────────────────────────────────────

# ── Video stream (from Raspberry Pi 5) ────────
VIDEO_LISTEN_IP   = "0.0.0.0"   # Listen on all interfaces
VIDEO_LISTEN_PORT = 5000         # Must match Pi sender port

# ── LiDAR data (from ESP32 #1) ────────────────
LIDAR_LISTEN_IP   = "0.0.0.0"
LIDAR_LISTEN_PORT = 5001         # Must match ESP32 #1 sender port

# ── Motor commands (to ESP32 #2) ──────────────
MOTOR_ESP32_IP    = "192.168.1.102"   # Static IP of ESP32 #2
MOTOR_ESP32_PORT  = 4210              # Must match motor_muscle.ino

# ── YOLOv8 model ──────────────────────────────
YOLO_MODEL_PATH   = "yolov8n.pt"      # Swap for your pothole-trained model
POTHOLE_CLASS_ID  = 0                 # Class index for 'pothole' in your model
POTHOLE_CONF_MIN  = 0.55              # Minimum confidence to trigger STOP

# ── Rover behaviour ───────────────────────────
POTHOLE_PAUSE_SEC = 10.0   # Seconds to pause when pothole found
UDP_BUFFER_SIZE   = 65535

# ─────────────────────────────────────────────
#  GLOBALS
# ─────────────────────────────────────────────
latest_frame   = None          # Shared between threads
frame_lock     = threading.Lock()

lidar_distance = None          # Latest distance reading (metres)
lidar_lock     = threading.Lock()

slam_frozen    = False         # When True, SLAM map update is suppressed
slam_lock      = threading.Lock()

rover_state    = "ROAM"        # Current rover behaviour state
state_lock     = threading.Lock()

# Motor command socket (shared, no lock needed — single writer thread)
motor_sock     = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)


# ─────────────────────────────────────────────
#  NETWORK HELPERS
# ─────────────────────────────────────────────

def send_motor_command(cmd: str):
    """Fire-and-forget UDP command to ESP32 motor controller."""
    try:
        motor_sock.sendto(cmd.encode("utf-8"),
                          (MOTOR_ESP32_IP, MOTOR_ESP32_PORT))
        print(f"[MOTOR] → {cmd}")
    except OSError as e:
        print(f"[MOTOR] Send error: {e}")


# ─────────────────────────────────────────────
#  THREAD 1: Video Frame Receiver (UDP)
# ─────────────────────────────────────────────

def video_receiver():
    """
    The Raspberry Pi sender splits each JPEG frame into UDP datagrams.
    Protocol: 4-byte frame-ID + 4-byte total-chunks + 4-byte chunk-index
              + raw JPEG chunk payload.
    We reassemble frames in memory before processing.
    """
    global latest_frame

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 * 1024 * 1024)
    sock.bind((VIDEO_LISTEN_IP, VIDEO_LISTEN_PORT))
    print(f"[VIDEO] Listening on {VIDEO_LISTEN_IP}:{VIDEO_LISTEN_PORT}")

    buffer = {}          # { frame_id: { chunk_idx: bytes } }
    frame_chunks = {}    # { frame_id: total_chunks }

    while True:
        try:
            data, _ = sock.recvfrom(UDP_BUFFER_SIZE)
        except OSError:
            break

        if len(data) < 12:
            continue

        frame_id, total_chunks, chunk_idx = struct.unpack("!III", data[:12])
        payload = data[12:]

        if frame_id not in buffer:
            buffer[frame_id]       = {}
            frame_chunks[frame_id] = total_chunks

        buffer[frame_id][chunk_idx] = payload

        # Purge stale frames (older than current - 30)
        stale = [fid for fid in buffer if fid < frame_id - 30]
        for fid in stale:
            del buffer[fid]
            frame_chunks.pop(fid, None)

        # Reassemble if all chunks received
        if len(buffer[frame_id]) == frame_chunks.get(frame_id, -1):
            raw_jpeg = b"".join(
                buffer[frame_id][i]
                for i in range(frame_chunks[frame_id])
            )
            del buffer[frame_id]
            del frame_chunks[frame_id]

            img_array = np.frombuffer(raw_jpeg, dtype=np.uint8)
            frame = cv2.imdecode(img_array, cv2.IMREAD_COLOR)
            if frame is not None:
                with frame_lock:
                    latest_frame = frame


# ─────────────────────────────────────────────
#  THREAD 2: LiDAR Data Receiver (UDP)
# ─────────────────────────────────────────────

def lidar_receiver():
    """
    ESP32 #1 sends raw distance as ASCII, e.g. b"1.234\\n"
    representing metres to nearest obstacle.
    """
    global lidar_distance

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((LIDAR_LISTEN_IP, LIDAR_LISTEN_PORT))
    print(f"[LIDAR] Listening on {LIDAR_LISTEN_IP}:{LIDAR_LISTEN_PORT}")

    while True:
        try:
            data, _ = sock.recvfrom(1024)
            dist = float(data.decode("utf-8").strip())
            with lidar_lock:
                lidar_distance = dist
        except (OSError, ValueError):
            pass


# ─────────────────────────────────────────────
#  SLAM STUB  (replace with real pyslam integration)
# ─────────────────────────────────────────────

class SLAMInterface:
    """
    Minimal wrapper around a SLAM system.
    Replace process_frame() internals with actual pyslam / ORB-SLAM3 calls.

    When frozen == True, we skip the map-update step so the SLAM system
    does not accumulate drift caused by zero-motion with a static scene.
    """

    def __init__(self):
        self.position      = np.array([0.0, 0.0])   # 2-D (x, y) in metres
        self.heading_deg   = 0.0                      # 0° = North
        self.obstacle_near = False
        self._prev_gray    = None

        # ── pyslam integration point ──
        # from pyslam.slam import Slam
        # from pyslam.config import Config
        # cfg = Config()
        # self.slam = Slam(camera=..., config=cfg)
        # self.slam.init_viewer(...)

    def process_frame(self, frame: np.ndarray, frozen: bool) -> dict:
        """
        Feed a video frame to SLAM.
        Returns a dict with navigation hints.
        """
        if frozen:
            # While paused at pothole, keep last pose — no update
            return {
                "position"      : self.position.copy(),
                "heading_deg"   : self.heading_deg,
                "obstacle_near" : self.obstacle_near,
            }

        # ── Lightweight optical-flow stub (replace with real SLAM) ─────
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        if self._prev_gray is not None:
            flow = cv2.calcOpticalFlowFarneback(
                self._prev_gray, gray, None,
                0.5, 3, 15, 3, 5, 1.2, 0
            )
            dx = float(np.mean(flow[..., 0]))
            dy = float(np.mean(flow[..., 1]))
            # Crude dead-reckoning from optical flow
            self.position[0] += dx * 0.001
            self.position[1] += dy * 0.001
        self._prev_gray = gray
        # ─────────────────────────────────────────────────────────────

        # ── Obstacle check from LiDAR ────────────────────────────────
        with lidar_lock:
            dist = lidar_distance
        self.obstacle_near = (dist is not None and dist < 0.40)  # < 40 cm

        return {
            "position"      : self.position.copy(),
            "heading_deg"   : self.heading_deg,
            "obstacle_near" : self.obstacle_near,
        }


# ─────────────────────────────────────────────
#  NAVIGATION DECISION ENGINE
# ─────────────────────────────────────────────

def decide_movement(slam_info: dict) -> str:
    """
    Translate SLAM navigation hints into a rover command string.
    Command vocabulary understood by motor_muscle.ino:
        ROAM_FWD   — drive forward
        TURN_LEFT  — pivot left
        TURN_RIGHT — pivot right
        STOP       — halt all motors
    """
    if slam_info["obstacle_near"]:
        return "TURN_RIGHT"   # Simple obstacle-avoidance: always right
    return "ROAM_FWD"


# ─────────────────────────────────────────────
#  MAIN CONTROL LOOP
# ─────────────────────────────────────────────

def main():
    global slam_frozen, rover_state

    # ── Launch background threads ─────────────────────────────────────
    threading.Thread(target=video_receiver, daemon=True).start()
    threading.Thread(target=lidar_receiver, daemon=True).start()

    # ── Load YOLO model ───────────────────────────────────────────────
    print("[YOLO] Loading model …")
    model = YOLO(YOLO_MODEL_PATH)
    print("[YOLO] Model ready.")

    # ── Initialise SLAM ───────────────────────────────────────────────
    slam = SLAMInterface()
    print("[SLAM] Initialised.")

    # ── Wait for first frame ──────────────────────────────────────────
    print("[BRAIN] Waiting for first video frame …")
    while True:
        with frame_lock:
            if latest_frame is not None:
                break
        time.sleep(0.1)
    print("[BRAIN] First frame received. Starting control loop.")

    pothole_pause_until = 0.0   # Epoch time when pause ends

    while True:
        loop_start = time.time()

        # ── Grab latest frame ─────────────────────────────────────────
        with frame_lock:
            frame = latest_frame.copy() if latest_frame is not None else None

        if frame is None:
            time.sleep(0.05)
            continue

        # ── Check if we are in a pothole pause ───────────────────────
        now = time.time()
        if now < pothole_pause_until:
            remaining = pothole_pause_until - now
            # Freeze SLAM so dead-reckoning isn't corrupted by zero-motion
            with slam_lock:
                slam_frozen = True
            send_motor_command("STOP")
            if int(remaining * 10) % 10 == 0:  # Log once per second
                print(f"[BRAIN] Pothole pause — {remaining:.1f}s remaining …")
            time.sleep(0.1)  # 100ms to safely beat 500ms watchdog
            continue
        else:
            # Unfreeze SLAM once pause is over
            with slam_lock:
                if slam_frozen:
                    print("[SLAM] Unfreezing map updates.")
                    slam_frozen = False

        # ── SLAM update ───────────────────────────────────────────────
        with slam_lock:
            frozen = slam_frozen
        slam_info = slam.process_frame(frame, frozen=frozen)

        # ── YOLO inference ────────────────────────────────────────────
        results  = model(frame, verbose=False)[0]
        pothole_detected = False

        for box in results.boxes:
            cls_id = int(box.cls[0])
            conf   = float(box.conf[0])
            if cls_id == POTHOLE_CLASS_ID and conf >= POTHOLE_CONF_MIN:
                pothole_detected = True
                x1, y1, x2, y2 = map(int, box.xyxy[0])
                cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 0, 255), 2)
                cv2.putText(frame,
                            f"POTHOLE {conf:.2f}",
                            (x1, y1 - 8),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            0.6, (0, 0, 255), 2)
                break   # One pothole is enough to trigger STOP

        # ── State machine & motor command ─────────────────────────────
        if pothole_detected:
            print(f"[YOLO] *** POTHOLE DETECTED *** → STOP for "
                  f"{POTHOLE_PAUSE_SEC}s")
            send_motor_command("STOP")
            pothole_pause_until = time.time() + POTHOLE_PAUSE_SEC
            with slam_lock:
                slam_frozen = True
        else:
            cmd = decide_movement(slam_info)
            send_motor_command(cmd)

        # ── Overlay HUD ───────────────────────────────────────────────
        pos = slam_info["position"]
        cv2.putText(frame,
                    f"Pos({pos[0]:.2f},{pos[1]:.2f})  "
                    f"Obs={'YES' if slam_info['obstacle_near'] else 'NO'}",
                    (10, 24),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.6, (0, 255, 0), 2)

        cv2.imshow("Road Rever — Master Brain", frame)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            print("[BRAIN] Quit requested.")
            break

        # ~15 fps cap
        elapsed = time.time() - loop_start
        time.sleep(max(0.0, (1 / 15) - elapsed))

    send_motor_command("STOP")
    motor_sock.close()
    cv2.destroyAllWindows()
    print("[BRAIN] Shutdown complete.")


if __name__ == "__main__":
    main()
