"""
camera_sender.py — Raspberry Pi 5 Video Streamer (UDP)
======================================================
Reads frames from USB camera (OpenCV), compresses to JPEG,
splits into UDP datagrams, and unicasts to Master Laptop.

Run on Raspberry Pi 5:
    python3 camera_sender.py
"""

import cv2
import socket
import struct
import time
import sys

# ── CONFIGURATION ──────────────────────────
# IP address of the Master Laptop running master_brain.py
LAPTOP_IP   = "192.168.1.200"
LAPTOP_PORT = 5000

# UDP MTU safety limit (Ethernet ~1500, WiFi variable)
# 60,000 is safe for localhost loopback, but for real WiFi
# keep it below fragmentation limits if possible, or rely on IP frag.
# For best performance on WiFi, 1400-60000 works if network is stable.
CHUNK_SIZE  = 60000

CAMERA_INDEX = 0  # /dev/video0
FPS_TARGET   = 30

def main():
    print(f"[CAM] Connecting to camera {CAMERA_INDEX}...")
    cap = cv2.VideoCapture(CAMERA_INDEX)
    if not cap.isOpened():
        print("[CAM] Error: Could not open camera.")
        sys.exit(1)

    # Set resolution (optional, adjust to balance quality vs bandwidth)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

    print(f"[CAM] Streaming to {LAPTOP_IP}:{LAPTOP_PORT}")
    
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    # Increase socket buffer to avoid sending drops
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 4 * 1024 * 1024)

    frame_id = 0
    
    try:
        while True:
            ret, frame = cap.read()
            if not ret:
                print("[CAM] Frame read failed.")
                time.sleep(0.01)
                continue

            # Compress to JPEG
            # Quality 70 is a good balance for UDP streaming
            _, jpeg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
            data = jpeg.tobytes()

            # Split large frame into chunks
            chunks = [data[i:i+CHUNK_SIZE] for i in range(0, len(data), CHUNK_SIZE)]
            total_chunks = len(chunks)

            for idx, chunk in enumerate(chunks):
                # Header: FrameID (4B), TotalChunks (4B), ChunkIdx (4B)
                # Packet = Header (12B) + Payload
                header = struct.pack("!III", frame_id, total_chunks, idx)
                try:
                    sock.sendto(header + chunk, (LAPTOP_IP, LAPTOP_PORT))
                except OSError as e:
                    print(f"[CAM] Network error: {e}")
                    pass

            # Frame ID rollover protection
            frame_id = (frame_id + 1) % (2**32)

            # Simple FPS cap
            time.sleep(1 / FPS_TARGET)

    except KeyboardInterrupt:
        print("\n[CAM] User stopped stream.")
    finally:
        cap.release()
        sock.close()

if __name__ == "__main__":
    main()
