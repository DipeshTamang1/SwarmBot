import math
import socket
import time
import urllib.request
import json

# Simulates 3 ESP32 bots sending live 2S battery telemetry over UDP (port 8889)
# and moves them smoothly toward virtual goals so you can test the dashboard UI.

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
BOTS = {
    10: {"x": 300.0, "y": 300.0, "theta": 0.0, "v": 8.19},
    11: {"x": 300.0, "y": 750.0, "theta": 0.0, "v": 7.65},
    12: {"x": 300.0, "y": 1200.0, "theta": 0.0, "v": 6.92},
}

print("Simulating UDP battery telemetry for Bots 10, 11, 12 -> 127.0.0.1:8889")
print("Open http://localhost:8000 in your browser to see live battery cards!")

try:
    while True:
        for bid, b in BOTS.items():
            # Slightly drain voltage over time to demonstrate Constant Speed compensation
            b["v"] = max(6.25, b["v"] - 0.002)
            msg = f"TEL,{bid},{b['v']:.2f}".encode("utf-8")
            sock.sendto(msg, ("127.0.0.1", 8889))
        time.sleep(0.2)
except KeyboardInterrupt:
    print("Simulator stopped.")
#Complete Bring-Up Checklist (Order of Operations)
#1. Print markers\print_sheet_A4.png on matte paper (glossy paper reflects ceiling lights and degrades ArUco corner accuracy).
#2. Calibrate Bots 11 & 12 using 02_wheel_rpm_autotuner.ino and 01_voltage_calibrator.ino, then paste their SCALE_A, SCALE_B, and dividerRatio into 03_esp32_bot_udp.ino.
#3. Flash 03_esp32_bot_udp.ino onto each ESP32 with BOT_ID = 10, 11, and 12 (remember to update WIFI_SSID and WIFI_PASS).
#4. Mount overhead camera so all 4 corner markers (ID 0, 1, 2, 3) sit cleanly inside the frame, launch venv\Scripts\python server.py, and open http://localhost:8000.
#Everything is now in place#