# Running IronForm

## Backend (Python WebSocket Server)

The backend listens for UDP packets from 3 ESP32/MPU6050 IMU nodes, runs forward kinematics, and streams skeleton data to the frontend via WebSocket.

### First-time setup

```bash
cd backend
python3.12 -m venv .venv
.venv/bin/pip install -r requirements.txt
```

### Start the server

```bash
cd backend

# Live mode (ESP32 IMUs streaming over WiFi/UDP)
.venv/bin/python server.py

# Mock mode (synthetic arm motion, no hardware needed)
.venv/bin/python server.py --mock

# Custom WebSocket port (default 8765)
.venv/bin/python server.py --port 9000

# Custom UDP ingest port (default 9870 — must match SERVER_PORT in sketch.ino)
.venv/bin/python server.py --udp-port 9900
```

The WebSocket server runs at `ws://localhost:8765` by default and listens for IMU packets on UDP `0.0.0.0:9870`. Make sure the backend machine and all ESP32 nodes are on the same WiFi network and that UDP port 9870 is allowed through the firewall.

---

## Frontend (React + Three.js)

### First-time setup

```bash
cd frontend
npm install
```

### Configure WebSocket URL

Create a `.env` file in the `frontend/` directory (if it doesn't exist):

```
VITE_WS_URL=ws://localhost:8765
```

### Start the dev server

```bash
cd frontend
npm run dev
```

Opens at `http://localhost:5173` (or next available port).

---

## Quick Start (both)

From the project root, run in two separate terminals:

**Terminal 1 — Backend:**
```bash
cd backend && .venv/bin/python server.py
```

**Terminal 2 — Frontend:**
```bash
cd frontend && npm run dev
```

---

## ESP32 / MPU6050 Setup

Each IMU node is an ESP32 with an MPU6050 wired to the default I2C pins (SDA = GPIO 21, SCL = GPIO 22, VCC = 3V3, GND = GND, AD0 = GND → address `0x68`).

Flash `arduino/sketch.ino` to each of the 3 boards, changing `DEVICE_ID` per board:

| Board | `DEVICE_ID` | Logical name | Body part |
|-------|-------------|--------------|-----------|
| 1     | `1`         | `IMU_1`      | Chest     |
| 2     | `2`         | `IMU_2`      | Upper Arm |
| 3     | `3`         | `IMU_3`      | Forearm   |

Before flashing, also set the WiFi credentials and backend server IP at the top of `arduino/sketch.ino`:

```c
#define DEVICE_ID 1                 // 1, 2, or 3 — change per board

#define WIFI_SSID     "YOUR_SSID"
#define WIFI_PASSWORD "YOUR_PASSWORD"

const IPAddress SERVER_IP(192, 168, 1, 100);  // IP of the machine running server.py
const uint16_t  SERVER_PORT = 9870;           // must match --udp-port
```

To verify a single board without running the full stack, use the standalone UDP debug listener:

```bash
.venv/bin/python arduino/bleak_gyro.py
```

It prints one quaternion line per second per IMU that is streaming to it.

---

## Summary

| Service  | URL                     | Command                        |
|----------|-------------------------|--------------------------------|
| Backend  | `ws://localhost:8765`   | `.venv/bin/python server.py`   |
| Frontend | `http://localhost:5173` | `npm run dev`                  |

Start the backend first, then the frontend.
