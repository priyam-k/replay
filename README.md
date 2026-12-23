# Replay

Real-time wearable motion capture. An iPhone + 3 ESP32 IMU nodes stream pose data to a Mac, which runs forward kinematics and renders a live 3D skeleton overlaid on an ARKit point cloud. Sessions can be recorded and replayed frame-by-frame.

[![Watch the Replay demo video](docs/images/video.jpg)](https://youtu.be/VxwPjytatZA)

*Click to watch the demo on YouTube.*

![A LiDAR point cloud of the Bitcamp table with the tracked skeleton standing in it](docs/images/point-cloud.jpg)

| Workspace | Another capture |
|---|---|
| ![The Replay workspace: a posed avatar beside a LiDAR capture of the hall, with a timeline underneath](docs/images/workspace.jpg) | ![A room as a point cloud, with the avatar's arm raised to match the tracked figure](docs/images/room.jpg) |

---

## System Overview

```
[iPhone (ARKit)]                [3× ESP32 + MPU6050]
  VIO position                    raw accel + gyro
  chest quaternion                  20 Hz UDP packets
       │                                  │
  WebSocket (USB tether)         WiFi UDP :9870
       │                                  │
       ▼                                  ▼
┌─────────────────────────────────────────────────────┐
│                       Mac                           │
│                                                     │
│  udp_ws_bridge.py :8765  ←── ARKT binary frames     │
│                                                     │
│  skeleton_server.py                                 │
│    :8765 (consume frames)  → extract VIO + chest Q  │
│    :8769 (ESP sensor WS)   → receive arm/leg quats  │
│    :8767 (viewer WS out)   → emit merged skel JSON  │
│                                                     │
│  backend/server.py                                  │
│    :9870 UDP ingest → Madgwick filter → FK engine   │
│    :8770 WS out → joint positions + quaternions     │
│                                                     │
└─────────────────────────────────────────────────────┘
       │                │               │
    :8765            :8767           :8770
       └────────────────┴───────────────┘
                        │
              point-cloud/replay.html
              (served locally, port 8080)
              Three.js — live point cloud
                       + skeleton / body mesh
                       + record / replay
```

---

## Hardware

| Component | Qty | Role |
|---|---|---|
| iPhone (ARKit-capable) | 1 | VIO world position + chest orientation; ARKit point cloud |
| ESP32 + MPU6050 | 3 | IMU nodes: raw accel/gyro over WiFi UDP |
| Mac | 1 | Runs all servers and the browser frontend |

**IMU placement:**

| Board | `DEVICE_ID` | Body part |
|---|---|---|
| 1 | `1` | Chest (IMU_1) |
| 2 | `2` | Upper arm (IMU_2) |
| 3 | `3` | Forearm (IMU_3) |

**ESP32 wiring (MPU6050):**

```
VCC → 3V3    GND → GND
SCL → GPIO 22    SDA → GPIO 21
AD0 → GND   (I2C address 0x68)
```

One ESP acts as a WiFi AP (`IS_AP = true`). The others join it as stations. The Mac also connects to the AP network.

---

## Project Structure

```
├── arduino/
│   └── sketch.ino              ESP32 firmware — reads MPU6050, sends UDP packets
│
├── backend/
│   ├── server.py               IMU fusion server (Madgwick + FK + WebSocket :8770)
│   └── requirements.txt
│
├── inverse-kinematics/
│   ├── kinematics.py           FK engine: swing-twist decomposition, bone placement
│   └── configs.py              Arm / leg kinematic chain presets
│
└── point-cloud/
    ├── replay.html             Main UI (hero page + workspace)
    ├── udp_ws_bridge.py        ARKT frame relay :8765
    ├── skeleton_server.py      Skeleton fusion server :8767 / :8769
    ├── serve.sh                HTTP server for ES modules (port 8080)
    ├── contentview.swift       iPhone ARKit app source
    ├── styles/shared.css
    └── js/
        ├── app.js              Entry point — wires all modules
        ├── state.js            Singleton state (no imports)
        ├── websocket.js        WS connections to :8765, :8767, :8770
        ├── point-cloud-buffer.js  ARKT binary frame parse → ring buffer
        ├── skeleton-data.js    Skeleton topology constants
        ├── skeleton-fk.js      FK algorithm (mirrors kinematics.py)
        ├── skeleton-visuals.js Bone lines + body capsule mesh
        ├── scene-main.js       Three.js main 3D view
        ├── scene-avatar.js     Three.js avatar panel
        ├── recording.js        Record / playback / save / load
        ├── imu-config.js       Axis remap settings UI
        ├── hero.js             Hero landing page + PLY cloud
        ├── theme.js            Dark / light mode
        ├── splat-material.js   Gaussian splat ShaderMaterial
        └── ui.js               Toolbar, keyboard shortcuts
```

---

## Setup

### Python environment (backend + servers)

```bash
# From repo root — requires Python 3.12+
python3 -m venv .venv
.venv/bin/pip install -r backend/requirements.txt
```

### ESP32 firmware

Open `arduino/sketch.ino` in the Arduino IDE and set per-board before flashing:

```c
#define DEVICE_ID 1       // 1 = chest, 2 = upper arm, 3 = forearm
#define IS_AP     true    // true on exactly one board; false on the others

const char* AP_SSID     = "Replay";
const char* AP_PASSWORD = "Replay123";

const IPAddress SERVER_IP(192, 168, 4, 10);  // Mac's IP on the AP network
const uint16_t  SERVER_PORT = 9870;
```

---

## Running

Four processes need to be running. Open separate terminals for each.

### 1 — ARKT frame bridge

```bash
.venv/bin/python point-cloud/udp_ws_bridge.py
# Listens on :8765 — iPhone connects here, frontend reads from here
```

### 2 — Skeleton fusion server

```bash
.venv/bin/python point-cloud/skeleton_server.py
# :8765 → consume ARKT frames (chest VIO + quaternion)
# :8769 → ESP arm/leg sensors connect here
# :8767 → emits merged skeleton JSON to frontend
```

### 3 — IMU fusion server

```bash
# Live mode (ESP32 nodes streaming)
.venv/bin/python backend/server.py

# Mock mode — synthetic arm motion, no hardware needed
.venv/bin/python backend/server.py --mock

# Custom ports if needed
.venv/bin/python backend/server.py --udp-port 9870 --port 8770
```

### 4 — Frontend

```bash
cd point-cloud && ./serve.sh
# Serves replay.html at http://localhost:8080
```

Open `http://localhost:8080` in Chrome or Safari. Hit **Launch Workspace** to enter the 3D viewer.

### iPhone app

Build and run `point-cloud/contentview.swift` in Xcode. The app tries several host IPs in order (USB tether, hotspot, mDNS) — connect the iPhone via USB and ensure Internet Sharing is active on the Mac for the tether route to work.
Full XCode source at [priyam-k/replay-arkit](https://github.com/priyam-k/replay-arkit/)

---

## Keyboard Shortcuts (workspace)

| Key | Action |
|---|---|
| `R` | Start / stop recording |
| `L` | Return to live mode |
| `K` | Calibrate (T-pose — hold arms out, press K) |
| `S` | Save recording to `.replay` file |
| `B` | Toggle skeleton / body mesh view |
| `C` | Clear live point cloud |
| `Space` | Play / pause replay |
| `← →` | Step through replay frames |

---

## Ports Reference

| Port | Protocol | Service |
|---|---|---|
| `8080` | HTTP | Frontend (replay.html) |
| `8765` | WebSocket | ARKT frame bridge — iPhone + frontend |
| `8767` | WebSocket | Skeleton JSON output → frontend |
| `8769` | WebSocket | ESP32 arm/leg sensor input |
| `8770` | WebSocket | IMU fusion server → frontend |
| `9870` | UDP | ESP32 raw IMU packet ingest |
