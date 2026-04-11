# Running IronForm

## Backend (Python WebSocket Server)

The backend connects to 3 Arduino IMUs over BLE, runs forward kinematics, and streams skeleton data to the frontend via WebSocket.

### First-time setup

```bash
cd backend
python3.12 -m venv .venv
.venv/bin/pip install -r requirements.txt
```

### Start the server

```bash
cd backend

# Live mode (IMUs connected via BLE)
.venv/bin/python server.py

# Mock mode (synthetic arm motion, no hardware needed)
.venv/bin/python server.py --mock

# Custom port (default is 8765)
.venv/bin/python server.py --port 9000
```

The server runs at `ws://localhost:8765` by default.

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

## Arduino Setup

Each IMU board must be flashed with a unique `DEVICE_NAME` in `arduino/sketch.ino`:

| Board | `DEVICE_NAME` | Body Part |
|-------|---------------|-----------|
| 1     | `IMU_1`       | Chest     |
| 2     | `IMU_2`       | Upper Arm |
| 3     | `IMU_3`       | Forearm   |

Change line 4 in `arduino/sketch.ino` before flashing each board:

```c
#define DEVICE_NAME "IMU_1"  // change per board
```

---

## Summary

| Service  | URL                     | Command                        |
|----------|-------------------------|--------------------------------|
| Backend  | `ws://localhost:8765`   | `.venv/bin/python server.py`   |
| Frontend | `http://localhost:5173` | `npm run dev`                  |

Start the backend first, then the frontend.
