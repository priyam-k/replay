"""
IronForm Backend — BLE IMU → Forward Kinematics → WebSocket

Connects to 3 Arduino IMUs over BLE, fuses accel/gyro into quaternions
via Madgwick filter, runs forward kinematics for one arm, and streams
SkeletonFrame JSON to the frontend over WebSocket.

Usage:
    python server.py                    # live BLE mode
    python server.py --mock             # synthetic sine-wave arm motion
    python server.py --port 8765        # custom port
"""

import argparse
import asyncio
import json
import math
import struct
import sys
import time
from pathlib import Path
from typing import Dict, Optional, Set

import numpy as np
from ahrs.filters import Madgwick
from scipy.spatial.transform import Rotation
import websockets
import websockets.asyncio.server

# Add inverse-kinematics to path so we can import the FK engine
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "inverse-kinematics"))
from kinematics import ForwardKinematics
from configs import create_arm_config

# ---------------------------------------------------------------------------
# BLE constants (must match sketch.ino)
# ---------------------------------------------------------------------------
CHAR_UUID = "19B10001-E8F2-537E-4F6C-D104768A1214"
ACCEL_SCALE = 2.0 / 32768.0
GYRO_SCALE = 250.0 / 32768.0

# IMU device name  →  FK joint name
IMU_JOINT_MAP = {
    "IMU_1": "chest",      # chest/torso sensor
    "IMU_2": "upper_arm",  # upper arm sensor
    "IMU_3": "forearm",    # forearm sensor
}
TARGET_NAMES = list(IMU_JOINT_MAP.keys())

# FK joint name  →  frontend JointName
FK_TO_FRONTEND = {
    "root":      "hip",
    "chest":     "chest",
    "shoulder":  "rightShoulder",
    "upper_arm": "rightElbow",
    "forearm":   "rightWrist",
}

# Which frontend joints are actively driven
ACTIVE_JOINTS = ["hip", "chest", "rightShoulder", "rightElbow", "rightWrist"]

# Rest-pose hip position (frontend anchor)
HIP_POS = [0.0, 1.0, 0.0]

# ---------------------------------------------------------------------------
# Shared state
# ---------------------------------------------------------------------------
fk_engine = ForwardKinematics(create_arm_config())
calibration_captured = False

device_quats: Dict[str, np.ndarray] = {
    name: np.array([1.0, 0.0, 0.0, 0.0]) for name in TARGET_NAMES
}
device_filters: Dict[str, Madgwick] = {
    name: Madgwick(gain=0.1) for name in TARGET_NAMES
}

connected_clients: Set = set()

# Track which IMUs are currently connected
imu_connected: Dict[str, bool] = {name: False for name in TARGET_NAMES}

# Per-IMU axis remapping: maps each logical axis to a signed physical axis.
# Format per IMU: [[sign, src_index], [sign, src_index], [sign, src_index]]
# IMU_1 (chest): Arduino 101 bottom strapped to chest, USB/power port facing floor.
#   Board top faces outward → board +X = wearer's LEFT (mirrored), so negate X.
#   Board +Y = up, board +Z = forward. → [-X, +Y, +Z]
axis_remaps: Dict[str, list] = {
    "IMU_1": [[-1, 0], [1, 1], [1, 2]],  # chest: -X, +Y, +Z
    "IMU_2": [[1, 0], [1, 1], [1, 2]],    # upper arm: default (adjust via UI)
    "IMU_3": [[1, 0], [1, 1], [1, 2]],    # forearm: default (adjust via UI)
}

AXIS_LABELS = {"+X": [1, 0], "-X": [-1, 0], "+Y": [1, 1], "-Y": [-1, 1], "+Z": [1, 2], "-Z": [-1, 2]}


def apply_remap(raw: np.ndarray, remap: list) -> np.ndarray:
    """Apply axis remap: swap and negate axes according to remap config."""
    out = np.empty(3)
    for i, (sign, src) in enumerate(remap):
        out[i] = sign * raw[src]
    return out


# ---------------------------------------------------------------------------
# BLE handling
# ---------------------------------------------------------------------------
def make_ble_callback(device_name: str):
    """Create a BLE notification callback that updates the Madgwick filter."""
    def callback(_sender, data: bytearray):
        try:
            unpacked = struct.unpack("<H6h", data)
            accel_raw = np.array(unpacked[1:4]) * ACCEL_SCALE
            gyro_raw = np.radians(np.array(unpacked[4:7]) * GYRO_SCALE)

            remap = axis_remaps[device_name]
            accel = apply_remap(accel_raw, remap)
            gyro = apply_remap(gyro_raw, remap)

            q = device_quats[device_name]
            device_quats[device_name] = device_filters[device_name].updateIMU(
                q, gyr=gyro, acc=accel
            )
        except Exception:
            pass
    return callback


async def manage_ble_device(device_name: str):
    """Connect to one BLE IMU with automatic reconnection."""
    from bleak import BleakScanner, BleakClient

    while True:
        print(f"[{device_name}] Scanning...")
        device = await BleakScanner.find_device_by_name(device_name, timeout=5.0)
        if device:
            print(f"[{device_name}] Found — connecting...")
            try:
                async with BleakClient(device, timeout=10.0) as client:
                    print(f"[{device_name}] Connected.")
                    imu_connected[device_name] = True
                    await client.start_notify(CHAR_UUID, make_ble_callback(device_name))
                    while client.is_connected:
                        await asyncio.sleep(2.0)
            except Exception as e:
                print(f"[{device_name}] Error: {e}")
            finally:
                imu_connected[device_name] = False
        else:
            print(f"[{device_name}] Not found.")
        print(f"[{device_name}] Retrying in 2 s...")
        await asyncio.sleep(2)


# ---------------------------------------------------------------------------
# Forward kinematics → SkeletonFrame
# ---------------------------------------------------------------------------
def quats_to_frame(rep_count: int = 0) -> dict:
    """Convert current device quaternions into a frontend SkeletonFrame."""
    # Madgwick outputs quaternions as [w, x, y, z]; scipy expects [x, y, z, w]
    sensor_quats = {}
    for imu_name, joint_name in IMU_JOINT_MAP.items():
        q = device_quats[imu_name]  # [w, x, y, z]
        sensor_quats[joint_name] = np.array([q[1], q[2], q[3], q[0]])

    frame = fk_engine.compute_frame(sensor_quats)
    coords = frame["coordinates"]
    angles = frame["angles"]

    # Build frontend joint map.
    # FK root sits at HIP_POS; all other joints are offset from there.
    joints = {}
    for fk_name, frontend_name in FK_TO_FRONTEND.items():
        if fk_name in coords:
            pos = coords[fk_name]
            joints[frontend_name] = [
                HIP_POS[0] + pos[0],
                HIP_POS[1] + pos[1],
                HIP_POS[2] + pos[2],
            ]

    # Compute a simple elbow angle for the form score
    elbow_angle = angles.get("forearm", 0.0)
    score = max(0, min(100, int(100 - abs(elbow_angle - 90) * 0.5)))

    return {
        "joints": joints,
        "activeJoints": ACTIVE_JOINTS,
        "form": {
            "score": score,
            "errors": [],
            "rep_count": rep_count,
        },
    }


# ---------------------------------------------------------------------------
# Mock mode — synthetic arm motion for testing without hardware
# ---------------------------------------------------------------------------
def mock_update():
    """Generate synthetic quaternions that swing the arm."""
    t = time.time()
    # Upper arm: swing forward/back around Z axis
    angle_upper = math.sin(t * 1.5) * 0.8  # ±0.8 rad
    r_upper = Rotation.from_rotvec([0, 0, angle_upper])
    q_upper = r_upper.as_quat()  # [x,y,z,w]
    device_quats["IMU_2"] = np.array([q_upper[3], q_upper[0], q_upper[1], q_upper[2]])

    # Forearm: additional bend at elbow
    angle_forearm = (math.sin(t * 1.5 + 0.5) + 1) * 0.6  # 0–1.2 rad
    r_forearm = Rotation.from_rotvec([0, 0, angle_forearm])
    q_forearm = r_forearm.as_quat()
    device_quats["IMU_3"] = np.array([q_forearm[3], q_forearm[0], q_forearm[1], q_forearm[2]])

    # Chest stays identity
    device_quats["IMU_1"] = np.array([1.0, 0.0, 0.0, 0.0])


# ---------------------------------------------------------------------------
# WebSocket server
# ---------------------------------------------------------------------------
async def ws_handler(websocket):
    connected_clients.add(websocket)
    print(f"[WS] Client connected ({len(connected_clients)} total)")
    # Send current axis remap state on connect
    try:
        await websocket.send(json.dumps({"type": "axis_remaps", "remaps": get_remap_labels()}))
    except Exception:
        pass
    try:
        async for msg in websocket:
            if msg == "calibrate":
                capture_calibration()
            elif msg.startswith("remap:"):
                handle_remap(msg)
                # Broadcast updated remaps to all clients
                payload = json.dumps({"type": "axis_remaps", "remaps": get_remap_labels()})
                await asyncio.gather(
                    *(ws.send(payload) for ws in connected_clients),
                    return_exceptions=True,
                )
    except websockets.ConnectionClosed:
        pass
    finally:
        connected_clients.discard(websocket)
        print(f"[WS] Client disconnected ({len(connected_clients)} total)")


def capture_calibration():
    """Snapshot current quaternions as the T-pose baseline."""
    global calibration_captured
    cal_quats = {}
    for imu_name, joint_name in IMU_JOINT_MAP.items():
        q = device_quats[imu_name]
        cal_quats[joint_name] = np.array([q[1], q[2], q[3], q[0]])
    fk_engine.set_calibration(cal_quats)
    calibration_captured = True
    print("[CAL] Calibration captured.")


def handle_remap(msg: str):
    """Parse and apply axis remap. Format: remap:IMU_NAME:+X,+Y,+Z"""
    try:
        parts = msg.split(":")
        imu_name = parts[1]
        axes = parts[2].split(",")
        if imu_name not in axis_remaps or len(axes) != 3:
            return
        new_remap = []
        for a in axes:
            a = a.strip().upper()
            if a not in AXIS_LABELS:
                return
            new_remap.append(AXIS_LABELS[a])
        axis_remaps[imu_name] = new_remap
        # Reset Madgwick filter so it re-converges with new axes
        device_filters[imu_name] = Madgwick(gain=0.1)
        device_quats[imu_name] = np.array([1.0, 0.0, 0.0, 0.0])
        # Invalidate calibration since axes changed
        global calibration_captured
        calibration_captured = False
        fk_engine.calibration_quats = None
        print(f"[REMAP] {imu_name} -> {axes} (calibration reset)")
    except Exception as e:
        print(f"[REMAP] Error: {e}")


def get_remap_labels() -> Dict[str, list]:
    """Convert internal remap format to label strings for the frontend."""
    reverse = {tuple(v): k for k, v in AXIS_LABELS.items()}
    result = {}
    for imu_name, remap in axis_remaps.items():
        result[imu_name] = [reverse.get(tuple(r), "+X") for r in remap]
    return result


async def broadcast_loop(mock: bool, fps: int = 20):
    """Compute and broadcast frames at a fixed rate."""
    interval = 1.0 / fps
    while True:
        if mock:
            mock_update()
            imu_status = {name: True for name in TARGET_NAMES}
        else:
            imu_status = {name: imu_connected[name] for name in TARGET_NAMES}

        frame_data = quats_to_frame()
        frame_data["imu_status"] = imu_status
        frame_data["calibrated"] = calibration_captured
        payload = json.dumps(frame_data)

        if connected_clients:
            await asyncio.gather(
                *(ws.send(payload) for ws in connected_clients),
                return_exceptions=True,
            )
        await asyncio.sleep(interval)


async def run(port: int, mock: bool):
    print(f"[SERVER] Starting on ws://localhost:{port}")
    print(f"[SERVER] Mode: {'MOCK' if mock else 'BLE LIVE'}")
    print(f"[SERVER] Set VITE_WS_URL=ws://localhost:{port} in the frontend .env")

    tasks = [
        asyncio.create_task(broadcast_loop(mock)),
    ]

    if not mock:
        for name in TARGET_NAMES:
            tasks.append(asyncio.create_task(manage_ble_device(name)))

    async with websockets.asyncio.server.serve(ws_handler, "0.0.0.0", port):
        await asyncio.gather(*tasks)


# ---------------------------------------------------------------------------
# Entry
# ---------------------------------------------------------------------------
def main():
    parser = argparse.ArgumentParser(description="IronForm IMU → WebSocket server")
    parser.add_argument("--port", type=int, default=8765, help="WebSocket port")
    parser.add_argument("--mock", action="store_true", help="Use synthetic data instead of BLE")
    args = parser.parse_args()

    try:
        asyncio.run(run(args.port, args.mock))
    except KeyboardInterrupt:
        print("\nShutdown.")


if __name__ == "__main__":
    main()
