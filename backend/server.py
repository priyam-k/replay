"""
IronForm Backend — BLE IMU → Forward Kinematics → WebSocket

Connects to 3 Arduino IMUs over BLE, fuses accel/gyro into quaternions
via Madgwick filter, runs forward kinematics for one arm, and streams
SkeletonFrame JSON to the frontend over WebSocket.

Calibration pipeline:
    1. User sends "calibrate" via WebSocket
    2. Server collects CALIBRATION_FRAMES (~3 s) of quaternion samples
    3. Averages quaternions per IMU using the eigenvalue method
    4. Sets FK engine calibration offsets (inverse of averaged T-pose quats)
    5. Broadcasts calibration progress (0→1) and completion status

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
from typing import Dict, List, Optional, Set

import numpy as np
from ahrs.filters import Madgwick
from scipy.spatial.transform import Rotation
import websockets
import websockets.asyncio.server

# Add inverse-kinematics to path so we can import the FK engine
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "inverse-kinematics"))
from kinematics import ForwardKinematics, JointAxisConfig, average_quaternions
from configs import create_arm_config, create_leg_config

# ---------------------------------------------------------------------------
# BLE constants (must match sketch.ino)
# ---------------------------------------------------------------------------
CHAR_UUID = "19B10001-E8F2-537E-4F6C-D104768A1214"
ACCEL_SCALE = 2.0 / 32768.0
GYRO_SCALE = 250.0 / 32768.0

TARGET_NAMES = ["IMU_1", "IMU_2", "IMU_3"]

# ---------------------------------------------------------------------------
# Per-mode configurations
# ---------------------------------------------------------------------------
MODE_CONFIGS = {
    "arm": {
        "imu_joint_map": {
            "IMU_1": "chest",
            "IMU_2": "upper_arm",
            "IMU_3": "forearm",
        },
        "fk_to_frontend": {
            "root":      "hip",
            "chest":     "chest",
            "shoulder":  "rightShoulder",
            "upper_arm": "rightElbow",
            "forearm":   "rightWrist",
        },
        "active_joints": ["hip", "chest", "rightShoulder", "rightElbow", "rightWrist"],
        "create_config": create_arm_config,
        "imu_labels": {"IMU_1": "CHEST", "IMU_2": "UPPER ARM", "IMU_3": "FOREARM"},
    },
    "leg": {
        "imu_joint_map": {
            "IMU_1": "chest",
            "IMU_2": "upper_leg",
            "IMU_3": "lower_leg",
        },
        "fk_to_frontend": {
            "root":      "hip",
            "chest":     "chest",
            "left_hip":  "leftHip",
            "upper_leg": "leftKnee",
            "lower_leg": "leftAnkle",
        },
        "active_joints": ["hip", "chest", "leftHip", "leftKnee", "leftAnkle"],
        "create_config": create_leg_config,
        "imu_labels": {"IMU_1": "CHEST", "IMU_2": "THIGH", "IMU_3": "SHIN"},
    },
}

# Rest-pose hip position (frontend anchor)
HIP_POS = [0.0, 1.0, 0.0]

# Calibration: number of frames to average (~3 s at 20 Hz)
CALIBRATION_FRAMES = 60

# ---------------------------------------------------------------------------
# Shared state
# ---------------------------------------------------------------------------
current_mode = "arm"
fk_engine = ForwardKinematics(create_arm_config(), smooth_alpha=0.3)
calibration_captured = False

device_quats: Dict[str, np.ndarray] = {
    name: np.array([1.0, 0.0, 0.0, 0.0]) for name in TARGET_NAMES
}
device_filters: Dict[str, Madgwick] = {
    name: Madgwick(gain=0.1, frequency=20.0) for name in TARGET_NAMES
}

connected_clients: Set = set()

# Track which IMUs are currently connected
imu_connected: Dict[str, bool] = {name: False for name in TARGET_NAMES}

# Calibration averaging state
calibration_collecting = False
calibration_buffers: Dict[str, List[np.ndarray]] = {name: [] for name in TARGET_NAMES}
calibration_frame_count = 0
calibration_progress = 0.0  # 0.0 → 1.0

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

AXIS_LABELS = {"+X": [1, 0], "-X": [-1, 0], "+Y": [1, 1], "-Y": [-1, 1], "+Z": [1, 2], "-Z": [-1, 2], "0": [0, 0]}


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
        device = await BleakScanner.find_device_by_name(device_name, timeout=3.0)
        if device:
            print(f"[{device_name}] Found ({device.address}) — connecting...")
            try:
                async with BleakClient(
                    device,
                    timeout=10.0,
                    disconnected_callback=lambda c: print(f"[{device_name}] Disconnected callback fired"),
                ) as client:
                    print(f"[{device_name}] Connected (MTU: {client.mtu_size}).")
                    imu_connected[device_name] = True
                    await client.start_notify(CHAR_UUID, make_ble_callback(device_name))

                    # Keep-alive loop: poll connection faster to detect drops
                    while client.is_connected:
                        await asyncio.sleep(0.5)

            except Exception as e:
                print(f"[{device_name}] Error: {e}")
            finally:
                imu_connected[device_name] = False
        else:
            print(f"[{device_name}] Not found.")
        # Short retry delay — get back online fast
        await asyncio.sleep(1)


# ---------------------------------------------------------------------------
# Calibration — averaged T-pose capture
# ---------------------------------------------------------------------------
def start_calibration():
    """Begin collecting calibration frames."""
    global calibration_collecting, calibration_frame_count, calibration_progress
    calibration_collecting = True
    calibration_frame_count = 0
    calibration_progress = 0.0
    for name in TARGET_NAMES:
        calibration_buffers[name] = []
    print("[CAL] Started collecting calibration frames...")


def collect_calibration_sample():
    """
    Collect one calibration sample from current device quaternions.
    Called once per broadcast tick while calibration_collecting is True.
    Returns True when collection is complete.
    """
    global calibration_frame_count, calibration_progress, calibration_collecting, calibration_captured

    if not calibration_collecting:
        return False

    for imu_name in TARGET_NAMES:
        q = device_quats[imu_name]  # Madgwick output: [w, x, y, z]
        # Convert to scipy convention [x, y, z, w]
        q_scipy = np.array([q[1], q[2], q[3], q[0]])
        calibration_buffers[imu_name].append(q_scipy)

    calibration_frame_count += 1
    calibration_progress = min(1.0, calibration_frame_count / CALIBRATION_FRAMES)

    if calibration_frame_count >= CALIBRATION_FRAMES:
        # Averaging complete — compute mean quaternion per IMU and set calibration
        cal_quats = {}
        imu_joint_map = MODE_CONFIGS[current_mode]["imu_joint_map"]
        for imu_name, joint_name in imu_joint_map.items():
            avg_q = average_quaternions(calibration_buffers[imu_name])
            cal_quats[joint_name] = avg_q
            print(f"[CAL] {imu_name} ({joint_name}): avg_q = {avg_q}")

        fk_engine.set_calibration(cal_quats)
        calibration_captured = True
        calibration_collecting = False
        calibration_progress = 1.0
        print("[CAL] Calibration complete (averaged over "
              f"{CALIBRATION_FRAMES} frames).")
        return True

    return False


# ---------------------------------------------------------------------------
# Forward kinematics → SkeletonFrame
# ---------------------------------------------------------------------------
def quats_to_frame() -> dict:
    """Convert current device quaternions into a frontend SkeletonFrame."""
    mode_cfg = MODE_CONFIGS[current_mode]
    imu_joint_map = mode_cfg["imu_joint_map"]
    fk_to_frontend = mode_cfg["fk_to_frontend"]
    active_joints = mode_cfg["active_joints"]

    # Madgwick outputs quaternions as [w, x, y, z]; scipy expects [x, y, z, w]
    sensor_quats = {}
    for imu_name, joint_name in imu_joint_map.items():
        q = device_quats[imu_name]  # [w, x, y, z]
        sensor_quats[joint_name] = np.array([q[1], q[2], q[3], q[0]])

    frame = fk_engine.compute_frame(sensor_quats)
    coords = frame["coordinates"]

    # Build frontend joint map.
    # FK root sits at HIP_POS; all other joints are offset from there.
    joints = {}
    for fk_name, frontend_name in fk_to_frontend.items():
        if fk_name in coords:
            pos = coords[fk_name]
            joints[frontend_name] = [
                HIP_POS[0] + pos[0],
                HIP_POS[1] + pos[1],
                HIP_POS[2] + pos[2],
            ]

    # Compute Euler angles (roll, pitch, yaw) in degrees for each IMU
    euler_angles = {}
    for imu_name in TARGET_NAMES:
        q = device_quats[imu_name]  # [w, x, y, z]
        r = Rotation.from_quat([q[1], q[2], q[3], q[0]])  # scipy [x,y,z,w]
        roll, pitch, yaw = r.as_euler('xyz', degrees=True)
        euler_angles[imu_name] = {
            "roll": round(roll, 1),
            "pitch": round(pitch, 1),
            "yaw": round(yaw, 1),
        }

    return {
        "joints": joints,
        "activeJoints": active_joints,
        "euler_angles": euler_angles,
        "decomposed_angles": frame.get("decomposed_angles", {}),
    }


# ---------------------------------------------------------------------------
# Mock mode — synthetic arm motion for testing without hardware
# ---------------------------------------------------------------------------
def mock_update():
    """Generate synthetic quaternions. Adapts to current tracking mode."""
    t = time.time()

    if current_mode == "leg":
        # Squat cycle: smooth up/down, ~4 s period
        phase = (math.sin(t * 1.5) + 1) * 0.5  # 0→1→0

        # Chest (IMU_1): slight forward lean during squat
        r = Rotation.from_rotvec([phase * 0.3, 0, 0])
        q = r.as_quat()  # [x,y,z,w]
        device_quats["IMU_1"] = np.array([q[3], q[0], q[1], q[2]])

        # Thigh (IMU_2): hip flexion — large forward rotation
        r = Rotation.from_rotvec([-phase * 1.3, 0, 0])
        q = r.as_quat()
        device_quats["IMU_2"] = np.array([q[3], q[0], q[1], q[2]])

        # Shin (IMU_3): slight forward tilt (shin stays mostly vertical in a squat)
        r = Rotation.from_rotvec([-phase * 0.2, 0, 0])
        q = r.as_quat()
        device_quats["IMU_3"] = np.array([q[3], q[0], q[1], q[2]])
    else:
        # Arm curl cycle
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
def switch_mode(new_mode: str):
    """Switch between arm and leg tracking modes."""
    global current_mode, fk_engine, calibration_captured
    if new_mode not in MODE_CONFIGS:
        print(f"[MODE] Unknown mode: {new_mode}")
        return
    if new_mode == current_mode:
        return
    current_mode = new_mode
    mode_cfg = MODE_CONFIGS[new_mode]
    fk_engine = ForwardKinematics(mode_cfg["create_config"](), smooth_alpha=0.3)
    calibration_captured = False
    print(f"[MODE] Switched to {new_mode.upper()} mode (calibration reset)")


async def ws_handler(websocket):
    connected_clients.add(websocket)
    print(f"[WS] Client connected ({len(connected_clients)} total)")
    try:
        # Send current state on connect
        await websocket.send(json.dumps({"type": "axis_remaps", "remaps": get_remap_labels()}))
        await websocket.send(json.dumps({
            "type": "tracking_mode",
            "mode": current_mode,
            "imu_labels": MODE_CONFIGS[current_mode]["imu_labels"],
        }))
        await websocket.send(json.dumps({
            "type": "axis_configs",
            "configs": get_axis_config_dict(),
        }))

        async for msg in websocket:
            if msg == "calibrate":
                start_calibration()
            elif msg.startswith("mode:"):
                new_mode = msg.split(":", 1)[1].strip().lower()
                switch_mode(new_mode)
                # Broadcast mode change to all clients
                payload = json.dumps({
                    "type": "tracking_mode",
                    "mode": current_mode,
                    "imu_labels": MODE_CONFIGS[current_mode]["imu_labels"],
                })
                await asyncio.gather(
                    *(ws.send(payload) for ws in connected_clients),
                    return_exceptions=True,
                )
            elif msg.startswith("remap:"):
                handle_remap(msg)
                # Broadcast updated remaps to all clients
                payload = json.dumps({"type": "axis_remaps", "remaps": get_remap_labels()})
                await asyncio.gather(
                    *(ws.send(payload) for ws in connected_clients),
                    return_exceptions=True,
                )
            elif msg.startswith("axis_config:"):
                handle_axis_config(msg)
                # Broadcast updated axis configs to all clients
                payload = json.dumps({
                    "type": "axis_configs",
                    "configs": get_axis_config_dict(),
                })
                await asyncio.gather(
                    *(ws.send(payload) for ws in connected_clients),
                    return_exceptions=True,
                )
    except websockets.ConnectionClosed:
        pass
    except Exception as e:
        print(f"[WS] Handler error: {e}")
    finally:
        connected_clients.discard(websocket)
        print(f"[WS] Client disconnected ({len(connected_clients)} total)")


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
        device_filters[imu_name] = Madgwick(gain=0.1, frequency=20.0)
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
        result[imu_name] = [reverse.get(tuple(r), "0" if r[0] == 0 else "+X") for r in remap]
    return result


def handle_axis_config(msg: str):
    """Parse and apply per-joint axis config.

    Format: axis_config:JOINT:tx,ty,tz:fx,fy,fz:hinge:strength
    Example: axis_config:forearm:1,0,0:0,0,1:true:0.0
    """
    try:
        parts = msg.split(":")
        joint_name = parts[1]
        twist = [float(x) for x in parts[2].split(",")]
        flexion = [float(x) for x in parts[3].split(",")]
        is_hinge = parts[4].lower() == "true"
        strength = float(parts[5])

        cfg = JointAxisConfig(
            twist_axis=twist,
            flexion_axis=flexion,
            is_hinge=is_hinge,
            constraint_strength=strength,
        )
        fk_engine.set_joint_axis_config(joint_name, cfg)
        print(f"[AXIS] {joint_name} -> twist={twist}, flex={flexion}, "
              f"hinge={is_hinge}, strength={strength}")
    except Exception as e:
        print(f"[AXIS] Error: {e}")


def get_axis_config_dict() -> Dict[str, dict]:
    """Return current axis configs as JSON-serializable dicts."""
    return {
        name: cfg.to_dict()
        for name, cfg in fk_engine.get_joint_axis_configs().items()
    }


async def broadcast_loop(mock: bool, fps: int = 20):
    """Compute and broadcast frames at a fixed rate."""
    interval = 1.0 / fps
    while True:
        if mock:
            mock_update()
            imu_status = {name: True for name in TARGET_NAMES}
        else:
            imu_status = {name: imu_connected[name] for name in TARGET_NAMES}

        # Collect calibration samples during averaging window
        if calibration_collecting:
            collect_calibration_sample()

        frame_data = quats_to_frame()
        frame_data["imu_status"] = imu_status
        frame_data["calibrated"] = calibration_captured
        frame_data["calibration_progress"] = calibration_progress if calibration_collecting else (1.0 if calibration_captured else 0.0)
        frame_data["tracking_mode"] = current_mode
        frame_data["imu_labels"] = MODE_CONFIGS[current_mode]["imu_labels"]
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
