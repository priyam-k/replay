"""
IronForm Backend — ESP32/MPU6050 IMU → Forward Kinematics → WebSocket

Listens for binary UDP packets from 3 ESP32 IMU nodes, fuses accel/gyro
into quaternions via Madgwick filter, runs forward kinematics for one
arm or leg, and streams SkeletonFrame JSON to the frontend over WebSocket.

Calibration pipeline:
    1. User sends "calibrate" via WebSocket
    2. Server collects CALIBRATION_FRAMES (~3 s) of quaternion samples
    3. Averages quaternions per IMU using the eigenvalue method
    4. Sets FK engine calibration offsets (inverse of averaged T-pose quats)
    5. Broadcasts calibration progress (0→1) and completion status

Usage:
    python server.py                    # live UDP mode
    python server.py --mock             # synthetic sine-wave arm motion
    python server.py --port 8765        # custom WebSocket port
    python server.py --udp-port 9870    # custom UDP ingest port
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
# UDP / packet constants (must match arduino/sketch.ino)
# ---------------------------------------------------------------------------
# MPU6050 raw 16-bit ranges: ±2 g accel, ±250 °/s gyro. The ESP32 sends
# raw ints; we convert here so the Madgwick pipeline stays unchanged.
ACCEL_SCALE = 2.0 / 32768.0
GYRO_SCALE = 250.0 / 32768.0

# Default UDP ingest port. ESP32 nodes send 15-byte packets: '<BH6h' =
# (device_id, sequence_num, ax, ay, az, gx, gy, gz).
DEFAULT_UDP_PORT = 9870
IMU_PACKET_FMT = "<BH6h"
IMU_PACKET_SIZE = struct.calcsize(IMU_PACKET_FMT)

TARGET_NAMES = ["IMU_1", "IMU_2", "IMU_3"]
NOMINAL_SAMPLE_DT = 1.0 / 20.0
MIN_SAMPLE_DT = 1.0 / 200.0
MAX_SAMPLE_DT = 0.25

# Stationary detection + gyro bias adaptation. The MPU6050 has enough zero-rate
# offset that even a few tenths of a degree/sec will accumulate into visible
# arm drift over a replay, so we continuously learn the bias whenever a sensor
# appears still and also re-estimate it during T-pose calibration.
STATIONARY_ACCEL_TOL_G = 0.12
STATIONARY_GYRO_THRESH = math.radians(6.0)
BIAS_UPDATE_TIME_CONSTANT = 6.0
ZERO_RATE_GYRO_THRESH = math.radians(0.35)

# Map the 1-byte DEVICE_ID from each ESP32 sketch to a logical IMU name.
IMU_ID_MAP: Dict[int, str] = {1: "IMU_1", 2: "IMU_2", 3: "IMU_3"}

# An IMU is considered "connected" if we've received a packet within this
# many seconds (roughly 2× the 20 Hz sample period with slack).
IMU_STALE_TIMEOUT = 2.0

# ---------------------------------------------------------------------------
# Point-cloud skeleton relay
# ---------------------------------------------------------------------------
# skeleton_server.py (port 8769) accepts:  {"id": "upper_arm_r", "q": [x,y,z,w]}
# We relay IMU_2 and IMU_3 there so the LiDAR viewer gets arm motion.
# IMU_1 (chest) is intentionally excluded — the iPhone/ARKit stream already
# provides chest orientation into skeleton_server via the ARKT pipeline.
SKELETON_SERVER_URL = "ws://127.0.0.1:8769"

# Coordinate frame conversion: Madgwick world (Z-up, ENU) → Three.js world (Y-up).
# Applied in the relay so the viewer receives arm quaternions already in Y-up frame
# and does NOT need to apply its own QCOORD correction for these sensors.
# Composed: Rx(-90°) * Rz(+90°) maps:
#   Madgwick Z (up)      → Three.js Y (up)
#   arm offset [0,-1,0]  → [1,0,0] (horizontal right in T-pose)
# scipy [x,y,z,w]: [-0.5, 0.5, 0.5, 0.5]
QCOORD_RELAY = Rotation.from_quat([-0.5, 0.5, 0.5, 0.5])

# Maps IMU name → skeleton_server sensor ID → FK joint name (for calibration lookup)
SKELETON_RELAY_MAP: Dict[str, tuple] = {
    "IMU_2": ("upper_arm_r", "upper_arm"),  # tricep sensor → rightShoulder worldRot
    "IMU_3": ("forearm_r",   "forearm"),    # forearm sensor → rightElbow worldRot
    # "IMU_1": ("chest", "chest"),          # skipped — phone handles chest via ARKit
}

_skeleton_ws = None  # live WS connection to skeleton_server, or None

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
device_gyro_biases: Dict[str, np.ndarray] = {
    name: np.zeros(3, dtype=float) for name in TARGET_NAMES
}
latest_accels: Dict[str, np.ndarray] = {
    name: np.array([0.0, 0.0, 1.0], dtype=float) for name in TARGET_NAMES
}
latest_gyros: Dict[str, np.ndarray] = {
    name: np.zeros(3, dtype=float) for name in TARGET_NAMES
}
last_fusion_time: Dict[str, float] = {name: 0.0 for name in TARGET_NAMES}

connected_clients: Set = set()

# Timestamp (time.time()) of the most recent packet per IMU. Zero means
# we have never heard from that IMU since startup.
last_packet_time: Dict[str, float] = {name: 0.0 for name in TARGET_NAMES}


def imu_is_live(name: str) -> bool:
    """An IMU is live if we've received a packet within IMU_STALE_TIMEOUT."""
    ts = last_packet_time[name]
    return ts > 0.0 and (time.time() - ts) < IMU_STALE_TIMEOUT

# Calibration averaging state
calibration_collecting = False
calibration_buffers: Dict[str, List[np.ndarray]] = {name: [] for name in TARGET_NAMES}
calibration_gyro_buffers: Dict[str, List[np.ndarray]] = {name: [] for name in TARGET_NAMES}
calibration_frame_count = 0
calibration_progress = 0.0  # 0.0 → 1.0

# Per-IMU axis remapping: maps each logical axis to a signed physical axis.
# Format per IMU: [[sign, src_index], [sign, src_index], [sign, src_index]]
#   Index 0 = Roll, Index 1 = Pitch, Index 2 = Yaw
#
# Physical motion reference (from T-pose, right arm extended horizontally):
#   IMU_1 (chest): board bottom strapped to chest, USB port facing floor.
#     Board top faces outward → board +X = wearer's LEFT (mirrored), negate X.
#     Board +Y = up, board +Z = forward. → [-X, +Y, -Z]
#   IMU_2 (upper arm):
#     Roll-  = left,  Pitch+ = wrist back,  Yaw- = down
#   IMU_3 (forearm):
#     Roll+  = left (forward),  Pitch- = wrist back,  Yaw+ = up
axis_remaps: Dict[str, list] = {
    "IMU_1": [[-1, 0], [1, 1], [-1, 2]],  # chest:     Roll=-X, Pitch=+Y, Yaw=-Z
    "IMU_2": [[1, 1],  [1, 2], [-1, 0]],  # upper arm: Roll=+Y, Pitch=+Z, Yaw=-X
    "IMU_3": [[1, 1],  [-1, 2], [-1, 0]], # forearm:   Roll=+Y, Pitch=-Z, Yaw=-X
}

AXIS_LABELS = {"+X": [1, 0], "-X": [-1, 0], "+Y": [1, 1], "-Y": [-1, 1], "+Z": [1, 2], "-Z": [-1, 2], "0": [0, 0]}


def apply_remap(raw: np.ndarray, remap: list) -> np.ndarray:
    """Apply axis remap: swap and negate axes according to remap config."""
    out = np.empty(3)
    for i, (sign, src) in enumerate(remap):
        out[i] = sign * raw[src]
    return out


def compute_sample_dt(name: str, now: float) -> float:
    """Use wall-clock packet spacing instead of assuming a perfect 20 Hz stream."""
    prev = last_fusion_time[name]
    last_fusion_time[name] = now
    if prev <= 0.0:
        return NOMINAL_SAMPLE_DT
    return float(np.clip(now - prev, MIN_SAMPLE_DT, MAX_SAMPLE_DT))


def imu_is_stationary(accel: np.ndarray, gyro: np.ndarray) -> bool:
    """Detect stillness so we can learn gyro zero-rate bias safely."""
    accel_norm = np.linalg.norm(accel)
    gyro_norm = np.linalg.norm(gyro)
    return abs(accel_norm - 1.0) <= STATIONARY_ACCEL_TOL_G and gyro_norm <= STATIONARY_GYRO_THRESH


def update_gyro_bias(name: str, gyro: np.ndarray, dt: float, stationary: bool) -> None:
    """Low-pass the zero-rate bias only while the IMU appears motionless."""
    if not stationary:
        return
    alpha = 1.0 - math.exp(-dt / BIAS_UPDATE_TIME_CONSTANT)
    device_gyro_biases[name] = (
        (1.0 - alpha) * device_gyro_biases[name] + alpha * gyro
    )


def reset_imu_filter_state(name: str) -> None:
    """Reset fusion state after remaps/mode changes so convergence restarts cleanly."""
    device_filters[name] = Madgwick(gain=0.1, frequency=20.0)
    device_quats[name] = np.array([1.0, 0.0, 0.0, 0.0])
    device_gyro_biases[name] = np.zeros(3, dtype=float)
    latest_gyros[name] = np.zeros(3, dtype=float)
    last_fusion_time[name] = 0.0


# ---------------------------------------------------------------------------
# UDP ingest — one asyncio datagram endpoint for all IMUs
# ---------------------------------------------------------------------------
def process_imu_packet(data: bytes, addr) -> None:
    """Parse one ESP32 UDP packet and feed it into the Madgwick pipeline."""
    if len(data) < IMU_PACKET_SIZE:
        return
    try:
        device_id, _seq, ax, ay, az, gx, gy, gz = struct.unpack(
            IMU_PACKET_FMT, data[:IMU_PACKET_SIZE]
        )
    except struct.error:
        return

    name = IMU_ID_MAP.get(device_id)
    if name is None:
        return

    # First packet from this IMU — log once so operators can see it came online.
    if last_packet_time[name] == 0.0:
        print(f"[UDP] {name} online from {addr[0]}:{addr[1]}")

    try:
        accel_raw = np.array([ax, ay, az], dtype=float) * ACCEL_SCALE
        gyro_raw = np.radians(np.array([gx, gy, gz], dtype=float) * GYRO_SCALE)

        remap = axis_remaps[name]
        accel = apply_remap(accel_raw, remap)
        gyro = apply_remap(gyro_raw, remap)
        latest_accels[name] = accel
        latest_gyros[name] = gyro

        now = time.perf_counter()
        dt = compute_sample_dt(name, now)
        stationary = imu_is_stationary(accel, gyro)
        update_gyro_bias(name, gyro, dt, stationary)
        gyro_corrected = gyro - device_gyro_biases[name]
        if stationary and np.linalg.norm(gyro_corrected) < ZERO_RATE_GYRO_THRESH:
            gyro_corrected = np.zeros(3, dtype=float)

        q = device_quats[name]
        device_quats[name] = device_filters[name].updateIMU(
            q, gyr=gyro_corrected, acc=accel, dt=dt
        )
        last_packet_time[name] = time.time()
    except Exception as e:
        print(f"[UDP] {name} processing error: {e}")


class IMUDatagramProtocol(asyncio.DatagramProtocol):
    """asyncio UDP endpoint that dispatches packets to process_imu_packet."""

    def connection_made(self, transport):
        self.transport = transport
        sock = transport.get_extra_info("sockname")
        print(f"[UDP] Listening for IMU packets on {sock[0]}:{sock[1]}")

    def datagram_received(self, data, addr):
        process_imu_packet(data, addr)

    def error_received(self, exc):
        print(f"[UDP] Error: {exc}")


async def start_udp_listener(udp_port: int):
    """Bind the UDP ingest socket. Runs for the lifetime of the process."""
    loop = asyncio.get_running_loop()
    await loop.create_datagram_endpoint(
        IMUDatagramProtocol,
        local_addr=("0.0.0.0", udp_port),
    )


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
        calibration_gyro_buffers[name] = []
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
        calibration_gyro_buffers[imu_name].append(latest_gyros[imu_name].copy())

    calibration_frame_count += 1
    calibration_progress = min(1.0, calibration_frame_count / CALIBRATION_FRAMES)

    if calibration_frame_count >= CALIBRATION_FRAMES:
        # Averaging complete — compute mean quaternion per IMU and set calibration
        cal_quats = {}
        imu_joint_map = MODE_CONFIGS[current_mode]["imu_joint_map"]
        for imu_name, joint_name in imu_joint_map.items():
            avg_q = average_quaternions(calibration_buffers[imu_name])
            cal_quats[joint_name] = avg_q
            if calibration_gyro_buffers[imu_name]:
                device_gyro_biases[imu_name] = np.mean(
                    np.array(calibration_gyro_buffers[imu_name]), axis=0
                )
            print(f"[CAL] {imu_name} ({joint_name}): avg_q = {avg_q}")
            print(f"[CAL] {imu_name} gyro bias = {device_gyro_biases[imu_name]}")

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

    # Per-IMU raw quaternions and world positions for 3D sensor overlay
    imu_quaternions = {}
    imu_positions = {}
    for imu_name, joint_name in imu_joint_map.items():
        q = device_quats[imu_name]  # Madgwick [w, x, y, z]
        imu_quaternions[imu_name] = [float(q[0]), float(q[1]), float(q[2]), float(q[3])]
        frontend_name = fk_to_frontend.get(joint_name)
        if frontend_name and frontend_name in joints:
            imu_positions[imu_name] = joints[frontend_name]

    return {
        "joints": joints,
        "activeJoints": active_joints,
        "euler_angles": euler_angles,
        "decomposed_angles": frame.get("decomposed_angles", {}),
        "imu_quaternions": imu_quaternions,
        "imu_positions": imu_positions,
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
    for name in TARGET_NAMES:
        reset_imu_filter_state(name)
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
        reset_imu_filter_state(imu_name)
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


async def skeleton_relay_loop():
    """Maintain a persistent WS connection to skeleton_server:8769.
    Reconnects automatically. The broadcast_loop sends quaternions each tick
    by writing to _skeleton_ws whenever it is not None.
    """
    global _skeleton_ws
    while True:
        try:
            async with websockets.connect(SKELETON_SERVER_URL, max_size=64 * 1024) as ws:
                print(f"[RELAY] Connected to skeleton_server at {SKELETON_SERVER_URL}")
                _skeleton_ws = ws
                await ws.wait_closed()
                print("[RELAY] skeleton_server connection closed")
        except Exception as e:
            print(f"[RELAY] skeleton_server unavailable ({e}) — retry in 2s")
        finally:
            _skeleton_ws = None
        await asyncio.sleep(2.0)


async def broadcast_loop(mock: bool, fps: int = 20):
    """Compute and broadcast frames at a fixed rate."""
    interval = 1.0 / fps
    while True:
        if mock:
            mock_update()
            imu_status = {name: True for name in TARGET_NAMES}
        else:
            imu_status = {name: imu_is_live(name) for name in TARGET_NAMES}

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

        # ── Relay arm quaternions to skeleton_server (point-cloud pipeline) ──
        # Madgwick gives [w,x,y,z]; skeleton_server expects [x,y,z,w].
        # Apply T-pose calibration offset if available so the viewer sees a
        # rest-pose-relative rotation rather than a raw boot-frame quaternion.
        if _skeleton_ws is not None:
            cal = fk_engine.calibration_quats  # dict of joint_name→[x,y,z,w] or None
            for imu_name, (sensor_id, fk_joint) in SKELETON_RELAY_MAP.items():
                q_wxyz = device_quats[imu_name]  # Madgwick [w, x, y, z]
                q_scipy = np.array([q_wxyz[1], q_wxyz[2], q_wxyz[3], q_wxyz[0]])  # → [x,y,z,w]

                if cal is not None and fk_joint in cal:
                    # cal[fk_joint] is already inv(q_tpose) as a Rotation object.
                    # q_rel = inv(q_tpose) * q_live — rotation relative to T-pose frame.
                    q_calibrated = cal[fk_joint] * Rotation.from_quat(q_scipy)
                else:
                    q_calibrated = Rotation.from_quat(q_scipy)

                # Apply Z-up (Madgwick) → Y-up (Three.js) frame conversion here
                # so the viewer receives arm quaternions already in the Three.js world
                # frame and skips its own QCOORD correction for these sensors.
                q_yup = QCOORD_RELAY * q_calibrated
                q_xyzw = q_yup.as_quat().tolist()

                try:
                    await _skeleton_ws.send(json.dumps({"id": sensor_id, "q": q_xyzw}))
                except Exception:
                    pass  # relay loop will reconnect

        await asyncio.sleep(interval)


async def run(port: int, udp_port: int, mock: bool):
    print(f"[SERVER] Starting on ws://localhost:{port}")
    print(f"[SERVER] Mode: {'MOCK' if mock else 'UDP LIVE'}")
    print(f"[SERVER] UDP ingest: :{udp_port}  (ESP32 → Madgwick → quaternions)")
    print(f"[SERVER] Skeleton relay: → {SKELETON_SERVER_URL}  (upper_arm_r, forearm_r)")
    print(f"[SERVER] Chest sensor omitted — phone ARKit handles chest via :8765 bridge")

    tasks = [
        asyncio.create_task(broadcast_loop(mock)),
        asyncio.create_task(skeleton_relay_loop()),  # forward arm quats to point-cloud pipeline
    ]

    if not mock:
        await start_udp_listener(udp_port)

    async with websockets.asyncio.server.serve(ws_handler, "0.0.0.0", port):
        await asyncio.gather(*tasks)


# ---------------------------------------------------------------------------
# Entry
# ---------------------------------------------------------------------------
def main():
    parser = argparse.ArgumentParser(description="IronForm IMU → WebSocket server")
    parser.add_argument("--port", type=int, default=8770,
                        help="WebSocket port for the frontend (avoid 8765=ARKit bridge, 8767=skeleton out, 8769=ESP sensor in)")
    parser.add_argument("--udp-port", type=int, default=DEFAULT_UDP_PORT,
                        help="UDP port for ESP32 IMU ingest")
    parser.add_argument("--mock", action="store_true", help="Use synthetic data instead of live UDP")
    args = parser.parse_args()

    try:
        asyncio.run(run(args.port, args.udp_port, args.mock))
    except KeyboardInterrupt:
        print("\nShutdown.")


if __name__ == "__main__":
    main()
