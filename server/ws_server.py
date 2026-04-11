"""
WebSocket server — broadcasts PoseFrame JSON at localhost:8765.

Two message flows:
  incoming  {type: "debug_input", sensors: {chest: {pitch,roll,yaw}, ...}}
            → recompute FK → broadcast PoseFrame to all clients
  outgoing  PoseFrame JSON (sent on connect + on every debug_input)

Run with:
  python -m server.ws_server          (from repo root)
  python server/ws_server.py          (standalone, handles import either way)
"""
from __future__ import annotations

import asyncio
import json
import time
from typing import Any

try:
    from .schemas import Calibration, CleanFrame, SensorReading, empty_form
    from .kinematics import solve_pose
except ImportError:
    from schemas import Calibration, CleanFrame, SensorReading, empty_form  # type: ignore
    from kinematics import solve_pose  # type: ignore

try:
    import websockets
    from scipy.spatial.transform import Rotation as R
except ImportError as e:
    raise SystemExit(f"Missing dependency: {e}. Run: pip install -r server/requirements.txt")

PORT = 8765

DEFAULT_CALIB = Calibration(
    bone_lengths={
        "shin":      0.45,
        "thigh":     0.45,
        "torso":     0.55,
        "upper_arm": 0.28,
        "forearm":   0.26,
        "neck":      0.15,
        "head":      0.13,
    },
    sensor_placements=["chest", "leftUpperArm", "leftForearm"],
    root_anchor="leftAnkle",
)

# Current debug sensor angles, keyed by placement.
# Each value is {pitch, roll, yaw} in degrees.
_sensor_angles: dict[str, dict[str, float]] = {
    "chest":         {"pitch": 0.0, "roll": 0.0, "yaw": 0.0},
    "leftUpperArm":  {"pitch": 0.0, "roll": 0.0, "yaw": 0.0},
    "leftForearm":   {"pitch": 0.0, "roll": 0.0, "yaw": 0.0},
}

_frame_id = 0
_clients: set[Any] = set()


def _euler_to_quat(pitch: float, roll: float, yaw: float) -> tuple[float, float, float, float]:
    """Euler angles (degrees, extrinsic XYZ) → (w, x, y, z) quaternion."""
    r = R.from_euler("xyz", [pitch, roll, yaw], degrees=True)
    x, y, z, w = r.as_quat()
    return (w, x, y, z)


def _build_clean_frame() -> CleanFrame:
    global _frame_id
    _frame_id += 1
    t_ms = int(time.monotonic() * 1000)
    sensors: dict[str, SensorReading] = {}
    for placement, angles in _sensor_angles.items():
        sensors[placement] = SensorReading(
            placement=placement,
            orientation=_euler_to_quat(angles["pitch"], angles["roll"], angles["yaw"]),
            status="ok",
            t_ms=t_ms,
        )
    return CleanFrame(frame_id=_frame_id, t_ms=t_ms, sensors=sensors)


def _current_pose_json() -> str:
    clean = _build_clean_frame()
    pose = solve_pose(clean, DEFAULT_CALIB, empty_form())
    return json.dumps(pose.to_dict())


async def _broadcast(payload: str) -> None:
    if not _clients:
        return
    await asyncio.gather(*[c.send(payload) for c in list(_clients)], return_exceptions=True)


async def handler(ws) -> None:
    _clients.add(ws)
    print(f"[ws] client connected  (total: {len(_clients)})")
    try:
        # Send current pose immediately so the skeleton appears on connect.
        await ws.send(_current_pose_json())

        async for message in ws:
            try:
                data = json.loads(message)
            except json.JSONDecodeError:
                continue

            if data.get("type") == "debug_input":
                for placement, angles in data.get("sensors", {}).items():
                    if placement in _sensor_angles:
                        _sensor_angles[placement]["pitch"] = float(angles.get("pitch", 0))
                        _sensor_angles[placement]["roll"]  = float(angles.get("roll",  0))
                        _sensor_angles[placement]["yaw"]   = float(angles.get("yaw",   0))

                await _broadcast(_current_pose_json())

    except websockets.exceptions.ConnectionClosed:
        pass
    finally:
        _clients.discard(ws)
        print(f"[ws] client disconnected (total: {len(_clients)})")


async def main() -> None:
    async with websockets.serve(handler, "localhost", PORT):
        print(f"IRONFORM WS server  ws://localhost:{PORT}")
        print("Set VITE_WS_URL=ws://localhost:8765 in the frontend .env")
        await asyncio.Future()


if __name__ == "__main__":
    asyncio.run(main())
