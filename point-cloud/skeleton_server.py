"""
IMU Skeleton Fusion Server

Sits alongside the point-cloud pipeline and fuses pose data from multiple sources:

  bridge (:8765)  ──ARKT frames──► skeleton_server ──JSON skeleton──► viewer (:8767)
  ESP/MPU nodes   ──JSON quats──► (:8769)           ↗

Sources:
  • Phone (chest) — from existing ARKT binary frames via bridge :8765
    Provides: VIO world-space position + CMMotionManager chest quaternion
  • ESP/MPU sensor nodes — WebSocket clients connecting to :8769
    Send once per update: {"id": "upper_arm_l", "q": [x, y, z, w]}
    Valid IDs: upper_arm_l, forearm_l, upper_arm_r, forearm_r,
               upper_leg_l, lower_leg_l, upper_leg_r, lower_leg_r

Output on :8767 (~10 Hz, JSON):
  {
    "ts":   1234.567,          # ARKit frame timestamp
    "root": [x, y, z],        # VIO chest position (metres, world-space)
    "quats": {                 # sensor id → [x, y, z, w]
      "chest":       [...],
      "upper_arm_l": [...],    # only present if that sensor is connected
      ...
    },
    "active": ["chest", "upper_arm_l"]   # sensors reporting this frame
  }

Run:
    python3 point-cloud/skeleton_server.py
"""

import asyncio
import json
import struct
import time

import websockets

# ── Ports ────────────────────────────────────────────────────────────────────
BRIDGE_URL   = "ws://127.0.0.1:8765"   # receive ARKT frames from bridge
ESP_PORT     = 8769                     # ESP sensors connect here as WS clients
VIEWER_PORT  = 8767                     # viewers connect here for skeleton JSON

# ── ARKT binary frame constants ───────────────────────────────────────────────
ARKT_MAGIC  = 0x41524b54
ARKT_HEADER = 96

# ── Shared state ──────────────────────────────────────────────────────────────
_state = {
    "ts":     0.0,
    "root":   [0.0, 0.0, 0.0],
    "quats":  {},      # sensor_id → [x, y, z, w]
    "active": set(),
}

_viewers:     set = set()
_esp_sensors: set = set()   # connected ESP sensor WS connections


def _parse_arkt(buf: bytes) -> bool:
    """
    Extract phone pose from ARKT binary frame.
    Returns True if the frame was valid and state was updated.
    """
    if len(buf) < ARKT_HEADER:
        return False
    if struct.unpack_from("<I", buf, 0)[0] != ARKT_MAGIC:
        return False

    ts   = struct.unpack_from("<d", buf, 4)[0]
    mat  = struct.unpack_from("<16f", buf, 12)
    quat = struct.unpack_from("<4f", buf, 76)   # XYZW at offset 76

    _state["ts"]   = ts
    _state["root"] = [mat[12], mat[13], mat[14]]   # column 3 of the 4×4 matrix

    chest_q = list(quat)
    _state["quats"]["chest"] = chest_q
    _state["active"].add("chest")
    return True


def _build_frame() -> str:
    return json.dumps({
        "ts":     _state["ts"],
        "root":   _state["root"],
        "quats":  _state["quats"],
        "active": list(_state["active"]),
    })


# ── ESP sensor handler ────────────────────────────────────────────────────────

async def _esp_handler(ws):
    """Accept quaternion updates from an ESP/MPU sensor node."""
    _esp_sensors.add(ws)
    try:
        peer = f"{ws.remote_address[0]}:{ws.remote_address[1]}"
    except Exception:
        peer = "?"
    print(f"ESP sensor {peer} connected ({len(_esp_sensors)} sensors)")

    try:
        async for msg in ws:
            try:
                data = json.loads(msg)
                sensor_id = data.get("id")
                q         = data.get("q")   # [x, y, z, w]
                if sensor_id and isinstance(q, list) and len(q) == 4:
                    _state["quats"][sensor_id] = q
                    _state["active"].add(sensor_id)
            except Exception as e:
                print(f"ESP parse error from {peer}: {e}")
    except Exception as exc:
        print(f"ESP sensor {peer} disconnected: {exc}")
    finally:
        _esp_sensors.discard(ws)
        # Mark this sensor's data stale — we don't remove it from quats immediately
        # so the last known pose lingers (joints freeze in last position)
        print(f"ESP sensor {peer} gone ({len(_esp_sensors)} sensors)")


# ── Viewer handler ─────────────────────────────────────────────────────────────

async def _viewer_handler(ws):
    """Send skeleton frames to browser clients."""
    _viewers.add(ws)
    try:
        peer = f"{ws.remote_address[0]}:{ws.remote_address[1]}"
    except Exception:
        peer = "?"
    print(f"viewer {peer} connected ({len(_viewers)} total)")

    # Send current state immediately so late-joiners see something
    try:
        await ws.send(_build_frame())
    except Exception:
        pass

    try:
        async for _ in ws:
            pass   # viewers are receive-only
    except Exception:
        pass
    finally:
        _viewers.discard(ws)
        print(f"viewer {peer} disconnected ({len(_viewers)} total)")


# ── Bridge subscriber (receives ARKT frames) ──────────────────────────────────

async def _bridge_loop():
    """Subscribe to the bridge and parse incoming ARKT frames."""
    while True:
        try:
            async with websockets.connect(
                    BRIDGE_URL, max_size=16 * 1024 * 1024) as ws:
                print(f"subscribed to bridge at {BRIDGE_URL}")
                async for msg in ws:
                    if isinstance(msg, bytes):
                        _parse_arkt(msg)
        except Exception as e:
            print(f"bridge connection lost: {e} — retry in 1s")
            await asyncio.sleep(1)


# ── Broadcast loop (10 Hz) ────────────────────────────────────────────────────

async def _broadcast_loop():
    """Push skeleton frame to all viewers at 10 Hz."""
    while True:
        await asyncio.sleep(0.1)
        if not _viewers or _state["ts"] == 0.0:
            continue
        frame = _build_frame()
        dead = []
        for c in list(_viewers):
            try:
                await c.send(frame)
            except Exception:
                dead.append(c)
        for c in dead:
            _viewers.discard(c)


# ── Entry point ───────────────────────────────────────────────────────────────

async def main():
    esp_server = await websockets.serve(
        _esp_handler, "0.0.0.0", ESP_PORT, max_size=64 * 1024)
    viewer_server = await websockets.serve(
        _viewer_handler, "0.0.0.0", VIEWER_PORT, max_size=64 * 1024)

    print(f"skeleton_server running")
    print(f"  ESP sensors  → ws://0.0.0.0:{ESP_PORT}")
    print(f"  viewers      ← ws://0.0.0.0:{VIEWER_PORT}")
    print(f"  bridge       → {BRIDGE_URL}")
    print()
    print("ESP sensor JSON format:  {\"id\": \"upper_arm_l\", \"q\": [x, y, z, w]}")
    print("Valid sensor IDs:  upper_arm_l, forearm_l, upper_arm_r, forearm_r,")
    print("                   upper_leg_l, lower_leg_l, upper_leg_r, lower_leg_r")

    await asyncio.gather(
        _bridge_loop(),
        _broadcast_loop(),
    )
    esp_server.close()
    viewer_server.close()


if __name__ == "__main__":
    asyncio.run(main())
