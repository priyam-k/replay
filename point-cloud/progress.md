# Point Cloud + Skeleton Pipeline — Progress

## Goal
Stream a live colored 3D point cloud from an iPhone (ARKit + LiDAR) to a desktop viewer, and overlay a real-time animated skeleton driven by phone IMU (chest) + ESP/MPU sensor nodes (arms/legs). Supports recording sessions and scrubbing through skeleton motion while the environment point cloud stays static.

---

## Current architecture

```
iPhone 13 Pro (ARKit + LiDAR)
   │  URLSessionWebSocketTask, binary ARKT frames, 10 Hz
   ▼
Mac: udp_ws_bridge.py  (:8765, pure WS relay)
   │  broadcasts to ALL connected clients
   ├──► viewer.html        — point cloud display
   └──► skeleton_server.py — extracts phone pose + fuses ESP sensor data
           │  broadcasts JSON skeleton frames on :8767
           ▼
        viewer.html        — skeleton overlay + timeline scrubber

ESP/MPU sensor nodes (WiFi)
   │  JSON WebSocket: {"id": "upper_arm_l", "q": [x,y,z,w]}
   └──► skeleton_server.py (:8769)
```

**Note:** `udp_ws_bridge.py` is misnamed — it no longer touches UDP. It's a dumb WS relay.

---

## How to run

```bash
# Terminal 1 — always needed
python3 point-cloud/udp_ws_bridge.py

# Terminal 2 — needed for skeleton overlay
python3 point-cloud/skeleton_server.py

# Browser — open viewer.html  (connects to :8765 for point cloud, :8767 for skeleton)

# iPhone — build + run in Xcode (target iOS 26.0, tested on iPhone 13 Pro / iOS 26.4)
```

Dependencies (in `.venv`):
```bash
.venv/bin/pip install pyvista scipy websockets pymeshlab
```

---

## Binary frame format (ARKT) — phone → bridge → viewer

Little-endian, 96-byte header + variable-length points:
```
offset  0: u32  magic = 0x41524b54 ("ARKT")
offset  4: f64  timestamp (ARKit seconds)
offset 12: f32  cameraMatrix[16]  (col-major 4×4, world-space)
offset 76: f32  quatXYZW[4]       ← CMMotionManager device attitude (absolute world-space)
offset 92: u32  pointCount
offset 96: pointCount × { f32 x, f32 y, f32 z, u8 r, u8 g, u8 b }  — 15 bytes each
```

Camera position is at `mat[12], mat[13], mat[14]` (column 3 of the 4×4 matrix).
Quaternion at offset 76 is the phone's absolute orientation from CoreMotion — used as the "chest" sensor.

---

## Point cloud viewer ([viewer.html](viewer.html))

### Rendering
- **Custom Gaussian-disk shader** (not PointsMaterial): each point renders as a smooth soft circle with Gaussian alpha falloff. Dense regions look nearly solid — similar to Gaussian splatting aesthetic without any training.
- 300k point ring buffer (overwrites oldest on overflow, ~15 s of live data)
- OrbitControls (importmap + ES module approach — `three@0.152.2/examples/jsm/`)

### State machine
- `live` — streaming, ring buffer updating
- `recording` — streaming + accumulating into static recBuffer (500k cap) + recording skeleton timesteps
- `frozen` — websocket paused, static point cloud + skeleton timeline scrubber visible

### Keys
| Key | Action |
|-----|--------|
| `[R]` | Start/stop recording |
| `[L]` | Back to live mode |
| `[S]` | Save session as `.ironform` file |
| `[C]` | Clear live point buffer |
| `←` `→` | Step skeleton frames (frozen mode) |

### Save format (.ironform)
```
magic "IRONFRM\0" (8 bytes)
u32 pointCount
f32[ptCount×3] xyz positions
u8[ptCount×3]  rgb colors
u32 skelFrameCount
u32 skelJsonByteLength
utf-8 JSON: array of skeleton frames
```
~6 MB for a 20s scan (500k pts) + ~2 KB for skeleton frames. Drag-drop onto the viewer to reload.

---

## Skeleton system ([skeleton_server.py](skeleton_server.py) + viewer.html)

### skeleton_server.py
- **Port :8769** — ESP/MPU sensors connect as WS clients, send: `{"id": "upper_arm_l", "q": [x,y,z,w]}`
- **Port :8767** — viewers connect, receive JSON skeleton frames at 10 Hz:
  ```json
  {"ts": 1234.567, "root": [x,y,z], "quats": {"chest": [...], "upper_arm_l": [...]}, "active": ["chest","upper_arm_l"]}
  ```
- Subscribes to bridge (:8765) as a client to extract phone VIO position + chest quaternion from ARKT frames
- Joints without a connected sensor freeze at last-known pose (stiff limb behavior)

### ESP sensor IDs (valid values for `"id"` field)
`upper_arm_l`, `forearm_l`, `upper_arm_r`, `forearm_r`, `upper_leg_l`, `lower_leg_l`, `upper_leg_r`, `lower_leg_r`

### Forward kinematics (in viewer.html JS)
- Joint hierarchy + REST_OFFSET ported from `frontend/src/defaultPose.ts`
- Root joint = `hip`, derived from VIO chest position by subtracting the chest-to-hip offset rotated by chest quaternion
- Each joint: `worldRot = sensorQuat if sensor present else parentWorldRot`
- Each joint position: `pos[joint] = pos[parent] + parentWorldRot.apply(REST_OFFSET[joint])`
- Sensors give **absolute world-space orientation** (CMMotionManager / MPU DMP mode) — no composition with parent needed, just use directly

### Skeleton joint hierarchy (from defaultPose.ts)
```
hip (root, derived from VIO chest pos)
├── chest         [sensor: "chest" = phone IMU]
│   ├── neck
│   │   └── head
│   ├── leftShoulder
│   │   └── leftElbow  [sensor: "upper_arm_l"]
│   │       └── leftWrist  [sensor: "forearm_l"]
│   └── rightShoulder
│       └── rightElbow  [sensor: "upper_arm_r"]
│           └── rightWrist  [sensor: "forearm_r"]
└── leftHip
│   └── leftKnee   [sensor: "upper_leg_l"]
│       └── leftAnkle  [sensor: "lower_leg_l"]
└── rightHip
    └── rightKnee  [sensor: "upper_leg_r"]
        └── rightAnkle  [sensor: "lower_leg_r"]
```

### REST_OFFSET (child position relative to parent, metres, Y-up)
```javascript
chest:[0,.28,0]  neck:[0,.15,0]  head:[0,.13,0]
leftShoulder:[-0.2,.1,0]   leftElbow:[0,-.28,0]   leftWrist:[0,-.26,0]
rightShoulder:[.2,.1,0]    rightElbow:[0,-.28,0]  rightWrist:[0,-.26,0]
leftHip:[-.1,0,0]   leftKnee:[0,-.45,0]   leftAnkle:[0,-.45,0]
rightHip:[.1,0,0]   rightKnee:[0,-.45,0]  rightAnkle:[0,-.45,0]
```

### Calibration (TODO — not yet implemented)
Sensors give raw absolute orientation. If limbs look misaligned in T-pose, apply a T-pose offset:
1. Have user stand in T-pose
2. Record each sensor's quaternion as Q_tpose
3. Apply: `q_live_corrected = q_live * inverse(q_tpose)` in skeleton_server.py before forwarding

---

## LiDAR point cloud build ([contentview.swift](contentview.swift))
- `smoothedSceneDepth` preferred, falls back to `sceneDepth`, then `rawFeaturePoints`
- 256×192 depth map, stride 4 → ~3000 candidates, ~1500–2000 kept after confidence + range (0.05–5.0 m) filtering
- Depth unproject uses intrinsics rescaled to depth-map pixel space, Y flipped, `z = -d` for ARKit -Z forward
- Color sampled from full-res YCbCr planes of `frame.capturedImage`, BT.601 → RGB
- Quaternion from `CMMotionManager.deviceMotion.attitude` (not ARKit camera rotation) — packed at frame offset 76
- ~25–30 KB per frame at 10 Hz → ~300 KB/s on local TCP

## Networking
- Mac broadcasts a hotspot; iPhone connects over Wi-Fi (bridge100, Mac at `192.168.2.1`)
- Swift `kWSHosts` tries `192.168.2.1` then `172.23.27.18`, round-robins on failure
- Swift auto-reconnects with 0.5 s backoff, drops frames when >3 sends in-flight
- viewer.html connects to bridge (:8765) for point cloud AND skeleton_server (:8767) for skeleton — two separate WS connections

---

## arcamera JS event
Each ARKT frame dispatched to `window` as a custom event for React integration:
```javascript
window.addEventListener('arcamera', e => {
  const { ts, position, quaternion, matrix } = e.detail;
  // position:   {x,y,z} world-space metres
  // quaternion: {x,y,z,w} CMMotionManager absolute orientation
  // matrix:     Float32Array[16] column-major 4×4 transform
  // ts:         number ARKit frame timestamp (seconds)
});
```

---

## Files
| File | Purpose |
|------|---------|
| `contentview.swift` | iOS ARKit app — LiDAR scan + send binary frames |
| `udp_ws_bridge.py` | Mac WS relay (:8765) |
| `skeleton_server.py` | Fuses phone + ESP sensor data, serves skeleton JSON (:8767) |
| `viewer.html` | Three.js viewer — Gaussian point cloud + skeleton overlay + recording |
| `reconstruct.py` | (stale/unused now) PyVista mesh reconstruction experiment |
| `visualize.py` | (stale) Old matplotlib visualizer for UDP/JSON format |

---

## Known non-issues
- SourceKit diagnostics on `contentview.swift` are false positives — no iOS SDK in local LSP. Xcode build is fine.
- `reconstruct.py` works but was abandoned in favor of the Gaussian-disk point shader which looks better and has zero latency.
- `visualize.py` is stale (old UDP/JSON format).

---

## Pending / next steps
- **T-pose calibration** in `skeleton_server.py` — expose a `/calibrate` endpoint or key that snapshots T-pose quaternions and applies offset correction going forward
- **Port viewer to React frontend** (`frontend/`) — binary decoder + Gaussian shader + skeleton overlay already documented above; the `arcamera` event makes integration clean
- **ESP sensor protocol verification** — confirm ESP firmware sends `{"id": "...", "q": [x,y,z,w]}` JSON over WS to `:8769`; adapt if different
- **Recording UI polish** — play/pause button, loop, timestamp overlay on the scrubber
