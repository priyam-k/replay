# Point Cloud Pipeline — Progress

## Goal
Stream a live, colored 3D point cloud from an iPhone (ARKit + LiDAR) to a desktop viewer for the Bitcamp hackathon. End goal: feed it into the React frontend so the demo shows a "semi-realistic" real-world view.

## Current architecture
```
iPhone 13 Pro (ARKit + LiDAR)
   │  URLSessionWebSocketTask, binary frames, 10 Hz
   ▼
Mac: udp_ws_bridge.py  (pure WS relay on 0.0.0.0:8765)
   │  broadcast to all other connected clients
   ▼
viewer.html (three.js, decodes binary frames)   ← and eventually the React frontend
```

**Note:** `udp_ws_bridge.py` is misnamed — it no longer touches UDP. It's a dumb WS relay.

## Transport + binary frame format
Switched from UDP+JSON → TCP WebSocket + binary, because bridge100 (USB tether) kept failing to fragment 45–58 KB UDP packets (`nw_protocol_ipv4_frame_output_finalizer Not enough bytes to fragment`). JSON's `Double`-promotion of Swift `Float` (~60 chars/coord) also blew up size.

Little-endian, 96-byte header + 15-byte points:
```
u32   magic = 0x41524b54 ("ARKT")
f64   timestamp
f32   cameraMatrix[16]  (col-major)
f32   quatXYZW[4]
u32   pointCount
pointCount × { f32 x, f32 y, f32 z, u8 r, u8 g, u8 b }   // 15 B each
```

Reference JS decoder lives in [viewer.html](viewer.html) (`handleBinaryFrame`) — lift this into the React side when porting.

## LiDAR cloud build ([contentview.swift](contentview.swift))
- `smoothedSceneDepth` preferred, falls back to `sceneDepth`, then to `rawFeaturePoints` on non-LiDAR devices (iPhone 16 base).
- 256×192 depth map, stride 4 → ~3000 candidates, ~1500–2000 kept after confidence + range (0.05–5.0 m) filtering.
- Depth unproject uses intrinsics rescaled to depth-map pixel space (`sx = dw / imgRes.width`), Y flipped (image Y down vs camera Y up), `z = -d` for ARKit -Z forward.
- Color sampled from full-res YCbCr planes of `frame.capturedImage`, BT.601 → RGB.
- ~25–30 KB per binary frame at 10 Hz → ~300 KB/s, comfortable on local TCP.

## Networking setup
- Mac broadcasts a hotspot; iPhone connects over Wi-Fi (bridge100 interface, Mac at `192.168.2.1`).
- Swift `kWSHosts` list tries `192.168.2.1` then `172.23.27.18` (Mac's LAN IP) and round-robins on reconnect failure — handles either transport.
- Swift side auto-reconnects with 0.5 s backoff, drops frames when >3 sends in flight.

## How to run
1. Mac: `python3 point-cloud/udp_ws_bridge.py`
2. Mac: `python3 point-cloud/reconstruct.py`  ← new: Poisson reconstruction service
3. Mac: open [viewer.html](viewer.html) in a browser (connects to reconstruct.py on :8766).
4. iPhone: build + run in Xcode (target iOS 26.0, tested on iPhone 13 Pro / iOS 26.4).

Stats line from the bridge: `rx=N bytes=N clients=N age_ms=N src=ip:port`.

Dependencies for reconstruct.py: `pip install open3d scipy websockets`

## Known non-issues
- SourceKit diagnostics on [contentview.swift](contentview.swift) (`Cannot find type 'UIViewRepresentable'`, etc.) are false positives — local LSP has no iOS SDK. Xcode build is fine.
- `visualize.py` (matplotlib) is **stale** — still expects the old JSON-over-UDP format. User doesn't care; will migrate to the real React frontend instead.

## Pending / next steps
- Port the binary decoder from [viewer.html](viewer.html) into the React frontend ([frontend/](../frontend/)).
- Consider packing RGB as a single u32 (16 B/pt, 4-byte aligned) if the React side wants to use `Float32Array` views directly for positions.
- Decide whether to persist/accumulate points across frames for a Scaniverse-like continuous scan (currently each frame replaces the cloud).
