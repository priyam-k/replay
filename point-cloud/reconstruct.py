"""
Point-cloud → mesh reconstruction service.

Sits between the WS bridge (:8765) and the viewer (:8766).

  bridge (:8765) ──ARKT frames──► reconstruct.py ──► viewer (:8766)
                                       │
                              surface reconstruction
                              every RECON_INTERVAL s
                                       │
                                  MESH frames ──────► viewer (:8766)

Viewers on :8766 receive:
  • Relayed ARKT frames (live point-cloud preview while mesh is computing)
  • MESH frames (reconstructed surface, sent after each rebuild)

Run:
    pip install pyvista scipy websockets
    python3 point-cloud/reconstruct.py
"""

import asyncio
import struct
import time
from concurrent.futures import ProcessPoolExecutor

import numpy as np
import pyvista as pv
import websockets
from scipy.spatial import KDTree

# ── Binary frame constants (must match contentview.swift / viewer.html) ─────
ARKT_MAGIC  = 0x41524b54
ARKT_HEADER = 96
POINT_BYTES = 15

MESH_MAGIC  = 0x4d455348
MESH_HEADER = 92   # magic(4)+uuid(16)+vCount(4)+fCount(4)+transform(64)

# ── Tuning knobs ─────────────────────────────────────────────────────────────
MAX_POINTS     = 200_000
RECON_INTERVAL = 3.0      # seconds between reconstruction runs
MIN_POINTS     = 3_000    # skip if fewer points accumulated
VOXEL_SIZE     = 0.03     # metres — downsample voxel (larger = smoother, faster)
SMOOTH_ITERS   = 30       # Taubin smoothing iterations (no shrinkage)

# ── Shared accumulation buffer ───────────────────────────────────────────────
_acc_pos  = np.zeros((MAX_POINTS, 3), dtype=np.float32)
_acc_col  = np.zeros((MAX_POINTS, 3), dtype=np.float32)
_write_pt = 0
_filled   = 0
_lock     = asyncio.Lock()

_viewers:   set   = set()
_last_mesh: bytes = b""
_proc_pool = ProcessPoolExecutor(max_workers=1)  # isolates native crashes

_POINT_DT = np.dtype([
    ("x", "<f4"), ("y", "<f4"), ("z", "<f4"),
    ("r", "u1"),  ("g", "u1"),  ("b", "u1"),
])


# ── Binary parsing ───────────────────────────────────────────────────────────

def parse_arkt(buf: bytes):
    """Return (pts, cols) float32 arrays or None if not a valid ARKT frame."""
    if len(buf) < ARKT_HEADER:
        return None
    if struct.unpack_from("<I", buf, 0)[0] != ARKT_MAGIC:
        return None
    count = struct.unpack_from("<I", buf, 92)[0]
    if count == 0 or len(buf) < ARKT_HEADER + count * POINT_BYTES:
        return None
    raw  = np.frombuffer(buf, dtype=_POINT_DT, count=count, offset=ARKT_HEADER)
    pts  = np.column_stack([raw["x"], raw["y"], raw["z"]]).astype(np.float32)
    cols = np.column_stack([raw["r"], raw["g"], raw["b"]]).astype(np.float32) / 255.0
    return pts, cols


def build_mesh_frame(verts, normals, tris_flat, colors) -> bytes:
    """
    Encode a MESH binary frame (same format as viewer.html handleMeshFrame).
      magic(4) + uuid(16) + vCount(4) + fCount(4) + transform(64) = 92 B header
      f32[vCount×3] positions
      f32[vCount×3] normals
      u32[fCount×3] indices
      u8[vCount×3]  colors
    """
    vn = len(verts)
    fn = len(tris_flat) // 3
    hdr  = struct.pack("<I", MESH_MAGIC)
    hdr += bytes(16)                              # zero UUID
    hdr += struct.pack("<II", vn, fn)
    hdr += np.eye(4, dtype=np.float32).tobytes()  # identity transform
    assert len(hdr) == MESH_HEADER
    col_u8 = (colors * 255).clip(0, 255).astype(np.uint8)
    return (hdr
            + verts.astype(np.float32).tobytes()
            + normals.astype(np.float32).tobytes()
            + tris_flat.astype(np.uint32).tobytes()
            + col_u8.tobytes())


# ── Voxel downsample (pure numpy, no external dep) ───────────────────────────

def _voxel_downsample(pts: np.ndarray, cols: np.ndarray, voxel: float):
    keys   = np.floor(pts / voxel).astype(np.int32)
    packed = (keys[:, 0].astype(np.int64) * 100003
            + keys[:, 1].astype(np.int64) * 1009
            + keys[:, 2].astype(np.int64))
    order  = np.argsort(packed)
    _, first = np.unique(packed[order], return_index=True)
    idx    = order[first]
    return pts[idx], cols[idx]


# ── CPU-bound reconstruction (runs in ProcessPoolExecutor) ───────────────────

def _reconstruct(pts: np.ndarray, cols: np.ndarray) -> bytes | None:
    """
    Runs in a separate process so a native crash can't bring down the server.

    Steps:
    1. Voxel downsample
    2. PyVista reconstruct_surface (VTK signed-distance isosurface)
    3. Triangulate + clean + keep largest component
    4. Taubin smoothing (no shrinkage unlike Laplacian)
    5. Recompute normals
    6. KD-tree color transfer from downsampled cloud → mesh vertices
    """
    try:
        pts_down, cols_down = _voxel_downsample(pts, cols, VOXEL_SIZE)
        n_down = len(pts_down)
        if n_down < 200:
            print(f"  too few points after downsample ({n_down}), skipping")
            return None

        cloud = pv.PolyData(pts_down.astype(np.float64))

        # reconstruct_surface: VTK's SurfaceReconstructionFilter.
        # sample_spacing controls implicit function resolution; None = auto.
        mesh = cloud.reconstruct_surface(sample_spacing=VOXEL_SIZE * 2)

        # Ensure all-triangle mesh, remove degenerate/duplicate geometry
        mesh = mesh.triangulate().clean()

        # Keep only the largest connected component (remove stray blobs)
        mesh = mesh.extract_largest()

        # Taubin smoothing — reduces bumpy look without volume loss
        if SMOOTH_ITERS > 0:
            mesh = mesh.smooth_taubin(n_iter=SMOOTH_ITERS, pass_band=0.1)

        # Recompute consistent normals after smoothing
        mesh = mesh.compute_normals(
            consistent_normals=True,
            auto_orient_normals=True,
            point_normals=True,
            cell_normals=False,
            split_vertices=False,
        )

        verts   = np.asarray(mesh.points, dtype=np.float32)
        normals = np.asarray(mesh.point_data["Normals"], dtype=np.float32)

        # PyVista face format: [3, i0, i1, i2,  3, i0, i1, i2, ...]
        # After triangulate(), every face is a triangle
        raw_faces = mesh.faces
        if len(raw_faces) == 0:
            print("  empty mesh")
            return None
        tris = raw_faces.reshape(-1, 4)[:, 1:].astype(np.uint32)  # (F, 3)
        tris_flat = tris.reshape(-1)

        # Color transfer: KD-tree nearest-neighbor from downsampled cloud
        tree    = KDTree(pts_down)
        _, idxs = tree.query(verts, workers=-1)
        colors  = cols_down[idxs].astype(np.float32)

        print(f"  mesh: {len(verts)} verts, {len(tris)} tris "
              f"(from {n_down} downsampled pts)")
        return build_mesh_frame(verts, normals, tris_flat, colors)

    except Exception as e:
        print(f"  reconstruction error: {e}")
        return None


# ── Async tasks ──────────────────────────────────────────────────────────────

async def _recon_loop():
    global _last_mesh
    while True:
        await asyncio.sleep(RECON_INTERVAL)

        async with _lock:
            n    = _filled
            pts  = _acc_pos[:n].copy()
            cols = _acc_col[:n].copy()

        if n < MIN_POINTS:
            print(f"recon: only {n} pts, waiting for {MIN_POINTS}")
            continue

        print(f"recon: starting surface reconstruction on {n} pts…")
        t0   = time.perf_counter()
        loop = asyncio.get_event_loop()
        try:
            mesh_bytes = await loop.run_in_executor(_proc_pool, _reconstruct, pts, cols)
        except Exception as e:
            # Worker process crashed — ProcessPoolExecutor auto-restarts for next call
            print(f"recon: worker crash ({e}) — will retry next interval")
            mesh_bytes = None
        dt = time.perf_counter() - t0

        if mesh_bytes is None:
            print(f"recon: failed ({dt:.2f}s)")
            continue

        print(f"recon: done in {dt:.2f}s — {len(mesh_bytes)//1024} KB → {len(_viewers)} viewer(s)")
        _last_mesh = mesh_bytes

        dead = []
        for c in list(_viewers):
            try:
                await c.send(mesh_bytes)
            except Exception:
                dead.append(c)
        for c in dead:
            _viewers.discard(c)


async def _source_loop():
    """Connect to the bridge and accumulate ARKT point frames."""
    global _write_pt, _filled
    while True:
        try:
            async with websockets.connect(
                    "ws://127.0.0.1:8765", max_size=16 * 1024 * 1024) as ws:
                print("connected to bridge on ws://127.0.0.1:8765")
                async for msg in ws:
                    if not isinstance(msg, bytes):
                        continue

                    # Relay raw ARKT frames to viewers (live point preview)
                    dead = []
                    for c in list(_viewers):
                        try:
                            await c.send(msg)
                        except Exception:
                            dead.append(c)
                    for c in dead:
                        _viewers.discard(c)

                    # Accumulate into ring buffer
                    result = parse_arkt(msg)
                    if result is None:
                        continue
                    pts, cols = result
                    n = len(pts)

                    async with _lock:
                        start = _write_pt % MAX_POINTS
                        end   = start + n
                        if end <= MAX_POINTS:
                            _acc_pos[start:end] = pts
                            _acc_col[start:end] = cols
                        else:
                            first = MAX_POINTS - start
                            _acc_pos[start:]     = pts[:first]
                            _acc_pos[:n - first] = pts[first:]
                            _acc_col[start:]     = cols[:first]
                            _acc_col[:n - first] = cols[first:]
                        _write_pt += n
                        _filled    = min(_filled + n, MAX_POINTS)

        except Exception as e:
            print(f"bridge connection lost: {e} — retry in 1s")
            await asyncio.sleep(1)


async def _viewer_handler(ws):
    _viewers.add(ws)
    try:
        peer = f"{ws.remote_address[0]}:{ws.remote_address[1]}"
    except Exception:
        peer = "?"
    print(f"viewer {peer} connected ({len(_viewers)} total)")

    if _last_mesh:
        try:
            await ws.send(_last_mesh)
        except Exception:
            pass

    try:
        async for _ in ws:
            pass
    except Exception:
        pass
    finally:
        _viewers.discard(ws)
        print(f"viewer {peer} disconnected ({len(_viewers)} total)")


async def main():
    async with websockets.serve(
            _viewer_handler, "0.0.0.0", 8766, max_size=32 * 1024 * 1024):
        print("reconstruct.py listening on ws://0.0.0.0:8766")
        print(f"  voxel={VOXEL_SIZE}m  smooth_iters={SMOOTH_ITERS}"
              f"  interval={RECON_INTERVAL}s  min_pts={MIN_POINTS}")
        await asyncio.gather(_source_loop(), _recon_loop())


if __name__ == "__main__":
    asyncio.run(main())
