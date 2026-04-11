# visualize.py
import argparse
import json
import socket
import threading
import time

import matplotlib.pyplot as plt
import numpy as np


DEFAULT_BIND_ADDR = "0.0.0.0"
DEFAULT_PORT = 9000
DEFAULT_MAX_POINTS = 8000
DEFAULT_FPS = 12.0

latest = {
    "pts": np.empty((0, 3), dtype=np.float32),
    "colors": None,  # (N,3) float32 in [0,1], or None → use default cyan
    "q": [0.0, 0.0, 0.0, 1.0],
    "pos": [0.0, 0.0, 0.0],
    "src": "-",
    "rx_count": 0,
    "last_rx": 0.0,
}
lock = threading.Lock()


def safe_vec3(v, fallback=(0.0, 0.0, 0.0)):
    if not isinstance(v, (list, tuple)) or len(v) < 3:
        return [float(fallback[0]), float(fallback[1]), float(fallback[2])]
    return [float(v[0]), float(v[1]), float(v[2])]


def set_axes_equal(ax, pts, pos):
    if pts.size == 0:
        c = np.array(pos, dtype=np.float32)
        span = 1.0
        mins = c - span
        maxs = c + span
    else:
        mins = np.min(pts, axis=0)
        maxs = np.max(pts, axis=0)
        center = 0.5 * (mins + maxs)
        span = float(np.max(maxs - mins))
        if span < 0.5:
            span = 0.5
        half = 0.6 * span
        mins = center - half
        maxs = center + half

    ax.set_xlim(mins[0], maxs[0])
    ax.set_ylim(mins[1], maxs[1])
    ax.set_zlim(mins[2], maxs[2])


def make_socket(bind_addr, port):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
    except OSError:
        pass
    s.bind((bind_addr, port))
    return s


def recv_loop(bind_addr, port, max_points):
    sock = None
    bind_attempts = [bind_addr]
    if bind_addr != "0.0.0.0":
        bind_attempts.append("0.0.0.0")

    for addr in bind_attempts:
        try:
            sock = make_socket(addr, port)
            bind_addr = addr
            break
        except OSError as exc:
            print(f"bind failed on {addr}:{port}: {exc}")

    if sock is None:
        raise RuntimeError(f"could not bind UDP socket on port {port}")

    print(f"Listening on {bind_addr}:{port} ...")

    while True:
        data, addr = sock.recvfrom(65535)
        print(f"rx {len(data):5d} bytes from {addr[0]}:{addr[1]}", flush=True)
        try:
            pkt = json.loads(data.decode("utf-8"))
            pts_in = pkt.get("pointCloud", [])
            mat = pkt.get("cameraMatrix")
            quat = pkt.get("quatXYZW", [0.0, 0.0, 0.0, 1.0])
            scale = float(pkt.get("scale", 1.0))

            pts_raw = np.asarray(pts_in, dtype=np.float32) if pts_in else np.empty((0, 3))
            colors_out = None

            if pts_raw.ndim == 2 and pts_raw.shape[1] == 6:
                pts = pts_raw[:, :3] * scale
                colors_out = (pts_raw[:, 3:6] / 255.0).clip(0.0, 1.0).astype(np.float32)
            elif pts_raw.ndim == 2 and pts_raw.shape[1] == 3:
                pts = pts_raw * scale
            else:
                pts = np.empty((0, 3), dtype=np.float32)

            if len(pts) > max_points:
                idx = np.random.choice(len(pts), size=max_points, replace=False)
                pts = pts[idx]
                if colors_out is not None:
                    colors_out = colors_out[idx]

            if isinstance(mat, list) and len(mat) >= 15:
                pos = [float(mat[12]), float(mat[13]), float(mat[14])]
            else:
                pos = [0.0, 0.0, 0.0]

            with lock:
                latest["pts"] = pts
                latest["colors"] = colors_out
                latest["q"] = safe_vec3(list(quat) + [1.0], fallback=(0.0, 0.0, 0.0))[:3] + [
                    float(quat[3]) if isinstance(quat, (list, tuple)) and len(quat) > 3 else 1.0
                ]
                latest["pos"] = safe_vec3(pos)
                latest["src"] = f"{addr[0]}:{addr[1]}"
                latest["rx_count"] += 1
                latest["last_rx"] = time.time()
        except Exception as exc:
            print(f"parse err: {exc}  raw={data[:120]!r}")


def run_probe(bind_addr, port, seconds):
    sock = make_socket(bind_addr, port)
    sock.settimeout(0.5)
    print(f"Probe listening on {bind_addr}:{port} for {seconds:.1f}s ...", flush=True)

    total = 0
    parsed = 0
    start = time.time()
    while time.time() - start < seconds:
        try:
            data, addr = sock.recvfrom(65535)
        except socket.timeout:
            continue

        total += 1
        print(f"[probe] rx#{total} {len(data)} bytes from {addr[0]}:{addr[1]}", flush=True)
        try:
            pkt = json.loads(data.decode("utf-8"))
            parsed += 1
            keys = sorted(list(pkt.keys()))
            npts = len(pkt.get("pointCloud", [])) if isinstance(pkt, dict) else -1
            print(f"[probe] parsed#{parsed} keys={keys} pointCloud={npts}", flush=True)
        except Exception as exc:
            print(f"[probe] parse err: {exc}", flush=True)

    print(f"Probe done. packets={total} parsed={parsed}", flush=True)


def main():
    parser = argparse.ArgumentParser(description="Live ARKit UDP point-cloud viewer")
    parser.add_argument("--bind", default=DEFAULT_BIND_ADDR, help="bind address (default: 0.0.0.0)")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT, help="UDP port (default: 9000)")
    parser.add_argument(
        "--max-points",
        type=int,
        default=DEFAULT_MAX_POINTS,
        help="max points to draw each frame",
    )
    parser.add_argument("--fps", type=float, default=DEFAULT_FPS, help="viewer refresh rate")
    parser.add_argument(
        "--probe",
        action="store_true",
        help="only test UDP receive+JSON parse (no matplotlib)",
    )
    parser.add_argument(
        "--probe-seconds",
        type=float,
        default=8.0,
        help="duration for --probe mode",
    )
    args = parser.parse_args()

    if args.probe:
        run_probe(args.bind, args.port, args.probe_seconds)
        return

    t = threading.Thread(target=recv_loop, args=(args.bind, args.port, args.max_points), daemon=True)
    t.start()

    plt.ion()
    fig = plt.figure(figsize=(10, 7))
    ax = fig.add_subplot(111, projection="3d")

    sleep_dt = max(1.0 / max(args.fps, 1.0), 0.02)

    while True:
        with lock:
            pts = latest["pts"].copy()
            colors = latest["colors"]
            if colors is not None:
                colors = colors.copy()
            pos = list(latest["pos"])
            src = latest["src"]
            rx_count = latest["rx_count"]
            last_rx = latest["last_rx"]

        ax.cla()
        if pts.size > 0:
            if colors is not None and len(colors) == len(pts):
                ax.scatter(pts[:, 0], pts[:, 1], pts[:, 2], s=1.5, c=colors, alpha=0.85)
            else:
                ax.scatter(pts[:, 0], pts[:, 1], pts[:, 2], s=1.5, c="#66e5ff", alpha=0.75)

        ax.scatter([pos[0]], [pos[1]], [pos[2]], s=45, c="#ff3344", zorder=5)
        set_axes_equal(ax, pts, pos)
        age_ms = (time.time() - last_rx) * 1000.0 if last_rx else float("inf")

        ax.set_xlabel("X")
        ax.set_ylabel("Y")
        ax.set_zlabel("Z")
        ax.set_title(
            f"ARKit UDP Viewer | pts={len(pts)} rx={rx_count} age={age_ms:5.0f}ms src={src}"
        )

        plt.pause(0.001)
        time.sleep(sleep_dt)


if __name__ == "__main__":
    main()
