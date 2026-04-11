import argparse
import asyncio
import json
import socket
import threading
import time
from dataclasses import dataclass, field
from typing import Any

import websockets


@dataclass
class BridgeState:
    clients: set[Any] = field(default_factory=set)
    rx_packets: int = 0
    parse_errors: int = 0
    last_src: str = "-"
    last_points: int = 0
    last_rx_ts: float = 0.0


class ARKitUDPBridge:
    def __init__(self, state: BridgeState, loop: asyncio.AbstractEventLoop, bind: str, port: int):
        self.state = state
        self.loop = loop
        self.bind = bind
        self.port = port
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self.recv_loop, daemon=True)

    def start(self):
        self.thread.start()

    def recv_loop(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
        except OSError:
            pass
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)

        bind_attempts = [self.bind]
        if self.bind != "0.0.0.0":
            bind_attempts.append("0.0.0.0")

        bound = False
        for addr in bind_attempts:
            try:
                sock.bind((addr, self.port))
                self.bind = addr
                bound = True
                break
            except OSError as exc:
                print(f"UDP bind failed on {addr}:{self.port}: {exc}")

        if not bound:
            print(f"could not bind UDP socket on port {self.port}")
            return

        print(f"UDP listening on {self.bind}:{self.port}")
        while not self.stop_event.is_set():
            try:
                data, addr = sock.recvfrom(65535)
            except OSError:
                break

            self.state.rx_packets += 1
            self.state.last_src = f"{addr[0]}:{addr[1]}"
            self.state.last_rx_ts = time.time()

            try:
                pkt = json.loads(data.decode("utf-8"))
                pts = pkt.get("pointCloud", [])
                if not isinstance(pts, list):
                    raise ValueError("pointCloud is not a list")
                self.state.last_points = len(pts)

                payload = {
                    "ts": pkt.get("ts"),
                    "pointCloud": pts,
                    "cameraMatrix": pkt.get("cameraMatrix"),
                    "quatXYZW": pkt.get("quatXYZW"),
                    "src": self.state.last_src,
                    "rx": self.state.rx_packets,
                }
                message = json.dumps(payload, separators=(",", ":"))
                if self.state.clients:
                    asyncio.run_coroutine_threadsafe(self._broadcast(message), self.loop)
            except json.JSONDecodeError as exc:
                self.state.parse_errors += 1
                print(f"JSON decode err: {exc}")
            except Exception as exc:
                self.state.parse_errors += 1
                print(f"parse err: {exc}")

    async def _broadcast(self, message: str):
        dead = []
        for ws in list(self.state.clients):
            try:
                await ws.send(message)
            except Exception:
                dead.append(ws)
        for ws in dead:
            self.state.clients.discard(ws)


async def ws_handler(websocket, state: BridgeState):
    state.clients.add(websocket)
    print(f"ws client connected ({len(state.clients)} total)")
    try:
        async for _ in websocket:
            pass
    except Exception:
        pass
    finally:
        state.clients.discard(websocket)
        print(f"ws client disconnected ({len(state.clients)} total)")


async def stats_loop(state: BridgeState):
    while True:
        await asyncio.sleep(1.0)
        age_ms = (time.time() - state.last_rx_ts) * 1000 if state.last_rx_ts else float("inf")
        print(
            "rx="
            f"{state.rx_packets} "
            f"pts={state.last_points} "
            f"clients={len(state.clients)} "
            f"errors={state.parse_errors} "
            f"age_ms={age_ms:5.0f} "
            f"src={state.last_src}"
        )


async def main():
    parser = argparse.ArgumentParser(description="ARKit UDP to WebSocket bridge")
    parser.add_argument("--bind", default="192.168.2.1", help="UDP bind address")
    parser.add_argument("--port", type=int, default=9000, help="UDP bind port")
    parser.add_argument("--ws-host", default="127.0.0.1", help="WebSocket host")
    parser.add_argument("--ws-port", type=int, default=8765, help="WebSocket port")
    args = parser.parse_args()

    state = BridgeState()
    loop = asyncio.get_running_loop()

    server = await websockets.serve(
        lambda ws: ws_handler(ws, state),
        args.ws_host,
        args.ws_port,
        max_size=8 * 1024 * 1024,
    )

    bridge = ARKitUDPBridge(state, loop, args.bind, args.port)
    bridge.start()

    print(f"WebSocket serving at ws://{args.ws_host}:{args.ws_port}")

    try:
        await stats_loop(state)
    finally:
        bridge.stop_event.set()
        server.close()
        await server.wait_closed()


if __name__ == "__main__":
    asyncio.run(main())
