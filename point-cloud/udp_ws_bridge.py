"""
WebSocket relay for the ARKit point-cloud pipeline.

The iPhone connects as a WS client and pushes binary frames (see
contentview.swift for the layout). Any other clients connected to the same
endpoint — the viewer.html page, the React frontend, etc. — receive every
frame the phone sends. Runs on the Mac end of the USB-tether bridge.

This replaces the previous UDP→WS bridge. Pure TCP, no fragmentation.
"""

import argparse
import asyncio
import time

import websockets


clients: set = set()
state = {
    "rx": 0,
    "last_bytes": 0,
    "last_ts": 0.0,
    "last_src": "-",
}


async def handler(ws):
    clients.add(ws)
    try:
        peer = f"{ws.remote_address[0]}:{ws.remote_address[1]}"
    except Exception:
        peer = "?"
    print(f"client connected {peer} ({len(clients)} total)")
    try:
        async for msg in ws:
            state["rx"] += 1
            state["last_bytes"] = len(msg) if isinstance(msg, (bytes, bytearray)) else len(msg)
            state["last_ts"] = time.time()
            state["last_src"] = peer

            dead = []
            for c in clients:
                if c is ws:
                    continue
                try:
                    await c.send(msg)
                except Exception:
                    dead.append(c)
            for c in dead:
                clients.discard(c)
    except Exception as exc:
        print(f"handler err {peer}: {exc}")
    finally:
        clients.discard(ws)
        print(f"client disconnected {peer} ({len(clients)} total)")


async def stats_loop():
    while True:
        await asyncio.sleep(1.0)
        age = (time.time() - state["last_ts"]) * 1000 if state["last_ts"] else -1
        age_str = f"{age:5.0f}" if age >= 0 else "  inf"
        print(
            f"rx={state['rx']} "
            f"bytes={state['last_bytes']} "
            f"clients={len(clients)} "
            f"age_ms={age_str} "
            f"src={state['last_src']}"
        )


async def main():
    parser = argparse.ArgumentParser(description="WebSocket point-cloud relay")
    parser.add_argument("--host", default="0.0.0.0", help="bind host")
    parser.add_argument("--port", type=int, default=8765, help="bind port")
    args = parser.parse_args()

    async with websockets.serve(
        handler,
        args.host,
        args.port,
        max_size=16 * 1024 * 1024,
        ping_interval=20,
        ping_timeout=20,
    ):
        print(f"WS relay listening on {args.host}:{args.port}")
        await stats_loop()


if __name__ == "__main__":
    asyncio.run(main())
