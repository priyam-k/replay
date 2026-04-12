"""
Standalone UDP debug listener for the ESP32/MPU6050 IMU nodes.

Runs a minimal UDP server (no WebSocket, no FK) that fuses accel/gyro
into quaternions with a Madgwick filter and prints one line per second
per IMU. Useful for validating a board before wiring it into the full
backend.

Usage:
    python bleak_gyro.py                # listen on 0.0.0.0:9870
    python bleak_gyro.py --port 9900    # custom UDP port
"""

import argparse
import asyncio
import struct
import time

import numpy as np
from ahrs.filters import Madgwick


ACCEL_SCALE = 2.0 / 32768.0
GYRO_SCALE = 250.0 / 32768.0

PACKET_FMT = "<BH6h"
PACKET_SIZE = struct.calcsize(PACKET_FMT)

IMU_ID_MAP = {1: "IMU_1", 2: "IMU_2", 3: "IMU_3"}

device_quats = {name: np.array([1.0, 0.0, 0.0, 0.0]) for name in IMU_ID_MAP.values()}
device_filters = {name: Madgwick(gain=0.1, frequency=20.0) for name in IMU_ID_MAP.values()}
last_print = {name: 0.0 for name in IMU_ID_MAP.values()}


class DebugProtocol(asyncio.DatagramProtocol):
    def connection_made(self, transport):
        sockname = transport.get_extra_info("sockname")
        print(f"Listening on {sockname[0]}:{sockname[1]}")

    def datagram_received(self, data, addr):
        if len(data) < PACKET_SIZE:
            return
        try:
            device_id, _seq, ax, ay, az, gx, gy, gz = struct.unpack(
                PACKET_FMT, data[:PACKET_SIZE]
            )
        except struct.error:
            return

        name = IMU_ID_MAP.get(device_id)
        if name is None:
            return

        accel = np.array([ax, ay, az], dtype=float) * ACCEL_SCALE
        gyro = np.radians(np.array([gx, gy, gz], dtype=float) * GYRO_SCALE)

        q = device_quats[name]
        device_quats[name] = device_filters[name].updateIMU(q, gyr=gyro, acc=accel)

        now = time.time()
        if now - last_print[name] >= 1.0:
            print(f"[{name}] {addr[0]}  quat={device_quats[name].round(2)}")
            last_print[name] = now


async def main(port: int):
    loop = asyncio.get_running_loop()
    await loop.create_datagram_endpoint(DebugProtocol, local_addr=("0.0.0.0", port))
    while True:
        await asyncio.sleep(3600)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=9870)
    args = parser.parse_args()
    try:
        asyncio.run(main(args.port))
    except KeyboardInterrupt:
        print("\nExit.")
