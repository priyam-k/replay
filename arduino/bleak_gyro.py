import asyncio
import struct
import time
import numpy as np
from bleak import BleakScanner, BleakClient
from ahrs.filters import Madgwick

TARGET_NAMES = ["IMU_1", "IMU_2", "IMU_3"]
CHAR_UUID = "19B10001-E8F2-537E-4F6C-D104768A1214"
ACCEL_SCALE = 2.0 / 32768.0
GYRO_SCALE = 250.0 / 32768.0

# State
device_quats = {name: np.array([1.0, 0.0, 0.0, 0.0]) for name in TARGET_NAMES}
device_filters = {name: Madgwick(gain=0.1) for name in TARGET_NAMES}


def notification_handler(name):
    state = {'last_print': time.time()}

    def callback(sender, data):
        try:
            unpacked = struct.unpack('<H6h', data)
            accel = np.array(unpacked[1:4]) * ACCEL_SCALE
            gyro = np.radians(np.array(unpacked[4:7]) * GYRO_SCALE)

            q = device_quats[name]
            device_quats[name] = device_filters[name].updateIMU(q, gyr=gyro, acc=accel)

            now = time.time()
            if now - state['last_print'] >= 1.0:  # Print only once a second
                print(f"[{name}] Online | Quat: {device_quats[name].round(2)}")
                state['last_print'] = now
        except:
            pass

    return callback


async def manage_device(name):
    """Infinite loop that handles connection and automatic reconnection."""
    while True:
        print(f"[{name}] Searching...")
        device = await BleakScanner.find_device_by_name(name, timeout=5.0)

        if device:
            print(f"[{name}] Found! Connecting...")
            try:
                async with BleakClient(device, timeout=10.0) as client:
                    print(f"[{name}] Connected.")
                    await client.start_notify(CHAR_UUID, notification_handler(name))

                    # Monitor connection
                    while client.is_connected:
                        await asyncio.sleep(2.0)
            except Exception as e:
                print(f"[{name}] Error: {e}")
        else:
            print(f"[{name}] Not found in scan.")

        print(f"[{name}] Reconnecting in 2s...")
        await asyncio.sleep(2)


async def main():
    # Run managers for all 3 devices simultaneously
    await asyncio.gather(*(manage_device(name) for name in TARGET_NAMES))


if __name__ == "__main__":
    import platform

    if platform.system() == 'Darwin':
        asyncio.set_event_loop_policy(asyncio.DefaultEventLoopPolicy())
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\nExit.")