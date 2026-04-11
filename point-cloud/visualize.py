# visualize.py
import socket, json, threading
import matplotlib.pyplot as plt
import numpy as np

BIND_ADDR = '172.23.31.255'   # try '172.23.31.255' if this doesn't receive
BIND_PORT = 9000

latest = {"pts": [], "q": [0,0,0,1], "pos": [0,0,0]}
lock = threading.Lock()

def recv_loop():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    s.bind((BIND_ADDR, BIND_PORT))
    print(f"Listening on {BIND_ADDR}:{BIND_PORT} ...")
    while True:
        d, addr = s.recvfrom(65535)
        try:
            pkt = json.loads(d)
            pts  = pkt.get("pointCloud", [])
            quat = pkt.get("quatXYZW", [0,0,0,1])
            # camera position is last column of cameraMatrix (cols 12,13,14)
            mat  = pkt.get("cameraMatrix", None)
            pos  = [mat[12], mat[13], mat[14]] if mat else [0,0,0]
            print(f"  {len(pts)} pts  pos=({pos[0]:.2f},{pos[1]:.2f},{pos[2]:.2f})  from {addr}")
            with lock:
                latest["pts"] = pts
                latest["q"]   = quat
                latest["pos"] = pos
        except Exception as e:
            print(f"  parse err: {e}  raw={d[:80]}")

threading.Thread(target=recv_loop, daemon=True).start()

fig = plt.figure(figsize=(9,7))
ax  = fig.add_subplot(111, projection='3d')
plt.ion()

while True:
    with lock:
        pts = list(latest["pts"])
        q   = list(latest["q"])
        pos = list(latest["pos"])
    ax.cla()
    if pts:
        arr = np.array(pts)
        ax.scatter(arr[:,0], arr[:,1], arr[:,2], s=2, c='cyan', alpha=0.6)
    # draw camera position as a red dot
    ax.scatter([pos[0]], [pos[1]], [pos[2]], s=40, c='red', zorder=5)
    ax.set_title(f"{len(pts)} pts  cam=({pos[0]:.2f},{pos[1]:.2f},{pos[2]:.2f})")
    ax.set_xlabel('X'); ax.set_ylabel('Y'); ax.set_zlabel('Z')
    plt.pause(0.1)
