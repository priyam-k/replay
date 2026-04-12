/**
 * WebSocket connections — point cloud, skeleton, IMU.
 */
import { state } from './state.js';
import { handleBinaryFrame } from './point-cloud-buffer.js';
import { handleSkeletonFrame } from './recording.js';
import { applyRemapUpdate } from './imu-config.js';

export function connectPC() {
  const ws = new WebSocket('ws://127.0.0.1:8765');
  ws.binaryType = 'arraybuffer';
  state.ws = ws;
  ws.addEventListener('open', () => { state.connected = true; state.onUpdate?.(); });
  ws.addEventListener('close', () => {
    state.connected = false;
    state.onUpdate?.();
    if (state.mode !== 'frozen') setTimeout(connectPC, 800);
  });
  ws.addEventListener('message', (e) => {
    if (state.mode === 'frozen') return;
    try {
      if (e.data instanceof ArrayBuffer) handleBinaryFrame(e.data);
    } catch {
      state.errors++;
      state.onUpdate?.();
    }
  });
}

export function connectSkel() {
  const ws = new WebSocket('ws://127.0.0.1:8767');
  state.skWs = ws;
  ws.addEventListener('open', () => { state.skelConnected = true; state.onUpdate?.(); });
  ws.addEventListener('close', () => {
    state.skelConnected = false;
    state.onUpdate?.();
    if (state.mode !== 'frozen') setTimeout(connectSkel, 1000);
  });
  ws.addEventListener('message', (e) => {
    if (state.mode === 'frozen') return;
    try {
      const data = JSON.parse(e.data);
      state.lastSkelFrame = data;
      handleSkeletonFrame(data);
    } catch { state.errors++; state.onUpdate?.(); }
  });
}

export function connectIMU() {
  const ws = new WebSocket('ws://127.0.0.1:8770');
  state.imuWs = ws;
  ws.addEventListener('open', () => { state.imuConnected = true; state.onUpdate?.(); });
  ws.addEventListener('close', () => {
    state.imuConnected = false;
    state.onUpdate?.();
    setTimeout(connectIMU, 2000);
  });
  ws.addEventListener('error', () => {});
  ws.addEventListener('message', (e) => {
    try {
      const msg = JSON.parse(e.data);
      if (msg.type === 'axis_remaps') applyRemapUpdate(msg.remaps);
    } catch {}
  });
}

export function calibrateIMU() {
  if (state.imuWs && state.imuWs.readyState === WebSocket.OPEN) {
    state.imuWs.send('calibrate');
  }
}
