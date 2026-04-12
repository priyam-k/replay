/**
 * ARKit binary frame parser and live ring buffer operations.
 */
import { state } from './state.js';
import {
  MAX_LIVE, livePos, liveCol,
  livePosAttr, liveColAttr, liveGeo, camMarker,
} from './scene-main.js';

const MAGIC  = 0x41524b54;
const HEADER = 96;
const PT_SZ  = 15;

export function handleBinaryFrame(buf) {
  if (buf.byteLength < HEADER) return;
  const view = new DataView(buf);
  if (view.getUint32(0, true) !== MAGIC) return;

  const mat   = new Float32Array(buf, 12, 16);
  const count = view.getUint32(92, true);
  if (buf.byteLength < HEADER + count * PT_SZ) return;

  // Recording buffers (imported lazily to avoid circular deps)
  const recPos = state._recPos;
  const recCol = state._recCol;

  for (let i = 0; i < count; i++) {
    const base = HEADER + i * PT_SZ;
    const x = view.getFloat32(base + 0, true);
    const y = view.getFloat32(base + 4, true);
    const z = view.getFloat32(base + 8, true);
    const r = view.getUint8(base + 12) / 255;
    const g = view.getUint8(base + 13) / 255;
    const b = view.getUint8(base + 14) / 255;

    const slot = (state.liveWrite % MAX_LIVE) * 3;
    livePos[slot] = x; livePos[slot + 1] = y; livePos[slot + 2] = z;
    liveCol[slot] = r; liveCol[slot + 1] = g; liveCol[slot + 2] = b;
    state.liveWrite++;

    if (state.mode === 'recording' && recPos && state.recCount < state._maxRec) {
      const rs = state.recCount * 3;
      recPos[rs] = x; recPos[rs + 1] = y; recPos[rs + 2] = z;
      recCol[rs] = r; recCol[rs + 1] = g; recCol[rs + 2] = b;
      state.recCount++;
    }
  }

  if (count > 0) {
    state.liveFilled = Math.min(state.liveFilled + count, MAX_LIVE);
    livePosAttr.needsUpdate = true;
    liveColAttr.needsUpdate = true;
    liveGeo.setDrawRange(0, state.liveFilled);
    liveGeo.computeBoundingSphere();
  }

  state.lastPts = count;
  state.rx++;
  state.lastTs = performance.now();
  camMarker.position.set(mat[12], mat[13] + (state.skelYOffset ?? 0), mat[14]);
  state.onUpdate?.();
}

export function clearLiveCloud() {
  state.liveWrite = 0;
  state.liveFilled = 0;
  liveGeo.setDrawRange(0, 0);
}
