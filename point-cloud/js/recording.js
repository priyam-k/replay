/**
 * Recording, playback, save/load (.replay format), timeline.
 */
import * as THREE from 'three';
import { state, saveRecordingMeta, PHONE_HEIGHT_M } from './state.js';
import { scene, liveCloud, liveGeo } from './scene-main.js';
import { makeSplatMaterial, applySplatUniforms } from './splat-material.js';
import { computeFK, postProcessFK } from './skeleton-fk.js';
import { updateVisuals, updateAvatar, hideSkeleton } from './skeleton-visuals.js';

export const MAX_REC = 1_000_000;
export const recPos = new Float32Array(MAX_REC * 3);
export const recCol = new Float32Array(MAX_REC * 3);

// Expose to point-cloud-buffer.js via state
state._recPos = recPos;
state._recCol = recCol;
state._maxRec = MAX_REC;

// ── Calibration ─────────────────────────────────────────────────────────

export function calibrateSkelHeight(rootY) {
  state.skelYOffset = PHONE_HEIGHT_M - rootY;
  syncCloudOffset();
}

export function syncCloudOffset() {
  const y = state.skelYOffset ?? 0;
  liveCloud.position.y = y;
  if (state.frozenCloud) state.frozenCloud.position.y = y;
}

export function applyYOffset(root) {
  if (state.skelYOffset === null) calibrateSkelHeight(root[1]);
  return [root[0], root[1] + state.skelYOffset, root[2]];
}

// ── Mode transitions ────────────────────────────────────────────────────

export function enterLive() {
  tlSetPlaying(false);
  state.mode = 'live';
  liveCloud.visible = true;
  if (state.frozenCloud) state.frozenCloud.visible = false;
  const tl = document.getElementById('timeline');
  if (tl) tl.classList.remove('visible');
  state.onUpdate?.();
}

export function startRecording() {
  if (state.mode === 'frozen') return;
  state.recCount = 0;
  state.recSkelFrames = [];
  state.mode = 'recording';
  state.onUpdate?.();
}

export function stopRecording() {
  if (state.mode !== 'recording') return;
  state.mode = 'frozen';
  buildFrozenCloud();
  buildTimeline();
  const tl = document.getElementById('timeline');
  if (tl) tl.classList.add('visible');
  liveCloud.visible = false;

  // Save metadata for recent recordings list
  const dur = state.recSkelFrames.length > 1
    ? state.recSkelFrames[state.recSkelFrames.length - 1].ts - state.recSkelFrames[0].ts
    : 0;
  saveRecordingMeta({
    name: `Capture ${new Date().toLocaleTimeString()}`,
    date: new Date().toISOString(),
    points: state.recCount,
    frames: state.recSkelFrames.length,
    duration: dur,
  });

  state.onUpdate?.();
}

function buildFrozenCloud() {
  if (state.frozenCloud) { scene.remove(state.frozenCloud); state.frozenCloud.geometry.dispose(); }
  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.BufferAttribute(recPos.slice(0, state.recCount * 3), 3));
  geo.setAttribute('color', new THREE.BufferAttribute(recCol.slice(0, state.recCount * 3), 3));
  geo.setDrawRange(0, state.recCount);
  state.frozenCloud = new THREE.Points(geo, makeSplatMaterial());
  state.frozenCloud.position.y = state.skelYOffset ?? 0;
  scene.add(state.frozenCloud);
}

// ── Timeline ────────────────────────────────────────────────────────────

let tlFrameIdx = 0;
let tlPlaying = false;
let tlPlayRafId = null;
let tlPlayWallStart = 0;  // performance.now() when play began
let tlPlayRecStart = 0;   // recording timestamp at that moment

export function tlSetPlaying(on) {
  tlPlaying = on;
  const icon = document.getElementById('play-icon');
  if (icon) icon.textContent = tlPlaying ? 'pause' : 'play_arrow';
  if (tlPlaying) {
    const frames = state.recSkelFrames;
    tlPlayWallStart = performance.now();
    tlPlayRecStart  = frames[tlFrameIdx]?.ts ?? 0;
    if (tlPlayRafId === null) tlPlayRafId = requestAnimationFrame(tlTick);
  } else {
    if (tlPlayRafId !== null) { cancelAnimationFrame(tlPlayRafId); tlPlayRafId = null; }
  }
}

function tlTick() {
  tlPlayRafId = null;
  if (!tlPlaying || state.mode !== 'frozen') { tlSetPlaying(false); return; }
  const frames = state.recSkelFrames;
  const elapsedSec = (performance.now() - tlPlayWallStart) / 1000;
  const targetTs   = tlPlayRecStart + elapsedSec;

  // Find the last frame whose timestamp <= targetTs
  let idx = tlFrameIdx;
  while (idx + 1 < frames.length && frames[idx + 1].ts <= targetTs) idx++;

  if (idx >= frames.length - 1) {
    showSkelFrame(frames.length - 1);
    tlSetPlaying(false);
    return;
  }

  showSkelFrame(idx);
  tlPlayRafId = requestAnimationFrame(tlTick);
}

function buildTimeline() {
  const tlSlider = document.getElementById('tl-slider');
  const tlTotal  = document.getElementById('tl-total');
  const tl       = document.getElementById('timeline');
  if (!tlSlider || state.recSkelFrames.length === 0) {
    if (tl) tl.classList.remove('visible');
    return;
  }
  const dur = state.recSkelFrames[state.recSkelFrames.length - 1].ts - state.recSkelFrames[0].ts;
  tlSlider.max   = state.recSkelFrames.length - 1;
  tlSlider.value = state.recSkelFrames.length - 1;
  if (tlTotal) tlTotal.textContent = `${dur.toFixed(1)} s`;
  showSkelFrame(state.recSkelFrames.length - 1);
}

export function showSkelFrame(idx) {
  tlFrameIdx = Math.max(0, Math.min(idx, state.recSkelFrames.length - 1));
  const tlSlider = document.getElementById('tl-slider');
  const tlLabel  = document.getElementById('tl-label');
  if (tlSlider) tlSlider.value = tlFrameIdx;
  const frame = state.recSkelFrames[tlFrameIdx];
  if (!frame) { hideSkeleton(); return; }
  const elapsed = frame.ts - state.recSkelFrames[0].ts;
  if (tlLabel) tlLabel.textContent = `${elapsed.toFixed(2)} s`;
  const pos = computeFK(applyYOffset(frame.root), frame.quats);
  postProcessFK(pos, new Set(frame.active), frame.quats);
  updateVisuals(pos, new Set(frame.active), frame.quats);
  updateAvatar(pos, frame.quats);
}

export function getTlFrameIdx() { return tlFrameIdx; }

export function initTimeline() {
  const tlSlider = document.getElementById('tl-slider');
  if (tlSlider) {
    tlSlider.addEventListener('input', () => {
      tlSetPlaying(false);
      showSkelFrame(parseInt(tlSlider.value));
    });
  }
  document.getElementById('btn-play')?.addEventListener('click', () => {
    if (state.mode !== 'frozen') return;
    if (!tlPlaying && tlFrameIdx >= state.recSkelFrames.length - 1) {
      showSkelFrame(0);
    }
    tlSetPlaying(!tlPlaying);
  });
}

// ── Skeleton frame handling ─────────────────────────────────────────────

export function handleSkeletonFrame(data) {
  state.skRx++;
  if (state.mode === 'frozen') return;

  const pos = computeFK(applyYOffset(data.root), data.quats);
  postProcessFK(pos, new Set(data.active), data.quats);
  updateVisuals(pos, new Set(data.active), data.quats);
  updateAvatar(pos, data.quats);

  if (state.mode === 'recording') {
    state.recSkelFrames.push({
      ts:     data.ts || performance.now() / 1000,
      root:   data.root,
      quats:  data.quats,
      active: data.active,
    });
  }
  state.onUpdate?.();
}

// ── Save / Load ─────────────────────────────────────────────────────────

export function saveSession() {
  if (state.recCount === 0 && state.recSkelFrames.length === 0) {
    alert('Nothing recorded yet.');
    return;
  }
  const magic      = new TextEncoder().encode('REPLAY\0\0');
  const ptHeader   = new Uint32Array([state.recCount]);
  const posOut     = recPos.slice(0, state.recCount * 3);
  const colU8      = new Uint8Array(state.recCount * 3);
  for (let i = 0; i < state.recCount * 3; i++) colU8[i] = Math.round(recCol[i] * 255);
  const skelJson    = JSON.stringify(state.recSkelFrames);
  const skelEncoded = new TextEncoder().encode(skelJson);
  const skelHeader  = new Uint32Array([state.recSkelFrames.length, skelEncoded.byteLength]);
  const blob = new Blob([magic, ptHeader, posOut, colU8, skelHeader, skelEncoded]);
  const url  = URL.createObjectURL(blob);
  const a    = document.createElement('a');
  a.href = url;
  a.download = `replay_${new Date().toISOString().slice(0, 19).replace(/[:T]/g, '-')}.replay`;
  a.click();
  URL.revokeObjectURL(url);
}

export function loadSession(buf, dismissHeroFn) {
  const magic = new TextDecoder().decode(new Uint8Array(buf, 0, 6));
  if (magic !== 'REPLAY') { console.error('Not a .replay file'); return; }
  let off = 8;
  const ptCount = new Uint32Array(buf, off, 1)[0]; off += 4;
  const posIn = new Float32Array(buf, off, ptCount * 3); off += ptCount * 12;
  const colU8 = new Uint8Array(buf, off, ptCount * 3);   off += ptCount * 3;
  const colIn = new Float32Array(ptCount * 3);
  for (let i = 0; i < ptCount * 3; i++) colIn[i] = colU8[i] / 255;
  const dv = new DataView(buf);
  const skelFrameCount = dv.getUint32(off, true); off += 4;
  const skelJsonLen    = dv.getUint32(off, true); off += 4;
  const skelJson   = new TextDecoder().decode(new Uint8Array(buf, off, skelJsonLen));
  const skelFrames = JSON.parse(skelJson);
  recPos.set(posIn);
  recCol.set(colIn);
  state.recCount = ptCount;
  state.recSkelFrames = skelFrames;
  state.mode = 'recording';
  stopRecording();
  if (dismissHeroFn) dismissHeroFn();
}

export function initDragDrop(dismissHeroFn) {
  document.addEventListener('dragover', e => e.preventDefault());
  document.addEventListener('drop', e => {
    e.preventDefault();
    const file = e.dataTransfer.files[0];
    if (!file) return;
    const reader = new FileReader();
    reader.onload = ev => loadSession(ev.target.result, dismissHeroFn);
    reader.readAsArrayBuffer(file);
  });
}
