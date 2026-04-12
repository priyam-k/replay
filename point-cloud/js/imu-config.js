/**
 * IMU axis remapping UI in settings drawer.
 */
import { state } from './state.js';

const AXIS_OPTIONS = ['+X', '-X', '+Y', '-Y', '+Z', '-Z'];
const IMU_REMAP_TARGETS = [
  { id: 'IMU_2', label: 'Upper Arm' },
  { id: 'IMU_3', label: 'Forearm'   },
];
// Defaults must match backend/server.py axis_remaps (Roll/Pitch/Yaw order).
const REMAP_DEFAULTS = {
  IMU_2: ['+Y', '+Z', '-X'],   // upper arm: Roll=+Y, Pitch=+Z, Yaw=-X
  IMU_3: ['+Y', '-Z', '-X'],   // forearm:   Roll=+Y, Pitch=-Z, Yaw=-X
};
const currentRemaps = {
  IMU_2: [...REMAP_DEFAULTS.IMU_2],
  IMU_3: [...REMAP_DEFAULTS.IMU_3],
};

function sendRemap(imuId) {
  const axes = [0, 1, 2].map(i => {
    const sel = document.getElementById(`remap_${imuId}_${i}`);
    return sel ? sel.value : '+X';
  });
  currentRemaps[imuId] = axes;
  if (state.imuWs && state.imuWs.readyState === WebSocket.OPEN) {
    state.imuWs.send(`remap:${imuId}:${axes.join(',')}`);
  }
}

function resetRemap(imuId) {
  const defaults = REMAP_DEFAULTS[imuId] || ['+X', '+Y', '+Z'];
  defaults.forEach((v, i) => {
    const sel = document.getElementById(`remap_${imuId}_${i}`);
    if (sel) sel.value = v;
  });
  sendRemap(imuId);
}

export function buildIMUSettings() {
  const container = document.getElementById('sd-imu-sections');
  if (!container) return;
  container.innerHTML = '';
  for (const { id, label } of IMU_REMAP_TARGETS) {
    const wrap = document.createElement('div');
    wrap.style.marginBottom = '14px';
    wrap.innerHTML = `<div class="font-mono text-xs text-muted mb-2">${label} (${id})</div>`;
    const grid = document.createElement('div');
    grid.className = 'sd-imu-grid';
    ['X', 'Y', 'Z'].forEach((lbl, i) => {
      const lab = document.createElement('label');
      lab.textContent = lbl + ' \u2192';
      const sel = document.createElement('select');
      sel.id = `remap_${id}_${i}`;
      for (const opt of AXIS_OPTIONS) {
        const o = document.createElement('option');
        o.value = opt; o.textContent = opt;
        if (opt === currentRemaps[id][i]) o.selected = true;
        sel.appendChild(o);
      }
      sel.addEventListener('change', () => sendRemap(id));
      grid.appendChild(lab);
      grid.appendChild(sel);
    });
    wrap.appendChild(grid);
    const btn = document.createElement('button');
    btn.className = 'sd-btn';
    btn.textContent = `Reset to ${REMAP_DEFAULTS[id].join(' ')}`;
    btn.addEventListener('click', () => resetRemap(id));
    wrap.appendChild(btn);
    container.appendChild(wrap);
  }
}

export function applyRemapUpdate(remaps) {
  for (const [imuId, axes] of Object.entries(remaps)) {
    if (!currentRemaps[imuId]) continue;
    currentRemaps[imuId] = axes;
    for (let i = 0; i < 3; i++) {
      const sel = document.getElementById(`remap_${imuId}_${i}`);
      if (sel && axes[i]) sel.value = axes[i];
    }
  }
}
