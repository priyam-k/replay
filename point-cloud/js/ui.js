/**
 * UI update, toolbar wiring, keyboard shortcuts, resolution slider.
 */
import { state } from './state.js';
import { startRecording, stopRecording, enterLive, saveSession, showSkelFrame, getTlFrameIdx, syncCloudOffset, tlSetPlaying } from './recording.js';
import { connectPC, connectSkel, connectIMU, calibrateIMU } from './websocket.js';
import { tPoseChestCalibration, getRawViewerQuat } from './skeleton-fk.js';
import { hideSkeleton, hideMainBody } from './skeleton-visuals.js';
import { liveGeo } from './scene-main.js';
import { applySplatUniforms } from './splat-material.js';
import { liveCloud } from './scene-main.js';
import { dismissHero } from './hero.js';
import { clearLiveCloud } from './point-cloud-buffer.js';

export function updateUI() {
  // Sensor bar dots
  const setLive = (id, live) => {
    const el = document.getElementById(id);
    const dot = el?.querySelector('.sb-dot');
    if (dot) {
      dot.style.background = live ? '#3db87a' : '';
      dot.style.boxShadow = live ? '0 0 6px rgba(61,184,122,0.4)' : '';
    }
    if (el) el.style.color = live ? '#1f1a19' : '';
  };
  setLive('sb-pc', state.connected);
  setLive('sb-skel', state.skelConnected);
  setLive('sb-imu', state.imuConnected);

  // Hero sensor cards
  const setHeroLive = (id, live) => {
    const card = document.getElementById(id);
    if (!card) return;
    const dot = card.querySelector('.hs-dot');
    const status = card.querySelector('.hs-status');
    if (dot) {
      dot.style.background = live ? '#3db87a' : '';
      dot.style.boxShadow = live ? '0 0 8px rgba(61,184,122,0.5)' : '';
    }
    if (status) {
      status.textContent = live ? 'Connected' : 'Disconnected';
      status.style.color = live ? '#3db87a' : '';
    }
  };
  setHeroLive('hs-chest', state.connected || state.skelConnected);
  setHeroLive('hs-upper', state.imuConnected);
  setHeroLive('hs-forearm', state.imuConnected);

  // Mode indicator
  const sbMode = document.getElementById('sb-mode');
  if (sbMode) {
    if (state.mode === 'recording') { sbMode.textContent = 'REC'; sbMode.style.color = '#953632'; }
    else if (state.mode === 'frozen') { sbMode.textContent = 'FROZEN'; sbMode.style.color = '#2E6897'; }
    else { sbMode.textContent = 'LIVE'; sbMode.style.color = '#727880'; }
  }

  // Record button
  const btnRec = document.getElementById('btn-rec');
  if (btnRec) btnRec.classList.toggle('active', state.mode === 'recording');

  // Point count
  const tbPts = document.getElementById('tb-pts');
  if (tbPts) {
    const pts = state.mode === 'live'
      ? `${state.liveFilled.toLocaleString()} pts`
      : `${state.recCount.toLocaleString()} pts // ${state.recSkelFrames.length} frames`;
    tbPts.textContent = pts;
  }

  // Debug stats
  const debugStats = document.getElementById('debug-stats');
  if (debugStats) {
    const age = state.lastTs ? Math.round(performance.now() - state.lastTs) : -1;
    debugStats.textContent = [
      `pc: ${state.connected ? 'ok' : '--'}:8765  skel: ${state.skelConnected ? 'ok' : '--'}:8767`,
      `imu: ${state.imuConnected ? 'ok' : '--'}:8770`,
      `rx: ${state.rx}  skel_rx: ${state.skRx}  age: ${age >= 0 ? age + 'ms' : '--'}`,
      `view: ${state.bodyMode ? 'BODY' : 'SKEL'}  mode: ${state.mode}`,
      `errors: ${state.errors}`,
    ].join('\n');
  }
}

export function initToolbar() {
  document.getElementById('btn-home')?.addEventListener('click', () => {
    // Show hero page again, hide workspace
    const workspace = document.getElementById('workspace');
    const heroPage  = document.getElementById('hero-page');
    if (workspace) workspace.classList.remove('active');
    if (heroPage) {
      heroPage.style.display = '';
      heroPage.classList.remove('dismissing');
      document.body.style.overflow = '';
    }
    state.heroDismissed = false;
  });

  document.getElementById('btn-rec')?.addEventListener('click', () => {
    if (state.mode === 'live') startRecording();
    else if (state.mode === 'recording') stopRecording();
  });

  document.getElementById('btn-live')?.addEventListener('click', () => {
    enterLive(); hideSkeleton();
    if (!state.ws || state.ws.readyState > 1) connectPC();
    if (!state.skWs || state.skWs.readyState > 1) connectSkel();
  });

  document.getElementById('btn-save')?.addEventListener('click', saveSession);

  document.getElementById('btn-calib')?.addEventListener('click', () => {
    state.skelYOffset = null; syncCloudOffset(); calibrateIMU();
    // Capture chest T-pose anchor for chest-relative arm FK
    if (state.lastSkelFrame?.quats?.chest) {
      tPoseChestCalibration.chestQ = getRawViewerQuat('chest', state.lastSkelFrame.quats);
      console.log('[IMU] chest-relative T-pose anchor captured');
    } else {
      console.warn('[IMU] no live chest frame; chest-relative anchor unchanged');
    }
  });

  document.getElementById('btn-body')?.addEventListener('click', () => {
    state.bodyMode = !state.bodyMode;
    if (!state.bodyMode) hideMainBody();
    updateUI();
  });

  document.getElementById('btn-clear')?.addEventListener('click', () => {
    if (state.mode !== 'frozen') { clearLiveCloud(); updateUI(); }
  });

  document.getElementById('btn-settings')?.addEventListener('click', () => {
    document.getElementById('settings-drawer')?.classList.toggle('open');
  });
}

export function initKeyboardShortcuts() {
  window.addEventListener('keydown', (e) => {
    if (e.target.tagName === 'SELECT' || e.target.tagName === 'INPUT') return;
    switch (e.key.toUpperCase()) {
      case 'R':
        if (state.mode === 'live') startRecording();
        else if (state.mode === 'recording') stopRecording();
        break;
      case 'L':
        enterLive(); hideSkeleton();
        if (!state.ws || state.ws.readyState > 1) connectPC();
        if (!state.skWs || state.skWs.readyState > 1) connectSkel();
        break;
      case 'S': saveSession(); break;
      case 'C':
        if (state.mode !== 'frozen') { clearLiveCloud(); updateUI(); }
        break;
      case 'K':
        state.skelYOffset = null; syncCloudOffset(); calibrateIMU();
        if (state.lastSkelFrame?.quats?.chest) {
          tPoseChestCalibration.chestQ = getRawViewerQuat('chest', state.lastSkelFrame.quats);
          console.log('[IMU] chest-relative T-pose anchor captured');
        }
        break;
      case 'B':
        state.bodyMode = !state.bodyMode;
        if (!state.bodyMode) hideMainBody();
        updateUI();
        break;
      case ' ':
        e.preventDefault();
        document.getElementById('btn-play')?.click();
        break;
      case 'ARROWLEFT':
        if (state.mode === 'frozen') { tlSetPlaying(false); showSkelFrame(getTlFrameIdx() - 1); }
        break;
      case 'ARROWRIGHT':
        if (state.mode === 'frozen') { tlSetPlaying(false); showSkelFrame(getTlFrameIdx() + 1); }
        break;
    }
  });
}

export function initResolutionSlider() {
  const slider = document.getElementById('res-slider');
  const label  = document.getElementById('res-label');
  if (!slider) return;
  slider.addEventListener('input', () => {
    const pct = parseInt(slider.value);
    state.resPct = pct;
    if (label) label.textContent = `${pct}%`;
    applySplatUniforms(liveCloud.material, pct);
    if (state.frozenCloud) applySplatUniforms(state.frozenCloud.material, pct);
  });
}
