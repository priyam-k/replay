/**
 * App entry point — wires all modules together, starts render loop.
 */
import * as THREE from 'three';
import { state } from './state.js';
import { initHeroCloud, resizeHero, dismissHero, buildRecordingsList } from './hero.js';
import { initMainScene, resizeMain, setMainTheme, scene, camera, renderer, controls } from './scene-main.js';
import { initAvatarScene, resizeAvatar, setAvatarTheme, avScene, avCamera, avRenderer } from './scene-avatar.js';
import { initSkeletonVisuals } from './skeleton-visuals.js';
import { updateUI, initToolbar, initKeyboardShortcuts, initResolutionSlider } from './ui.js';
import { initTimeline, initDragDrop, loadSession } from './recording.js';
import { buildIMUSettings } from './imu-config.js';
import { connectPC, connectSkel, connectIMU } from './websocket.js';
import { initTheme, isDark } from './theme.js';

// ── Wire the global UI update callback ──────────────────────────────────
state.onUpdate = updateUI;

// ── Theme ────────────────────────────────────────────────────────────────
try { initTheme(); } catch(e) { console.warn('theme init failed', e); }
document.addEventListener('themechange', (e) => {
  const dark = e.detail.dark;
  try { setMainTheme(dark); setAvatarTheme(dark); } catch(e) { console.warn('theme change failed', e); }
});

// ── Cursor glow effect ──────────────────────────────────────────────────
const cursorGlow = document.getElementById('cursor-glow');
if (cursorGlow) {
  window.addEventListener('mousemove', e => {
    cursorGlow.style.left = e.clientX + 'px';
    cursorGlow.style.top = e.clientY + 'px';
  });
}

// ── Hero launch button ──────────────────────────────────────────────────
document.getElementById('hero-launch-btn')?.addEventListener('click', dismissHero);

// ── Hero file upload ────────────────────────────────────────────────────
document.getElementById('hero-file-input')?.addEventListener('change', (e) => {
  const file = e.target.files[0];
  if (!file) return;
  const reader = new FileReader();
  reader.onload = ev => loadSession(ev.target.result, dismissHero);
  reader.readAsArrayBuffer(file);
});

// ── Init all subsystems ─────────────────────────────────────────────────
const mainViewEl   = document.getElementById('main-view');
const avatarWrapEl = document.getElementById('avatar-canvas-wrap');

initHeroCloud();
buildRecordingsList();
initMainScene(mainViewEl);
initAvatarScene(avatarWrapEl);
initSkeletonVisuals();
initToolbar();
initKeyboardShortcuts();
initResolutionSlider();
initTimeline();
initDragDrop(dismissHero);
buildIMUSettings();
updateUI();

// ── Connect to servers ──────────────────────────────────────────────────
connectPC();
connectSkel();
connectIMU();

// ── Render loop ─────────────────────────────────────────────────────────
function animate() {
  requestAnimationFrame(animate);
  if (!state.heroDismissed) return;
  controls.update();
  renderer.render(scene, camera);
  avRenderer.render(avScene, avCamera);
}
animate();

// ── Resize ──────────────────────────────────────────────────────────────
function onResize() {
  resizeHero();
  if (state.heroDismissed) {
    resizeMain(mainViewEl);
    resizeAvatar(avatarWrapEl);
  }
}
window.addEventListener('resize', onResize);
