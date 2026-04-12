/**
 * Light / dark theme toggle. Persists to localStorage.
 * Dispatches a 'themechange' event on document so Three.js scenes can update.
 */

const DARK_CLASS = 'dark';
const LS_KEY = 'replay-theme';

export function initTheme() {
  const saved = localStorage.getItem(LS_KEY);
  const prefersDark = window.matchMedia('(prefers-color-scheme: dark)').matches;
  if (saved === 'dark' || (!saved && prefersDark)) _applyDark(true, false);

  document.querySelectorAll('.btn-theme').forEach(btn => {
    btn.addEventListener('click', _toggle);
  });
}

function _toggle() {
  const isDark = document.documentElement.classList.toggle(DARK_CLASS);
  localStorage.setItem(LS_KEY, isDark ? 'dark' : 'light');
  _updateIcons(isDark);
  document.dispatchEvent(new CustomEvent('themechange', { detail: { dark: isDark } }));
}

function _applyDark(dark, emit = true) {
  document.documentElement.classList.toggle(DARK_CLASS, dark);
  _updateIcons(dark);
  if (emit) document.dispatchEvent(new CustomEvent('themechange', { detail: { dark } }));
}

function _updateIcons(dark) {
  document.querySelectorAll('.btn-theme .theme-icon').forEach(el => {
    el.textContent = dark ? 'light_mode' : 'dark_mode';
  });
}

export function isDark() {
  return document.documentElement.classList.contains(DARK_CLASS);
}
