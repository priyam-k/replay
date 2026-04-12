/**
 * Shared mutable state — the dependency root.
 * No imports. Every other module reads/writes through this object.
 */

export const state = {
  // Connection
  connected: false,
  skelConnected: false,
  imuConnected: false,

  // WebSocket refs (set by websocket.js, read by imu-config.js)
  ws: null,
  skWs: null,
  imuWs: null,

  // Mode: "live" | "recording" | "frozen"
  mode: "live",

  // Display
  bodyMode: false,
  resPct: 30,

  // Telemetry
  rx: 0,
  skRx: 0,
  errors: 0,
  lastPts: 0,
  lastTs: 0,

  // Point cloud ring buffer counters
  liveWrite: 0,
  liveFilled: 0,

  // Recording
  recCount: 0,
  recSkelFrames: [],

  // Skeleton
  skelYOffset: null,
  lastQuats: {},
  lastSkelFrame: null,   // most recent live skeleton frame (for T-pose capture)

  // Hero
  heroDismissed: false,

  // Frozen cloud reference (set by recording.js, read by others)
  frozenCloud: null,

  // Callback: set by app.js to updateUI. Modules call state.onUpdate?.()
  onUpdate: null,

  // Recent recordings (persisted to localStorage)
  recentRecordings: [],
};

// Load recent recordings from localStorage
try {
  const saved = localStorage.getItem('replay_recordings');
  if (saved) state.recentRecordings = JSON.parse(saved);
} catch {}

export function saveRecordingMeta(meta) {
  state.recentRecordings.unshift(meta);
  if (state.recentRecordings.length > 20) state.recentRecordings.length = 20;
  try { localStorage.setItem('replay_recordings', JSON.stringify(state.recentRecordings)); } catch {}
}

export function deleteRecordingMeta(idx) {
  state.recentRecordings.splice(idx, 1);
  try { localStorage.setItem('replay_recordings', JSON.stringify(state.recentRecordings)); } catch {}
}

export const PHONE_HEIGHT_M = 1.35;
