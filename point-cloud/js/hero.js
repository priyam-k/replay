/**
 * Hero landing page — real PLY point cloud with scroll-driven rotation,
 * recent recordings list, sensor status.
 */
import * as THREE from 'three';
import { state } from './state.js';
import { makeSplatMaterial, applySplatUniforms } from './splat-material.js';

let heroScene, heroCam, heroRenderer, heroPoints;
let heroAutoAngle = 0;
let heroScrollY = 0;
let heroActive = true;

const PLY_FILE = './Scaniverse%202026-04-12%20051447.ply';

// ── PLY parser (binary_little_endian, XYZ float + RGB uchar) ────────────
function parsePLY(buffer) {
  const bytes = new Uint8Array(buffer);
  const needle = 'end_header\n';
  let headerEnd = -1;
  for (let i = 0; i <= bytes.length - needle.length; i++) {
    let ok = true;
    for (let j = 0; j < needle.length; j++) {
      if (bytes[i + j] !== needle.charCodeAt(j)) { ok = false; break; }
    }
    if (ok) { headerEnd = i + needle.length; break; }
  }
  if (headerEnd < 0) throw new Error('PLY end_header not found');

  const header = new TextDecoder().decode(bytes.slice(0, headerEnd));
  const m = header.match(/element vertex\s+(\d+)/);
  if (!m) throw new Error('PLY vertex count not found');
  const count = parseInt(m[1]);

  // 3 floats (xyz) + 3 uchars (rgb) = 15 bytes per vertex
  const positions = new Float32Array(count * 3);
  const colors    = new Float32Array(count * 3);
  const dv = new DataView(buffer, headerEnd);

  for (let i = 0; i < count; i++) {
    const o = i * 15;
    positions[i*3]   = dv.getFloat32(o,      true);
    positions[i*3+1] = dv.getFloat32(o +  4, true);
    positions[i*3+2] = dv.getFloat32(o +  8, true);
    colors[i*3]      = dv.getUint8(o + 12) / 255;
    colors[i*3+1]    = dv.getUint8(o + 13) / 255;
    colors[i*3+2]    = dv.getUint8(o + 14) / 255;
  }
  return { positions, colors, count };
}

// Fix axis orientation: Scaniverse ARKit exports have Y-up, but often come
// out sideways in Three.js world space. Rotate -90° around X: newY=-z, newZ=y.
function fixAxes(positions, count) {
  for (let i = 0; i < count; i++) {
    const y = positions[i*3+1];
    const z = positions[i*3+2];
    positions[i*3+1] =  z;   // was -z, now upright
    positions[i*3+2] = -y;
  }
}

// Center + scale the full cloud to fit a ~3-unit radius sphere.
// Returns midY so the camera can look at the vertical center.
function normalizeCloud(positions, count) {
  let cx = 0, cy = 0, cz = 0;
  for (let i = 0; i < count; i++) {
    cx += positions[i*3]; cy += positions[i*3+1]; cz += positions[i*3+2];
  }
  cx /= count; cy /= count; cz /= count;
  for (let i = 0; i < count; i++) {
    positions[i*3]   -= cx;
    positions[i*3+1] -= cy;
    positions[i*3+2] -= cz;
  }
  let maxR = 0;
  for (let i = 0; i < count; i++) {
    const r = Math.hypot(positions[i*3], positions[i*3+1], positions[i*3+2]);
    if (r > maxR) maxR = r;
  }
  const scale = 3 / Math.max(maxR, 0.001);
  for (let i = 0; i < count * 3; i++) positions[i] *= scale;

  let minY = Infinity, maxY = -Infinity;
  for (let i = 0; i < count; i++) {
    const y = positions[i*3+1];
    if (y < minY) minY = y; if (y > maxY) maxY = y;
  }
  return (minY + maxY) / 2;
}

// ── Fallback procedural cloud (human silhouette) ─────────────────────────
function buildProceduralCloud() {
  const count = 8000;
  const positions = new Float32Array(count * 3);
  const colors    = new Float32Array(count * 3);
  const cRed  = new THREE.Color(0x953632);
  const cBlue = new THREE.Color(0x2E6897);
  const cGray = new THREE.Color(0x8a9098);

  for (let i = 0; i < count; i++) {
    const i3 = i * 3;
    const r = Math.random();
    let x, y, z;
    if (r < 0.35) {
      x = (Math.random() - 0.5) * 0.3; y = Math.random() * 0.6 + 0.4; z = (Math.random() - 0.5) * 0.2;
      cBlue.toArray(colors, i3);
    } else if (r < 0.45) {
      x = (Math.random() - 0.5) * 0.15; y = Math.random() * 0.2 + 1.05; z = (Math.random() - 0.5) * 0.15;
      cGray.toArray(colors, i3);
    } else if (r < 0.65) {
      const side = Math.random() < 0.5 ? -1 : 1;
      const t = Math.random();
      x = side * (0.15 + t * 0.5) + (Math.random() - 0.5) * 0.06;
      y = 0.85 - t * 0.3 + (Math.random() - 0.5) * 0.06;
      z = (Math.random() - 0.5) * 0.08;
      cRed.toArray(colors, i3);
    } else {
      const side = Math.random() < 0.5 ? -1 : 1;
      const t = Math.random();
      x = side * 0.1 + (Math.random() - 0.5) * 0.08;
      y = 0.4 - t * 0.4 + (Math.random() - 0.5) * 0.04;
      z = (Math.random() - 0.5) * 0.1;
      new THREE.Color().lerpColors(cBlue, cGray, t).toArray(colors, i3);
    }
    positions[i3]   = x + (Math.random() - 0.5) * 0.02;
    positions[i3+1] = y + (Math.random() - 0.5) * 0.02;
    positions[i3+2] = z + (Math.random() - 0.5) * 0.02;
  }
  return { positions, colors, count };
}

// ── Main init ────────────────────────────────────────────────────────────
export function initHeroCloud() {
  const wrap = document.getElementById('hero-cloud-wrap');
  if (!wrap) return;

  heroScene = new THREE.Scene();
  heroScene.background = new THREE.Color(0xf2efee);

  heroCam = new THREE.PerspectiveCamera(30, wrap.clientWidth / Math.max(wrap.clientHeight, 1), 0.01, 200);
  heroCam.position.set(0, 10, 10);
  heroCam.lookAt(0, 0, 0);

  heroRenderer = new THREE.WebGLRenderer({ antialias: true });
  heroRenderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  heroRenderer.setSize(wrap.clientWidth, wrap.clientHeight);
  wrap.insertBefore(heroRenderer.domElement, wrap.firstChild);

  // heroScene.add(new THREE.GridHelper(8, 40, 0xd4ccc9, 0xe8e2e0));
  heroScene.add(new THREE.AmbientLight(0xffffff, 0.8));

  window.addEventListener('scroll', () => { heroScrollY = window.scrollY; });
  document.addEventListener('themechange', (e) => {
    if (heroScene) heroScene.background = new THREE.Color(e.detail.dark ? 0x1a1714 : 0xf2efee);
    const canvas = document.querySelector('#hero-cloud-wrap canvas');
    if (canvas) canvas.style.borderColor = e.detail.dark ? '#3a3430' : '#d4c8c6';
  });

  function animate() {
    if (!heroActive) return;
    requestAnimationFrame(animate);
    heroAutoAngle += 0.0025;
    if (heroPoints) {
      heroPoints.rotation.y = heroAutoAngle + heroScrollY * 0.002;
    }
    heroRenderer.render(heroScene, heroCam);
  }
  animate();

  // Try to load the real PLY; fall back to procedural if it fails
  fetch(PLY_FILE)
    .then(r => {
      if (!r.ok) throw new Error(`HTTP ${r.status}`);
      return r.arrayBuffer();
    })
    .then(buf => {
      const { positions, colors, count } = parsePLY(buf);
      fixAxes(positions, count);
      const midY = normalizeCloud(positions, count);

      // 30° down: horizontal z=2.4, height above target=1.5 → atan(1.5/2.4)≈32°
      // LookAt slightly above midY to pull cropped-top content into frame
      heroCam.position.set(0.3, midY + 1.5, 1);
      heroCam.lookAt(-0.05, midY+0.5, -0.15);

      const geo = new THREE.BufferGeometry();
      geo.setAttribute('position', new THREE.BufferAttribute(positions, 3));
      geo.setAttribute('color',    new THREE.BufferAttribute(colors, 3));

      // Solid opaque discs — no transparency, no z-order artifacts from any angle.
      const mat = new THREE.ShaderMaterial({
        uniforms: {
          baseSize:  { value: 5 },
          maxPxSize: { value: 60 },
        },
        vertexShader: `
          attribute vec3 color;
          varying   vec3 vColor;
          uniform float baseSize;
          uniform float maxPxSize;
          void main() {
            vColor = color;
            vec4 mv = modelViewMatrix * vec4(position, 1.0);
            gl_PointSize = clamp(baseSize * (1.5 / -mv.z), 1.0, maxPxSize);
            gl_Position  = projectionMatrix * mv;
          }
        `,
        fragmentShader: `
          varying vec3 vColor;
          void main() {
            vec2 uv = gl_PointCoord - 0.5;
            if (dot(uv, uv) > 0.25) discard;
            gl_FragColor = vec4(vColor, 1.0);
          }
        `,
        transparent: false,
        depthWrite:  true,
        vertexColors: false,
      });

      heroPoints = new THREE.Points(geo, mat);
      heroScene.add(heroPoints);
    })
    .catch(err => {
      console.warn('PLY load failed, using procedural fallback:', err);
      const { positions, colors, count } = buildProceduralCloud();
      heroCam.position.set(0.6, 1.2, 3.5);
      heroCam.lookAt(0, 0.6, 0);

      const geo = new THREE.BufferGeometry();
      geo.setAttribute('position', new THREE.BufferAttribute(positions, 3));
      geo.setAttribute('color',    new THREE.BufferAttribute(colors, 3));

      const mat = makeSplatMaterial();
      applySplatUniforms(mat, 65);

      heroPoints = new THREE.Points(geo, mat);
      heroScene.add(heroPoints);
    });
}

export function resizeHero() {
  const wrap = document.getElementById('hero-cloud-wrap');
  if (!wrap || !heroCam) return;
  const w = wrap.clientWidth, h = wrap.clientHeight;
  if (w > 0 && h > 0) {
    heroCam.aspect = w / h;
    heroCam.updateProjectionMatrix();
    heroRenderer.setSize(w, h);
  }
}

export function dismissHero() {
  if (state.heroDismissed) return;
  state.heroDismissed = true;
  heroActive = false;
  const heroPage = document.getElementById('hero-page');
  const workspace = document.getElementById('workspace');
  if (heroPage) {
    heroPage.classList.add('dismissing');
    setTimeout(() => {
      heroPage.style.display = 'none';
      if (workspace) workspace.classList.add('active');
      document.body.style.overflow = 'hidden';
      window.dispatchEvent(new Event('resize'));
    }, 400);
  }
}

/** Build the recent recordings list in the hero page */
export function buildRecordingsList() {
  const container = document.getElementById('recordings-list');
  if (!container) return;
  container.innerHTML = '';

  if (state.recentRecordings.length === 0) {
    container.innerHTML = '<p class="font-mono text-xs text-muted italic p-5">No recordings yet. Hit R to start capturing.</p>';
    return;
  }

  for (const rec of state.recentRecordings) {
    const row = document.createElement('div');
    row.className = 'rec-row';
    const dur  = rec.duration != null ? rec.duration.toFixed(1) + 's' : '--';
    const pts  = rec.points  != null ? rec.points.toLocaleString() + ' pts' : '';
    const date = rec.date
      ? new Date(rec.date).toLocaleDateString(undefined, { month: 'short', day: 'numeric', hour: '2-digit', minute: '2-digit' })
      : '';
    row.innerHTML = `
      <div>
        <div class="font-headline text-sm font-semibold text-on-surface">${rec.name || 'Untitled'}</div>
        <div class="font-mono text-[10px] text-muted">${date}</div>
      </div>
      <div class="font-mono text-[10px] text-muted text-right">
        ${dur} &middot; ${pts}<br>${rec.frames || 0} frames
      </div>
    `;
    container.appendChild(row);
  }
}
