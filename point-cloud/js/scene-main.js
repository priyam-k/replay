/**
 * Main 3D scene: point cloud viewport with orbit controls.
 */
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { makeSplatMaterial } from './splat-material.js';

export let scene, camera, renderer, controls;
let mainGrid;
export let liveCloud, liveGeo, livePosAttr, liveColAttr;
export let camMarker;

export const MAX_LIVE = 600_000;
export const livePos = new Float32Array(MAX_LIVE * 3);
export const liveCol = new Float32Array(MAX_LIVE * 3);

export function initMainScene(container) {
  scene = new THREE.Scene();
  scene.background = new THREE.Color(0xf0f1f3);

  camera = new THREE.PerspectiveCamera(55, 1, 0.01, 200);
  camera.position.set(0, 1.5, 3);

  renderer = new THREE.WebGLRenderer({ antialias: true });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  container.appendChild(renderer.domElement);

  controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.dampingFactor = 0.06;

  mainGrid = new THREE.GridHelper(6, 60, 0xc8cdd4, 0xdfe1e5);
  scene.add(mainGrid);
  scene.add(new THREE.AmbientLight(0xffffff, 0.7));
  const dirLight = new THREE.DirectionalLight(0xffffff, 0.8);
  dirLight.position.set(2, 4, 3);
  scene.add(dirLight);

  // Live point cloud ring buffer
  livePosAttr = new THREE.BufferAttribute(livePos, 3);
  liveColAttr = new THREE.BufferAttribute(liveCol, 3);
  livePosAttr.setUsage(THREE.DynamicDrawUsage);
  liveColAttr.setUsage(THREE.DynamicDrawUsage);
  liveGeo = new THREE.BufferGeometry();
  liveGeo.setAttribute('position', livePosAttr);
  liveGeo.setAttribute('color', liveColAttr);
  liveGeo.setDrawRange(0, 0);
  liveCloud = new THREE.Points(liveGeo, makeSplatMaterial());
  scene.add(liveCloud);

  // Camera marker
  camMarker = new THREE.Mesh(
    new THREE.SphereGeometry(0.02, 12, 12),
    new THREE.MeshBasicMaterial({ color: 0x953632 })
  );
  scene.add(camMarker);
}

export function setMainTheme(dark) {
  scene.background = new THREE.Color(dark ? 0x181614 : 0xf0f1f3);
  if (mainGrid) {
    mainGrid.material.color.setHex(dark ? 0x302b28 : 0xc8cdd4);
    mainGrid.material.vertexColors = false;
    // GridHelper uses a LineSegments material; update both line color slots
    if (Array.isArray(mainGrid.material)) {
      mainGrid.material[0].color.setHex(dark ? 0x3a3430 : 0xc8cdd4);
      mainGrid.material[1].color.setHex(dark ? 0x272220 : 0xdfe1e5);
    }
  }
}

export function resizeMain(container) {
  const r = container.getBoundingClientRect();
  if (r.width > 0 && r.height > 0) {
    camera.aspect = r.width / r.height;
    camera.updateProjectionMatrix();
    renderer.setSize(r.width, r.height);
  }
}
