/**
 * Skeleton visual rendering — joint spheres, bone lines, body mesh toggling.
 */
import * as THREE from 'three';
import { SK_ORDER, SK_BONES, SK_SENSOR, QCOORD_GLOBAL } from './skeleton-data.js';
import { createBodyRenderer } from './body-mesh.js';
import { scene } from './scene-main.js';
import { avScene } from './scene-avatar.js';
import { state } from './state.js';

const jointSphereGeo = new THREE.SphereGeometry(0.025, 10, 10);
const BONE_MAT = new THREE.LineBasicMaterial({ color: 0x4a8ab8, linewidth: 2 });

let skelJoints = {};
let skelLines = {};
let mainBody, avBody;

export function initSkeletonVisuals() {
  // Joint spheres
  for (const name of SK_ORDER) {
    const mat = new THREE.MeshBasicMaterial({ color: 0xb0b8c4, transparent: true, opacity: 0.5 });
    const mesh = new THREE.Mesh(jointSphereGeo, mat);
    mesh.visible = false;
    scene.add(mesh);
    skelJoints[name] = mesh;
  }

  // Bone lines
  for (const [a, b] of SK_BONES) {
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(6), 3));
    const line = new THREE.Line(geo, BONE_MAT);
    line.visible = false;
    scene.add(line);
    skelLines[`${a}-${b}`] = line;
  }

  // Body renderers for main and avatar scenes
  mainBody = createBodyRenderer(scene);
  avBody   = createBodyRenderer(avScene);
}

function updateSkeletonJointsAndBones(jointPositions, activeSet) {
  for (const name of SK_ORDER) {
    const mesh = skelJoints[name];
    const p = jointPositions[name];
    if (!p) { mesh.visible = false; continue; }
    mesh.visible = true;
    mesh.position.copy(p);
    const active = activeSet.has(SK_SENSOR[name] || '');
    mesh.material.color.set(active ? 0x2E6897 : 0xb0b8c4);
    mesh.material.opacity = active ? 1.0 : 0.45;
    mesh.material.transparent = !active;
  }
  for (const [a, b] of SK_BONES) {
    const line = skelLines[`${a}-${b}`];
    const pa = jointPositions[a], pb = jointPositions[b];
    if (!pa || !pb) { line.visible = false; continue; }
    line.visible = true;
    const arr = line.geometry.attributes.position.array;
    arr[0] = pa.x; arr[1] = pa.y; arr[2] = pa.z;
    arr[3] = pb.x; arr[4] = pb.y; arr[5] = pb.z;
    line.geometry.attributes.position.needsUpdate = true;
    line.geometry.computeBoundingSphere();
  }
}

export function hideSkeleton() {
  for (const m of Object.values(skelJoints)) m.visible = false;
  for (const l of Object.values(skelLines)) l.visible = false;
}

export function updateVisuals(pos, activeSet, quats) {
  state.lastQuats = quats || {};
  if (state.bodyMode) {
    mainBody.update(pos, quats);
    hideSkeleton();
  } else {
    mainBody.hide();
    updateSkeletonJointsAndBones(pos, activeSet);
  }
}

export function hideMainBody() {
  mainBody.hide();
}

export function updateAvatar(pos, quats) {
  if (!pos['hip']) return;
  const hipPos = pos['hip'];
  const offset = new THREE.Vector3(-hipPos.x, 0, -hipPos.z);
  const centeredPos = {};
  for (const [name, p] of Object.entries(pos)) {
    centeredPos[name] = p.clone().add(offset);
  }
  avBody.update(centeredPos, quats);
}
