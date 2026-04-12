/**
 * Body mesh factory — creates cylinder/sphere body for any Three.js scene.
 */
import * as THREE from 'three';
import { QCOORD_GLOBAL, BODY_SEGS } from './skeleton-data.js';

const YAXIS = new THREE.Vector3(0, 1, 0);

function placeCyl(mesh, pa, pb) {
  if (!pa || !pb) { mesh.visible = false; return; }
  const d = pb.clone().sub(pa), len = d.length();
  if (len < 0.005) { mesh.visible = false; return; }
  mesh.position.copy(pa).lerp(pb, 0.5);
  const dn = d.normalize();
  if (Math.abs(dn.dot(YAXIS)) > 0.9999) {
    mesh.quaternion.identity();
    if (dn.y < 0) mesh.rotateX(Math.PI);
  } else {
    mesh.quaternion.setFromUnitVectors(YAXIS, dn);
  }
  mesh.scale.y = len;
  mesh.visible = true;
}

export function createBodyRenderer(targetScene) {
  const bMat = new THREE.MeshLambertMaterial({ color: 0x2E6897, transparent: true, opacity: 0.88 });
  const hMat = new THREE.MeshLambertMaterial({ color: 0xddb97a });
  const fMat = new THREE.MeshLambertMaterial({ color: 0x953632, side: THREE.DoubleSide });

  const cyls = {};
  for (const [,, r, n] of BODY_SEGS) {
    const m = new THREE.Mesh(new THREE.CylinderGeometry(r, r, 1, 8, 1), bMat.clone());
    m.visible = false;
    targetScene.add(m);
    cyls[n] = m;
  }

  const headMesh = new THREE.Mesh(new THREE.SphereGeometry(0.12, 12, 9), hMat);
  headMesh.visible = false;
  targetScene.add(headMesh);

  const chestDisc = new THREE.Mesh(new THREE.CircleGeometry(0.075, 14), fMat);
  chestDisc.visible = false;
  targetScene.add(chestDisc);

  const eyeGeo = new THREE.SphereGeometry(0.022, 7, 6);
  const eyeMat = new THREE.MeshBasicMaterial({ color: 0x111111 });
  const eyes = [0, 1].map(() => {
    const m = new THREE.Mesh(eyeGeo, eyeMat);
    m.visible = false;
    targetScene.add(m);
    return m;
  });

  function update(pos, sensorQuats) {
    for (const [a, b,, n] of BODY_SEGS) placeCyl(cyls[n], pos[a], pos[b]);

    const nk = pos['neck'], hd = pos['head'];
    if (nk && hd) { headMesh.position.copy(nk).lerp(hd, 0.6); headMesh.visible = true; }
    else headMesh.visible = false;

    const raw = sensorQuats && sensorQuats['chest'];
    const cp  = pos['chest'];
    if (raw && cp) {
      const cq    = QCOORD_GLOBAL.clone().multiply(new THREE.Quaternion(raw[0], raw[1], raw[2], raw[3]));
      const fwd   = new THREE.Vector3(0, 0, -1).applyQuaternion(cq);
      const right = new THREE.Vector3(1, 0, 0).applyQuaternion(cq);
      const up    = new THREE.Vector3(0, 1, 0).applyQuaternion(cq);
      chestDisc.position.copy(cp).addScaledVector(fwd, 0.132);
      chestDisc.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), fwd);
      chestDisc.visible = true;
      if (headMesh.visible) {
        const hc = headMesh.position;
        eyes[0].position.copy(hc).addScaledVector(fwd, 0.105).addScaledVector(right, 0.042).addScaledVector(up, 0.018);
        eyes[1].position.copy(hc).addScaledVector(fwd, 0.105).addScaledVector(right, -0.042).addScaledVector(up, 0.018);
        for (const e of eyes) e.visible = true;
      }
    } else {
      chestDisc.visible = false;
      for (const e of eyes) e.visible = false;
    }
  }

  function hide() {
    for (const m of Object.values(cyls)) m.visible = false;
    headMesh.visible = false;
    chestDisc.visible = false;
    for (const e of eyes) e.visible = false;
  }

  return { update, hide };
}
