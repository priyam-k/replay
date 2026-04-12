/**
 * Forward kinematics, leg IK, and arm ragdoll post-processing.
 */
import * as THREE from 'three';
import {
  SK_PARENT, SK_OFFSET, SK_SENSOR, SK_ORDER,
  QCOORD_GLOBAL, BACKEND_SENSORS,
  SENSOR_TWIST_AXES, SK_REST_DIR, SK_BONE_LEN,
} from './skeleton-data.js';

// ── Leg IK ──────────────────────────────────────────────────────────────

function solveTwoBoneIK(rootPos, target, upper, lower, hintDir) {
  const toTarget = target.clone().sub(rootPos);
  const maxReach = upper + lower - 0.002;
  if (toTarget.length() > maxReach) toTarget.setLength(maxReach);
  const dist = Math.max(toTarget.length(), 0.001);
  const dir  = toTarget.clone().normalize();
  const cosA = Math.max(-1, Math.min(1,
    (upper * upper + dist * dist - lower * lower) / (2 * upper * dist)));
  const alpha = Math.acos(cosA);
  const dot  = dir.dot(hintDir);
  let perp   = hintDir.clone().sub(dir.clone().multiplyScalar(dot));
  if (perp.lengthSq() < 1e-6) {
    perp = new THREE.Vector3(0, 0, 1).cross(dir);
    if (perp.lengthSq() < 1e-6) perp = new THREE.Vector3(1, 0, 0).cross(dir);
  }
  perp.normalize();
  const mid = rootPos.clone()
    .add(dir.clone().multiplyScalar(upper * Math.cos(alpha)))
    .add(perp.clone().multiplyScalar(upper * Math.sin(alpha)));
  return { mid, end: rootPos.clone().add(toTarget) };
}

const LEG_HANG_BIAS = 0.82;

function applyLegIK(pos, kneeHint) {
  for (const side of ['left', 'right']) {
    const hipJ   = side + 'Hip';
    const kneeJ  = side + 'Knee';
    const ankleJ = side + 'Ankle';
    if (!pos[hipJ] || !pos[ankleJ]) continue;
    const hip       = pos[hipJ];
    const fkAnkle   = pos[ankleJ];
    const hangTarget = new THREE.Vector3(hip.x, 0, hip.z);
    const fkTarget   = new THREE.Vector3(fkAnkle.x, Math.max(0, fkAnkle.y), fkAnkle.z);
    const target = hangTarget.clone().lerp(fkTarget, 1 - LEG_HANG_BIAS);
    const { mid, end } = solveTwoBoneIK(hip, target, 0.50, 0.50, kneeHint);
    pos[kneeJ]  = mid;
    pos[ankleJ] = end;
  }
}

// ── Arm ragdoll ─────────────────────────────────────────────────────────

const ARM_GRAV = 20.0, ARM_DAMP = 5.0;
const GRAV_DIR = new THREE.Vector3(0, -1, 0);
let rdLastTime = null;

const ragdoll = {
  leftElbow:  { dir: new THREE.Vector3(0, -1, 0), angVel: new THREE.Vector3() },
  leftWrist:  { dir: new THREE.Vector3(0, -1, 0), angVel: new THREE.Vector3() },
  rightElbow: { dir: new THREE.Vector3(0, -1, 0), angVel: new THREE.Vector3() },
  rightWrist: { dir: new THREE.Vector3(0, -1, 0), angVel: new THREE.Vector3() },
};

const ARM_SEGS = [
  { joint: 'leftElbow',  parent: 'leftShoulder',  sensor: 'upper_arm_l', len: 0.32 },
  { joint: 'leftWrist',  parent: 'leftElbow',     sensor: 'forearm_l',   len: 0.30 },
  { joint: 'rightElbow', parent: 'rightShoulder', sensor: 'upper_arm_r', len: 0.32 },
  { joint: 'rightWrist', parent: 'rightElbow',    sensor: 'forearm_r',   len: 0.30 },
];

function applyArmRagdoll(pos, activeSet) {
  const now = performance.now() / 1000;
  const dt  = rdLastTime !== null ? Math.min(now - rdLastTime, 0.05) : 0.016;
  rdLastTime = now;
  for (const seg of ARM_SEGS) {
    const st = ragdoll[seg.joint];
    const parentPos = pos[seg.parent];
    if (activeSet.has(seg.sensor)) {
      if (parentPos && pos[seg.joint]) {
        const fkDir = pos[seg.joint].clone().sub(parentPos);
        if (fkDir.lengthSq() > 1e-6) st.dir.copy(fkDir.normalize());
        st.angVel.set(0, 0, 0);
      }
      continue;
    }
    if (!parentPos) continue;
    const torque = GRAV_DIR.clone().cross(st.dir).multiplyScalar(ARM_GRAV);
    st.angVel.addScaledVector(torque, dt);
    st.angVel.multiplyScalar(Math.exp(-ARM_DAMP * dt));
    const angle = st.angVel.length() * dt;
    if (angle > 1e-6) {
      const axis = st.angVel.clone().normalize();
      st.dir.applyQuaternion(new THREE.Quaternion().setFromAxisAngle(axis, angle)).normalize();
    }
    pos[seg.joint] = parentPos.clone().addScaledVector(st.dir, seg.len);
  }
}

// ── T-pose chest calibration anchor (mutable, set by ui.js on calibrate) ─
export const tPoseChestCalibration = { chestQ: null };

// ── FK helpers (ported from viewer.html HOPEFULLY FINAL commit) ──────────

export function getRawViewerQuat(sensorId, sensorQuats) {
  if (!sensorId) return null;
  const q = sensorQuats[sensorId];
  if (!q) return null;
  const raw = new THREE.Quaternion(q[0], q[1], q[2], q[3]);
  return BACKEND_SENSORS.has(sensorId) ? raw : QCOORD_GLOBAL.clone().multiply(raw);
}

function getCalibratedQuat(sensorId, sensorQuats, chestQ) {
  const raw = getRawViewerQuat(sensorId, sensorQuats);
  if (!raw) return null;
  if (sensorId === 'chest' && tPoseChestCalibration.chestQ && chestQ) {
    return tPoseChestCalibration.chestQ.clone().invert().multiply(chestQ.clone());
  }
  return raw;
}

function findNearestSensorAncestorJoint(jointName) {
  let ancestor = SK_PARENT[jointName];
  while (ancestor) {
    if (SK_SENSOR[ancestor]) return ancestor;
    ancestor = SK_PARENT[ancestor];
  }
  return null;
}

// Swing-twist decomposition: q = q_swing * q_twist
function decomposeSwingTwist(q, twistAxis) {
  const axis = twistAxis.clone().normalize();
  const vec = new THREE.Vector3(q.x, q.y, q.z);
  const projection = axis.multiplyScalar(vec.dot(axis));
  const twist = new THREE.Quaternion(projection.x, projection.y, projection.z, q.w);
  const normSq = twist.x**2 + twist.y**2 + twist.z**2 + twist.w**2;
  if (normSq < 1e-10) return { swing: q.clone(), twist: new THREE.Quaternion() };
  twist.normalize();
  return { swing: q.clone().multiply(twist.clone().invert()), twist };
}

// ── Public API ──────────────────────────────────────────────────────────

export function postProcessFK(pos, activeSet, sensorQuats) {
  let kneeHint = new THREE.Vector3(0, 0, -1);
  const rawChest = sensorQuats && sensorQuats['chest'];
  if (rawChest) {
    const cq = QCOORD_GLOBAL.clone().multiply(
      new THREE.Quaternion(rawChest[0], rawChest[1], rawChest[2], rawChest[3]));
    const fwd = new THREE.Vector3(0, 0, -1).applyQuaternion(cq);
    fwd.y = 0;
    if (fwd.lengthSq() > 1e-4) kneeHint = fwd.normalize();
  }
  applyLegIK(pos, kneeHint);
  applyArmRagdoll(pos, activeSet);
}

// ── Forward kinematics (ported from ESP-integration kinematics.py) ───────
// Algorithm:
//   1. q_calibrated = q_cal_inv * q_raw  (T-pose offset removal)
//   2. q_relative   = inv(nearest_sensor_ancestor_cal) * q_child_cal
//   3. dirRot       = parent_dirRot * swing(q_relative)  (twist stripped)
//   4. position     = parent_pos + dirRot.apply(rest_direction * bone_length)
export function computeFK(rootPos, sensorQuats) {
  const pos = {}, rot = {}, calRot = {}, dirRot = {};
  const IDENTITY = new THREE.Quaternion();

  // ── Root: hip derived from VIO chest position ──
  const chestQ = getRawViewerQuat('chest', sensorQuats) || IDENTITY.clone();
  const chestBoneVec = new THREE.Vector3(...SK_REST_DIR['chest']).multiplyScalar(SK_BONE_LEN['chest']);
  const chestOffset = chestBoneVec.clone().applyQuaternion(chestQ);
  pos['hip'] = new THREE.Vector3(...rootPos).sub(chestOffset);
  rot['hip'] = chestQ.clone();
  calRot['hip'] = chestQ.clone();
  dirRot['hip'] = chestQ.clone();

  for (const name of SK_ORDER) {
    if (name === 'hip') continue;
    const parentName = SK_PARENT[name];
    const parentDir  = dirRot[parentName];
    const sensorId   = SK_SENSOR[name];
    const thisQ      = getRawViewerQuat(sensorId, sensorQuats);
    const thisCalQ   = getCalibratedQuat(sensorId, sensorQuats, chestQ);

    rot[name]    = thisQ    ? thisQ.clone()    : rot[parentName].clone();
    calRot[name] = thisCalQ ? thisCalQ.clone() : calRot[parentName].clone();

    // ── Compute direction rotation (bone placement) ──
    if (!thisQ || !sensorId) {
      dirRot[name] = parentDir.clone();
    } else {
      const ancestorJoint  = findNearestSensorAncestorJoint(name);
      const ancestorSensor = ancestorJoint ? SK_SENSOR[ancestorJoint] : null;
      const isBackend          = BACKEND_SENSORS.has(sensorId);
      const ancestorIsBackend  = ancestorSensor && BACKEND_SENSORS.has(ancestorSensor);
      const ancestorFrameMismatch = isBackend && !ancestorIsBackend;

      if (ancestorFrameMismatch) {
        // Backend sensor with a differently-framed ancestor: use world quat directly.
        dirRot[name] = thisQ.clone();
      } else {
        const ancestorCal = ancestorJoint ? (calRot[ancestorJoint] || IDENTITY.clone()) : IDENTITY.clone();
        const qRelative   = ancestorCal.clone().invert().multiply(calRot[name].clone());
        const twistAxis   = SENSOR_TWIST_AXES[name];
        if (twistAxis) {
          const { swing } = decomposeSwingTwist(qRelative, twistAxis);
          dirRot[name] = parentDir.clone().multiply(swing);
        } else if (!ancestorJoint) {
          dirRot[name] = calRot[name].clone();
        } else {
          dirRot[name] = parentDir.clone().multiply(qRelative);
        }
      }
    }

    // ── Compute position ──
    const boneLen = SK_BONE_LEN[name];
    if (boneLen > 0) {
      const boneVec    = new THREE.Vector3(...SK_REST_DIR[name]).multiplyScalar(boneLen);
      const rotatedBone = boneVec.applyQuaternion(dirRot[name]);
      pos[name] = pos[parentName].clone().add(rotatedBone);
    } else {
      pos[name] = pos[parentName].clone();
    }
  }
  return pos;
}
