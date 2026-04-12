/**
 * Skeleton topology constants — pure data, no side effects.
 */
import * as THREE from 'three';

export const QCOORD_GLOBAL = new THREE.Quaternion(-Math.SQRT1_2, 0, 0, Math.SQRT1_2);

export const BACKEND_SENSORS = new Set([
  'upper_arm_r', 'forearm_r', 'upper_arm_l', 'forearm_l',
  'upper_leg_r', 'lower_leg_r', 'upper_leg_l', 'lower_leg_l',
]);

export const SK_PARENT = {
  hip: null, chest: 'hip', neck: 'chest', head: 'neck',
  leftShoulder: 'chest',  leftElbow: 'leftShoulder',  leftWrist: 'leftElbow',
  rightShoulder: 'chest', rightElbow: 'rightShoulder', rightWrist: 'rightElbow',
  leftHip: 'hip',  leftKnee: 'leftHip',   leftAnkle: 'leftKnee',
  rightHip: 'hip', rightKnee: 'rightHip', rightAnkle: 'rightKnee',
};

export const SK_OFFSET = {
  hip:           [0,     0,     0],
  chest:         [0,  0.32,     0],
  neck:          [0,  0.17,     0],
  head:          [0,  0.15,     0],
  leftShoulder:  [-0.23, 0.12,  0],
  leftElbow:     [0,  -0.32,    0],
  leftWrist:     [0,  -0.30,    0],
  rightShoulder: [0.23,  0.12,  0],
  rightElbow:    [0,  -0.32,    0],
  rightWrist:    [0,  -0.30,    0],
  leftHip:       [-0.12, 0,     0],
  leftKnee:      [0,  -0.50,    0],
  leftAnkle:     [0,  -0.50,    0],
  rightHip:      [0.12,  0,     0],
  rightKnee:     [0,  -0.50,    0],
  rightAnkle:    [0,  -0.50,    0],
};

export const SK_SENSOR = {
  hip: null, neck: null, head: null,
  chest: 'chest',
  leftShoulder: null, leftElbow: 'upper_arm_l', leftWrist: 'forearm_l',
  rightShoulder: null, rightElbow: 'upper_arm_r', rightWrist: 'forearm_r',
  leftHip: null,  leftKnee: 'upper_leg_l', leftAnkle: 'lower_leg_l',
  rightHip: null, rightKnee: 'upper_leg_r', rightAnkle: 'lower_leg_r',
};

// Twist axes per joint for swing-twist decomposition (bone longitudinal axis).
// Arms: horizontal rest direction in T-pose. Legs: downward rest direction.
export const SENSOR_TWIST_AXES = {
  rightElbow: new THREE.Vector3(1, 0, 0),
  rightWrist:  new THREE.Vector3(1, 0, 0),
  leftElbow:  new THREE.Vector3(-1, 0, 0),
  leftWrist:   new THREE.Vector3(-1, 0, 0),
  leftKnee:   new THREE.Vector3(0, -1, 0),
  leftAnkle:  new THREE.Vector3(0, -1, 0),
  rightKnee:  new THREE.Vector3(0, -1, 0),
  rightAnkle: new THREE.Vector3(0, -1, 0),
};

// Rest-pose bone direction per joint (unit vector along bone in T-pose).
export const SK_REST_DIR = {
  hip:           [0,  0,  0],
  chest:         [0,  1,  0],
  neck:          [0,  1,  0],
  head:          [0,  1,  0],
  leftShoulder:  [-1, 0,  0],
  leftElbow:     [-1, 0,  0],
  leftWrist:     [-1, 0,  0],
  rightShoulder: [1,  0,  0],
  rightElbow:    [1,  0,  0],
  rightWrist:    [1,  0,  0],
  leftHip:       [-1, 0,  0],
  leftKnee:      [0, -1,  0],
  leftAnkle:     [0, -1,  0],
  rightHip:      [1,  0,  0],
  rightKnee:     [0, -1,  0],
  rightAnkle:    [0, -1,  0],
};

// Bone lengths (metres) — matches SK_OFFSET magnitudes.
export const SK_BONE_LEN = {
  hip:           0,
  chest:         0.32,
  neck:          0.17,
  head:          0.15,
  leftShoulder:  0.26,
  leftElbow:     0.32,
  leftWrist:     0.30,
  rightShoulder: 0.26,
  rightElbow:    0.32,
  rightWrist:    0.30,
  leftHip:       0.12,
  leftKnee:      0.50,
  leftAnkle:     0.50,
  rightHip:      0.12,
  rightKnee:     0.50,
  rightAnkle:    0.50,
};

export const SK_ORDER = [
  'hip', 'chest', 'neck', 'head',
  'leftShoulder', 'leftElbow', 'leftWrist',
  'rightShoulder', 'rightElbow', 'rightWrist',
  'leftHip', 'leftKnee', 'leftAnkle',
  'rightHip', 'rightKnee', 'rightAnkle',
];

export const SK_BONES = [
  ['hip','chest'], ['chest','neck'], ['neck','head'],
  ['chest','leftShoulder'], ['leftShoulder','leftElbow'], ['leftElbow','leftWrist'],
  ['chest','rightShoulder'], ['rightShoulder','rightElbow'], ['rightElbow','rightWrist'],
  ['hip','leftHip'], ['leftHip','leftKnee'], ['leftKnee','leftAnkle'],
  ['hip','rightHip'], ['rightHip','rightKnee'], ['rightKnee','rightAnkle'],
];

export const BODY_SEGS = [
  ['hip','chest', 0.130, 'torso'],
  ['leftShoulder','rightShoulder', 0.055, 'shoulders'],
  ['chest','neck', 0.058, 'neck'],
  ['leftShoulder','leftElbow', 0.058, 'uArmL'],
  ['leftElbow','leftWrist', 0.047, 'fArmL'],
  ['rightShoulder','rightElbow', 0.058, 'uArmR'],
  ['rightElbow','rightWrist', 0.047, 'fArmR'],
  ['leftHip','leftKnee', 0.078, 'thighL'],
  ['leftKnee','leftAnkle', 0.058, 'shinL'],
  ['rightHip','rightKnee', 0.078, 'thighR'],
  ['rightKnee','rightAnkle', 0.058, 'shinR'],
];
