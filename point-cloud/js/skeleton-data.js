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
  leftShoulder: 'upper_arm_l', leftElbow: 'forearm_l', leftWrist: null,
  rightShoulder: 'upper_arm_r', rightElbow: 'forearm_r', rightWrist: null,
  leftHip: null,  leftKnee: 'upper_leg_l', leftAnkle: 'lower_leg_l',
  rightHip: null, rightKnee: 'upper_leg_r', rightAnkle: 'lower_leg_r',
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
