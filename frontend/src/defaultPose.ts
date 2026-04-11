import type { JointMap, JointName, Vec3 } from './types';

/** Parent of each joint in the kinematic tree. `hip` is the root. */
export const PARENT: Record<JointName, JointName | null> = {
  hip: null,
  chest: 'hip',
  neck: 'chest',
  head: 'neck',
  leftShoulder: 'chest',
  leftElbow: 'leftShoulder',
  leftWrist: 'leftElbow',
  rightShoulder: 'chest',
  rightElbow: 'rightShoulder',
  rightWrist: 'rightElbow',
  leftHip: 'hip',
  leftKnee: 'leftHip',
  leftAnkle: 'leftKnee',
  rightHip: 'hip',
  rightKnee: 'rightHip',
  rightAnkle: 'rightKnee',
};

/** Default rest pose: child position relative to parent (meters, Y-up, facing +Z). */
export const REST_OFFSET: Record<JointName, Vec3> = {
  hip: [0, 1.0, 0], // world anchor
  chest: [0, 0.28, 0],
  neck: [0, 0.15, 0],
  head: [0, 0.13, 0],
  leftShoulder: [-0.2, 0.1, 0],
  leftElbow: [0, -0.28, 0],
  leftWrist: [0, -0.26, 0],
  rightShoulder: [0.2, 0.1, 0],
  rightElbow: [0, -0.28, 0],
  rightWrist: [0, -0.26, 0],
  leftHip: [-0.1, 0, 0],
  leftKnee: [0, -0.45, 0],
  leftAnkle: [0, -0.45, 0],
  rightHip: [0.1, 0, 0],
  rightKnee: [0, -0.45, 0],
  rightAnkle: [0, -0.45, 0],
};

/** Bones to render, as parent → child pairs. */
export const BONES: [JointName, JointName][] = [
  ['hip', 'chest'],
  ['chest', 'neck'],
  ['neck', 'head'],
  ['chest', 'leftShoulder'],
  ['leftShoulder', 'leftElbow'],
  ['leftElbow', 'leftWrist'],
  ['chest', 'rightShoulder'],
  ['rightShoulder', 'rightElbow'],
  ['rightElbow', 'rightWrist'],
  ['hip', 'leftHip'],
  ['leftHip', 'leftKnee'],
  ['leftKnee', 'leftAnkle'],
  ['hip', 'rightHip'],
  ['rightHip', 'rightKnee'],
  ['rightKnee', 'rightAnkle'],
];

export const JOINT_ORDER: JointName[] = [
  'hip',
  'chest',
  'neck',
  'head',
  'leftShoulder',
  'leftElbow',
  'leftWrist',
  'rightShoulder',
  'rightElbow',
  'rightWrist',
  'leftHip',
  'leftKnee',
  'leftAnkle',
  'rightHip',
  'rightKnee',
  'rightAnkle',
];

/** Absolute world positions in the default rest pose, precomputed by chaining REST_OFFSET through PARENT. */
export const REST_WORLD: Record<JointName, Vec3> = (() => {
  const out: Partial<Record<JointName, Vec3>> = {};
  for (const name of JOINT_ORDER) {
    const parent = PARENT[name];
    if (parent === null) {
      out[name] = REST_OFFSET[name];
    } else {
      const p = out[parent]!;
      const o = REST_OFFSET[name];
      out[name] = [p[0] + o[0], p[1] + o[1], p[2] + o[2]];
    }
  }
  return out as Record<JointName, Vec3>;
})();

/**
 * Resolve every joint to a world position. Driven joints in `joints` win;
 * inactive joints stay at their default rest-pose world position — literally
 * locked in place, so the viewer can see what's tracked and what isn't.
 */
export function resolveSkeleton(joints: JointMap): Record<JointName, Vec3> {
  const out: Partial<Record<JointName, Vec3>> = {};
  for (const name of JOINT_ORDER) {
    out[name] = joints[name] ?? REST_WORLD[name];
  }
  return out as Record<JointName, Vec3>;
}
