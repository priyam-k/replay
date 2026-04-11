import { useEffect, useRef, useState } from 'react';
import type { JointName, SkeletonFrame, Vec3 } from '../types';
import { REST_WORLD } from '../defaultPose';

const THIGH_LEN = 0.45;
const SHIN_LEN = 0.45;
const TORSO_LEN = 0.55;

const POSSIBLE_ERRORS = [
  'knees caving inward',
  'not hitting parallel',
  'excessive forward lean',
  'heels lifting',
];

/**
 * Squat config: 3 sensors → chest, left thigh, left shin.
 * Right leg is mirrored (bilateral symmetry assumed).
 * Upper body joints (neck, head, shoulders) are derived from chest orientation
 * so the whole skeleton moves together naturally.
 */
const MOCK_ACTIVE: JointName[] = [
  'hip',
  'chest',
  'neck',
  'head',
  'leftShoulder',
  'rightShoulder',
  'leftHip',
  'leftKnee',
  'leftAnkle',
  'rightHip',
  'rightKnee',
  'rightAnkle',
];

function squatFrame(t: number, repCount: number, errors: string[]): SkeletonFrame {
  // t ∈ [0,1); phase ∈ [0→1→0] — sine ramp from stand → bottom → stand
  const phase = (Math.sin(t * Math.PI * 2 - Math.PI / 2) + 1) / 2;
  const thighAngle = phase * 1.4; // radians from vertical
  const shinAngle = -phase * 0.6;
  const trunkAngle = phase * 0.5; // forward lean

  // Hip root descends as person squats
  const hipY = REST_WORLD.hip[1] - phase * 0.35;
  const hip: Vec3 = [0, hipY, 0];

  // Trunk direction unit vector (Y-up, Z-forward in sagittal plane)
  const trunkY = Math.cos(trunkAngle);
  const trunkZ = Math.sin(trunkAngle);

  // Chest — torso pitches forward during squat
  const chest: Vec3 = [
    hip[0],
    hip[1] + TORSO_LEN * trunkY,
    hip[2] + TORSO_LEN * trunkZ,
  ];

  // Upper body joints follow chest orientation so they move with the trunk
  const NECK_LEN = 0.15;
  const HEAD_LEN = 0.13;
  const neck: Vec3 = [chest[0], chest[1] + NECK_LEN * trunkY, chest[2] + NECK_LEN * trunkZ];
  const head: Vec3 = [neck[0], neck[1] + HEAD_LEN * trunkY, neck[2] + HEAD_LEN * trunkZ];

  // Shoulders: lateral offset in X, slight upward offset along trunk axis
  const SHOULDER_UP = 0.1;
  const SHOULDER_X = 0.2;
  const leftShoulder: Vec3  = [chest[0] - SHOULDER_X, chest[1] + SHOULDER_UP * trunkY, chest[2] + SHOULDER_UP * trunkZ];
  const rightShoulder: Vec3 = [chest[0] + SHOULDER_X, chest[1] + SHOULDER_UP * trunkY, chest[2] + SHOULDER_UP * trunkZ];

  // Left leg (sensor-driven side)
  const leftHip: Vec3 = [hip[0] - 0.1, hip[1], hip[2]];
  const leftKnee: Vec3 = [
    leftHip[0],
    leftHip[1] - THIGH_LEN * Math.cos(thighAngle),
    leftHip[2] + THIGH_LEN * Math.sin(thighAngle),
  ];
  const leftAnkle: Vec3 = [
    leftKnee[0],
    leftKnee[1] - SHIN_LEN * Math.cos(shinAngle),
    leftKnee[2] + SHIN_LEN * Math.sin(shinAngle),
  ];

  // Right leg — mirror of left (bilateral symmetry)
  const rightHip: Vec3 = [hip[0] + 0.1, hip[1], hip[2]];
  const rightKnee: Vec3 = [hip[0] + 0.1, leftKnee[1], leftKnee[2]];
  const rightAnkle: Vec3 = [hip[0] + 0.1, leftAnkle[1], leftAnkle[2]];

  const score = Math.max(40, 100 - errors.length * 15);

  return {
    joints: { hip, chest, neck, head, leftShoulder, rightShoulder, leftHip, leftKnee, leftAnkle, rightHip, rightKnee, rightAnkle },
    activeJoints: MOCK_ACTIVE,
    form: { score, errors, rep_count: repCount },
  };
}

export function useMockFeed(): SkeletonFrame | null {
  const [frame, setFrame] = useState<SkeletonFrame | null>(null);
  const startRef = useRef(performance.now());
  const repRef = useRef(0);
  const lastPhaseRef = useRef(0);
  const errorsRef = useRef<string[]>([]);

  useEffect(() => {
    let raf = 0;
    const CYCLE_MS = 3000;
    const tick = () => {
      const elapsed = performance.now() - startRef.current;
      const t = (elapsed % CYCLE_MS) / CYCLE_MS;

      if (t < lastPhaseRef.current) {
        repRef.current += 1;
        errorsRef.current =
          repRef.current % 2 === 0
            ? [POSSIBLE_ERRORS[repRef.current % POSSIBLE_ERRORS.length]]
            : [];
      }
      lastPhaseRef.current = t;

      setFrame(squatFrame(t, repRef.current, errorsRef.current));
      raf = requestAnimationFrame(tick);
    };
    raf = requestAnimationFrame(tick);
    return () => cancelAnimationFrame(raf);
  }, []);

  return frame;
}
