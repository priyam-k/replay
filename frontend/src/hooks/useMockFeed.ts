import { useEffect, useRef, useState } from 'react';
import type { PoseFrame, Vec3 } from '../types';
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

const MOCK_ACTIVE = ['hip', 'chest', 'leftHip', 'leftKnee', 'leftAnkle'] as const;



function squatFrame(t: number, repCount: number, errors: string[], frameId: number): PoseFrame {
  const phase = (Math.sin(t * Math.PI * 2 - Math.PI / 2) + 1) / 2;
  const thighAngle = phase * 1.4;
  const shinAngle  = -phase * 0.6;
  const trunkAngle = phase * 0.5;

  const hipY = REST_WORLD.hip[1] - phase * 0.35;
  const hip: Vec3 = [0, hipY, 0];
  const chest: Vec3 = [
    hip[0],
    hip[1] + TORSO_LEN * Math.cos(trunkAngle),
    hip[2] + TORSO_LEN * Math.sin(trunkAngle),
  ];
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

  return {
    frame_id: frameId,
    t_ms: performance.now() | 0,
    joints: { hip, chest, leftHip, leftKnee, leftAnkle },
    active_joints: [...MOCK_ACTIVE],
    root: leftAnkle,
    form: {
      score: Math.max(40, 100 - errors.length * 15),
      errors,
      rep_count: repCount,
      phase: phase > 0.8 ? 'bottom' : phase > 0.1 ? 'descending' : 'standing',
      metrics: {
        hip_flexion_deg:  Math.round((thighAngle * 180) / Math.PI),
        knee_flexion_deg: Math.round(((thighAngle - shinAngle) * 180) / Math.PI),
        trunk_lean_deg:   Math.round((trunkAngle * 180) / Math.PI),
      },
    },
  };
}

export function useMockFeed(enabled = true): PoseFrame | null {
  const [frame, setFrame] = useState<PoseFrame | null>(null);
  const startRef      = useRef(performance.now());
  const repRef        = useRef(0);
  const lastPhaseRef  = useRef(0);
  const errorsRef     = useRef<string[]>([]);
  const frameIdRef    = useRef(0);

  useEffect(() => {
    if (!enabled) return;   // don't run when WS feed is configured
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
      frameIdRef.current += 1;
      setFrame(squatFrame(t, repRef.current, errorsRef.current, frameIdRef.current));
      raf = requestAnimationFrame(tick);
    };
    raf = requestAnimationFrame(tick);
    return () => cancelAnimationFrame(raf);
  }, []);

  return frame;
}
