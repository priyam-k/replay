import { useEffect, useRef, useState } from 'react';
import type { SkeletonFrame } from '../types';

const THIGH = 0.45;
const SHIN = 0.45;
const TORSO = 0.55;

const POSSIBLE_ERRORS = [
  'knees caving inward',
  'not hitting parallel',
  'excessive forward lean',
  'heels lifting',
];

function squatFrame(t: number, repCount: number, errors: string[]): SkeletonFrame {
  // t in [0, 1] cycles a squat: stand → bottom → stand
  const phase = (Math.sin(t * Math.PI * 2 - Math.PI / 2) + 1) / 2; // 0..1..0
  const thighAngle = phase * 1.4; // radians from vertical
  const shinAngle = -phase * 0.6;

  const hip: [number, number, number] = [0, 1.0 - phase * 0.35, 0];
  const knee: [number, number, number] = [
    hip[0] + THIGH * Math.sin(thighAngle),
    hip[1] - THIGH * Math.cos(thighAngle),
    0,
  ];
  const ankle: [number, number, number] = [
    knee[0] + SHIN * Math.sin(shinAngle),
    knee[1] - SHIN * Math.cos(shinAngle),
    0,
  ];
  const trunkAngle = phase * 0.5;
  const shoulder: [number, number, number] = [
    hip[0] - TORSO * Math.sin(trunkAngle),
    hip[1] + TORSO * Math.cos(trunkAngle),
    0,
  ];

  const depthOk = hip[1] < knee[1] + 0.05;
  const score = Math.max(40, 100 - errors.length * 15 - (depthOk ? 0 : 10));

  return {
    joints: { hip, knee, ankle, shoulder },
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

      // rep counter: bump each time t wraps past 0
      if (t < lastPhaseRef.current) {
        repRef.current += 1;
        // rotate in/out a fake error on each rep
        if (repRef.current % 2 === 0) {
          const err = POSSIBLE_ERRORS[repRef.current % POSSIBLE_ERRORS.length];
          errorsRef.current = [err];
        } else {
          errorsRef.current = [];
        }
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
