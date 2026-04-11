import { Canvas, useFrame } from '@react-three/fiber';
import { OrbitControls, Grid } from '@react-three/drei';
import { useMemo, useRef } from 'react';
import * as THREE from 'three';
import type { JointName, SkeletonFrame } from '../types';
import { BONES, JOINT_ORDER, resolveSkeleton } from '../defaultPose';

export type RenderMode = 'skeleton' | 'figure';

const ALPHA = 0.35;
type Smoothed = Record<JointName, THREE.Vector3>;
const UP = new THREE.Vector3(0, 1, 0);

// ── Colors ────────────────────────────────────────────────────────────────────
const SKEL_GOOD = '#22d39a';
const SKEL_BAD  = '#ff3b3b';
const FIG_BODY  = '#4a6a9a';   // athletic blue-gray
const FIG_SKIN  = '#c8a882';   // head / skin tone

// ── Figure mode per-bone [topRadius, bottomRadius] ────────────────────────────
// topRadius    → distal end  (toward child joint, +Y after rotation)
// bottomRadius → proximal end (toward parent joint, -Y after rotation)
// Limbs taper from wide at the body toward narrow at the extremity.
const FIG_BONE_R: Partial<Record<string, [number, number]>> = {
  'hip-chest':               [0.14,  0.11],  // torso: chest wider than hip
  'chest-neck':              [0.050, 0.060],
  'chest-leftShoulder':      [0.055, 0.068],
  'chest-rightShoulder':     [0.055, 0.068],
  'leftShoulder-leftElbow':  [0.042, 0.058], // upper arm
  'rightShoulder-rightElbow':[0.042, 0.058],
  'leftElbow-leftWrist':     [0.032, 0.042], // forearm
  'rightElbow-rightWrist':   [0.032, 0.042],
  'hip-leftHip':             [0.068, 0.068], // pelvis lateral
  'hip-rightHip':            [0.068, 0.068],
  'leftHip-leftKnee':        [0.068, 0.088], // thigh: wide at hip
  'rightHip-rightKnee':      [0.068, 0.088],
  'leftKnee-leftAnkle':      [0.052, 0.068], // shin: wide at knee
  'rightKnee-rightAnkle':    [0.052, 0.068],
};

// ── Figure mode joint-cap sphere radii ────────────────────────────────────────
// A sphere at every joint hides the seam between adjacent tapered segments.
const FIG_JOINT_R: Partial<Record<JointName, number>> = {
  hip:           0.080,
  chest:         0.100,
  neck:          0.050,
  leftShoulder:  0.065,
  rightShoulder: 0.065,
  leftElbow:     0.050,
  rightElbow:    0.050,
  leftWrist:     0.038,
  rightWrist:    0.038,
  leftHip:       0.080,
  rightHip:      0.080,
  leftKnee:      0.068,
  rightKnee:     0.068,
  leftAnkle:     0.052,
  rightAnkle:    0.052,
};

// ── Helpers ───────────────────────────────────────────────────────────────────
function orientBetween(mesh: THREE.Object3D, a: THREE.Vector3, b: THREE.Vector3) {
  const dir = new THREE.Vector3().subVectors(b, a);
  const len = dir.length();
  mesh.position.addVectors(a, b).multiplyScalar(0.5);
  mesh.scale.set(1, len, 1);
  mesh.quaternion.setFromUnitVectors(UP, dir.clone().normalize());
  return len;
}

// ── Primitives ────────────────────────────────────────────────────────────────

/** Tapered cylinder segment between two world-space points. */
function Segment({
  a, b, topR, bottomR, color, active, emissive = 0.3,
}: {
  a: THREE.Vector3; b: THREE.Vector3;
  topR: number; bottomR: number;
  color: string; active: boolean; emissive?: number;
}) {
  const ref = useRef<THREE.Mesh>(null);
  useFrame(() => { if (ref.current) orientBetween(ref.current, a, b); });
  return (
    <mesh ref={ref}>
      <cylinderGeometry args={[topR, bottomR, 1, 16]} />
      <meshStandardMaterial
        color={color} metalness={0.1} roughness={0.65}
        emissive={color} emissiveIntensity={active ? emissive : 0}
        opacity={active ? 1 : 0.35} transparent={!active}
      />
    </mesh>
  );
}

/** Sphere cap placed at a joint to smooth seams between adjacent segments. */
function JointCap({ p, radius, color, active }: {
  p: THREE.Vector3; radius: number; color: string; active: boolean;
}) {
  const ref = useRef<THREE.Mesh>(null);
  useFrame(() => { ref.current?.position.copy(p); });
  return (
    <mesh ref={ref}>
      <sphereGeometry args={[radius, 16, 12]} />
      <meshStandardMaterial
        color={color} metalness={0.1} roughness={0.65}
        emissive={color} emissiveIntensity={active ? 0.18 : 0}
        opacity={active ? 1 : 0.35} transparent={!active}
      />
    </mesh>
  );
}

/** Skeleton-mode joint indicator. */
function Joint({ p, radius, color, active }: {
  p: THREE.Vector3; radius: number; color: string; active: boolean;
}) {
  const ref = useRef<THREE.Mesh>(null);
  useFrame(() => { ref.current?.position.copy(p); });
  return (
    <mesh ref={ref}>
      <sphereGeometry args={[radius, 20, 20]} />
      <meshStandardMaterial
        color={color} emissive={color}
        emissiveIntensity={active ? 0.6 : 0}
        opacity={active ? 1 : 0.35} transparent={!active}
      />
    </mesh>
  );
}

/** Head — skin-toned in figure mode, pale in skeleton mode. */
function Head({ p, radius, active, skinTone }: {
  p: THREE.Vector3; radius: number; active: boolean; skinTone: boolean;
}) {
  const ref = useRef<THREE.Mesh>(null);
  useFrame(() => { ref.current?.position.copy(p); });
  const color = skinTone ? FIG_SKIN : '#c8ccd6';
  return (
    <mesh ref={ref}>
      <sphereGeometry args={[radius, 24, 24]} />
      <meshStandardMaterial
        color={color} metalness={skinTone ? 0 : 0.2} roughness={skinTone ? 0.8 : 0.5}
        opacity={active ? 1 : 0.4} transparent={!active}
      />
    </mesh>
  );
}

// ── Smoothing ─────────────────────────────────────────────────────────────────
function useSmoothed(frame: SkeletonFrame | null): { pos: Smoothed; activeSet: Set<JointName> } {
  const smooth = useMemo<Smoothed>(() => {
    const out = {} as Smoothed;
    for (const name of JOINT_ORDER) out[name] = new THREE.Vector3();
    return out;
  }, []);
  const activeSet = useMemo(() => new Set<JointName>(), []);

  useFrame(() => {
    if (!frame) return;
    const resolved = resolveSkeleton(frame.joints);
    activeSet.clear();
    for (const a of frame.activeJoints) activeSet.add(a);
    for (const name of JOINT_ORDER) {
      const [x, y, z] = resolved[name];
      smooth[name].lerp(new THREE.Vector3(x, y, z), ALPHA);
    }
  });

  return { pos: smooth, activeSet };
}

function isBoneActive(a: JointName, b: JointName, s: Set<JointName>) {
  return s.has(a) && s.has(b);
}

// ── Rig ───────────────────────────────────────────────────────────────────────
function SkeletonRig({ frame, mode }: { frame: SkeletonFrame; mode: RenderMode }) {
  const { pos, activeSet } = useSmoothed(frame);

  const trunkBad = frame.form.errors.some((e) => e.toLowerCase().includes('lean'));
  const kneeBad  = frame.form.errors.some(
    (e) => e.toLowerCase().includes('valgus') || e.toLowerCase().includes('caving'),
  );
  const depthBad = frame.form.errors.some((e) => e.toLowerCase().includes('parallel'));

  // ── Figure mode ──────────────────────────────────────────────────────────
  if (mode === 'figure') {
    return (
      <>
        <Head p={pos.head} radius={0.11} active={activeSet.has('head')} skinTone />

        {/* Tapered limb segments */}
        {BONES.map(([a, b]) => {
          if (a === 'neck' && b === 'head') return null; // head sphere covers the gap
          const key = `${a}-${b}`;
          const [topR, bottomR] = FIG_BONE_R[key] ?? [0.04, 0.04];
          return (
            <Segment
              key={key}
              a={pos[a]} b={pos[b]}
              topR={topR} bottomR={bottomR}
              color={FIG_BODY}
              active={isBoneActive(a, b, activeSet)}
              emissive={0.15}
            />
          );
        })}

        {/* Joint caps — smooth every seam */}
        {(Object.entries(FIG_JOINT_R) as [JointName, number][]).map(([name, r]) => (
          <JointCap
            key={name}
            p={pos[name]} radius={r}
            color={FIG_BODY}
            active={activeSet.has(name)}
          />
        ))}
      </>
    );
  }

  // ── Skeleton mode ────────────────────────────────────────────────────────
  const skelBoneColor = (a: JointName, b: JointName) => {
    if ((a === 'hip' && b === 'chest') || (a === 'chest' && b === 'neck'))
      return trunkBad ? SKEL_BAD : SKEL_GOOD;
    if ((a === 'leftHip' && b === 'leftKnee') || (a === 'rightHip' && b === 'rightKnee'))
      return depthBad ? SKEL_BAD : SKEL_GOOD;
    return SKEL_GOOD;
  };

  const skelJointColor = (name: JointName) => {
    if ((name === 'leftKnee' || name === 'rightKnee') && kneeBad) return SKEL_BAD;
    return SKEL_BAD;
  };

  return (
    <>
      <Head p={pos.head} radius={0.07} active={activeSet.has('head')} skinTone={false} />

      {BONES.map(([a, b]) => (
        <Segment
          key={`${a}-${b}`}
          a={pos[a]} b={pos[b]}
          topR={0.025} bottomR={0.025}
          color={skelBoneColor(a, b)}
          active={isBoneActive(a, b, activeSet)}
          emissive={0.3}
        />
      ))}

      {JOINT_ORDER.filter((n) => n !== 'head').map((name) => (
        <Joint
          key={name}
          p={pos[name]} radius={0.05}
          color={skelJointColor(name)}
          active={activeSet.has(name)}
        />
      ))}
    </>
  );
}

// ── Scene ─────────────────────────────────────────────────────────────────────
export function Skeleton3D({ frame, mode }: { frame: SkeletonFrame | null; mode: RenderMode }) {
  return (
    <Canvas camera={{ position: [2.6, 1.4, 2.6], fov: 45 }} shadows>
      <color attach="background" args={['#0a0b0f']} />
      <ambientLight intensity={0.45} />
      <directionalLight position={[4, 6, 3]} intensity={1.15} castShadow />
      <directionalLight position={[-3, 2, -2]} intensity={0.4} />
      <Grid
        args={[10, 10]}
        cellColor="#1f2330"
        sectionColor="#2a3040"
        fadeDistance={10}
        infiniteGrid
      />
      {frame && <SkeletonRig frame={frame} mode={mode} />}
      <OrbitControls target={[0, 0.9, 0]} enablePan={false} />
    </Canvas>
  );
}
