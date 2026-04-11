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

// Phosphor green CRT palette
const PHOSPHOR_GREEN = '#00ff41';
const PHOSPHOR_DIM = '#007a1f';
const BAD_RED = '#ff3b3b';
const FIGURE_COLOR = '#26a84e';

function orientBetween(mesh: THREE.Object3D, a: THREE.Vector3, b: THREE.Vector3) {
  const dir = new THREE.Vector3().subVectors(b, a);
  const len = dir.length();
  mesh.position.addVectors(a, b).multiplyScalar(0.5);
  mesh.scale.set(1, len, 1);
  mesh.quaternion.setFromUnitVectors(UP, dir.clone().normalize());
  return len;
}

function Segment({
  a, b, radius, color, active, emissive = 0.5,
}: {
  a: THREE.Vector3;
  b: THREE.Vector3;
  radius: number;
  color: string;
  active: boolean;
  emissive?: number;
}) {
  const ref = useRef<THREE.Mesh>(null);
  useFrame(() => {
    if (ref.current) orientBetween(ref.current, a, b);
  });
  return (
    <mesh ref={ref}>
      <cylinderGeometry args={[radius, radius, 1, 8]} />
      <meshStandardMaterial
        color={color}
        metalness={0.1}
        roughness={0.6}
        emissive={color}
        emissiveIntensity={active ? emissive : 0.05}
        opacity={active ? 1 : 0.25}
        transparent={!active}
      />
    </mesh>
  );
}

function Joint({
  p, radius, color, active,
}: {
  p: THREE.Vector3;
  radius: number;
  color: string;
  active: boolean;
}) {
  const ref = useRef<THREE.Mesh>(null);
  useFrame(() => {
    ref.current?.position.copy(p);
  });
  return (
    <mesh ref={ref}>
      <sphereGeometry args={[radius, 12, 12]} />
      <meshStandardMaterial
        color={color}
        emissive={color}
        emissiveIntensity={active ? 0.8 : 0.1}
        opacity={active ? 1 : 0.25}
        transparent={!active}
      />
    </mesh>
  );
}

function Head({ p, radius, active }: { p: THREE.Vector3; radius: number; active: boolean }) {
  const ref = useRef<THREE.Mesh>(null);
  useFrame(() => {
    ref.current?.position.copy(p);
  });
  return (
    <mesh ref={ref}>
      <sphereGeometry args={[radius, 16, 16]} />
      <meshStandardMaterial
        color={PHOSPHOR_DIM}
        emissive={PHOSPHOR_DIM}
        emissiveIntensity={0.3}
        opacity={active ? 1 : 0.35}
        transparent={!active}
      />
    </mesh>
  );
}

function Torso({
  hip, chest, active,
}: {
  hip: THREE.Vector3;
  chest: THREE.Vector3;
  active: boolean;
}) {
  const ref = useRef<THREE.Mesh>(null);
  useFrame(() => {
    if (!ref.current) return;
    const len = orientBetween(ref.current, hip, chest);
    ref.current.scale.set(1, len, 1);
  });
  return (
    <mesh ref={ref}>
      <boxGeometry args={[0.28, 1, 0.15]} />
      <meshStandardMaterial
        color={FIGURE_COLOR}
        emissive={FIGURE_COLOR}
        emissiveIntensity={0.3}
        opacity={active ? 1 : 0.35}
        transparent={!active}
      />
    </mesh>
  );
}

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

function isBoneActive(a: JointName, b: JointName, activeSet: Set<JointName>) {
  return activeSet.has(a) && activeSet.has(b);
}

function SkeletonRig({ frame, mode }: { frame: SkeletonFrame; mode: RenderMode }) {
  const { pos, activeSet } = useSmoothed(frame);

  const trunkBad = frame.form.errors.some((e) => e.toLowerCase().includes('lean'));
  const kneeBad = frame.form.errors.some(
    (e) => e.toLowerCase().includes('valgus') || e.toLowerCase().includes('caving'),
  );
  const depthBad = frame.form.errors.some((e) => e.toLowerCase().includes('parallel'));

  const boneColor = (a: JointName, b: JointName) => {
    if (mode === 'figure') return FIGURE_COLOR;
    if ((a === 'hip' && b === 'chest') || (a === 'chest' && b === 'neck')) {
      return trunkBad ? BAD_RED : PHOSPHOR_GREEN;
    }
    if (
      (a === 'leftHip' && b === 'leftKnee') ||
      (a === 'rightHip' && b === 'rightKnee')
    ) {
      return depthBad ? BAD_RED : PHOSPHOR_GREEN;
    }
    return PHOSPHOR_GREEN;
  };

  const jointColor = (name: JointName) => {
    if (mode === 'figure') return FIGURE_COLOR;
    if ((name === 'leftKnee' || name === 'rightKnee') && kneeBad) return BAD_RED;
    return PHOSPHOR_GREEN;
  };

  const limbRadius = mode === 'figure' ? 0.07 : 0.022;
  const jointRadius = mode === 'figure' ? 0.05 : 0.045;

  return (
    <>
      <Head
        p={pos.head}
        radius={mode === 'figure' ? 0.11 : 0.065}
        active={activeSet.has('head')}
      />

      {mode === 'figure' && (
        <Torso
          hip={pos.hip}
          chest={pos.chest}
          active={activeSet.has('hip') && activeSet.has('chest')}
        />
      )}

      {BONES.map(([a, b]) => {
        if (mode === 'figure' && a === 'hip' && b === 'chest') return null;
        if (mode === 'figure' && a === 'neck' && b === 'head') return null;
        return (
          <Segment
            key={`${a}-${b}`}
            a={pos[a]}
            b={pos[b]}
            radius={limbRadius}
            color={boneColor(a, b)}
            active={isBoneActive(a, b, activeSet)}
          />
        );
      })}

      {mode === 'skeleton' &&
        JOINT_ORDER.filter((n) => n !== 'head').map((name) => (
          <Joint
            key={name}
            p={pos[name]}
            radius={jointRadius}
            color={jointColor(name)}
            active={activeSet.has(name)}
          />
        ))}
    </>
  );
}

export function Skeleton3D({ frame, mode }: { frame: SkeletonFrame | null; mode: RenderMode }) {
  return (
    <Canvas camera={{ position: [2.6, 1.4, 2.6], fov: 45 }} shadows>
      {/* Very dark green-tinted background */}
      <color attach="background" args={['#020702']} />

      {/* Dim green fog */}
      <fog attach="fog" args={['#020702', 8, 20]} />

      {/* Low ambient — let emissive do the work for phosphor glow feel */}
      <ambientLight intensity={0.15} color="#002200" />
      <directionalLight position={[3, 5, 3]} intensity={0.6} color="#00ff41" />
      <directionalLight position={[-3, 2, -2]} intensity={0.2} color="#004400" />

      {/* Phosphor green grid */}
      <Grid
        args={[10, 10]}
        cellColor="#0a2a0a"
        sectionColor="#0d3a0d"
        fadeDistance={8}
        infiniteGrid
      />

      {frame && <SkeletonRig frame={frame} mode={mode} />}

      <OrbitControls target={[0, 0.9, 0]} enablePan={false} />
    </Canvas>
  );
}
