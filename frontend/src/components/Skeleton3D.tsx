import { Canvas, useFrame } from '@react-three/fiber';
import { OrbitControls, Grid } from '@react-three/drei';
import { useMemo, useRef } from 'react';
import * as THREE from 'three';
import type { JointName, SkeletonFrame } from '../types';
import { BONES, JOINT_ORDER, resolveSkeleton } from '../defaultPose';

export type RenderMode = 'skeleton' | 'figure';

const ALPHA = 0.35; // EMA smoothing per frame

type Smoothed = Record<JointName, THREE.Vector3>;

const UP = new THREE.Vector3(0, 1, 0);

function orientBetween(mesh: THREE.Object3D, a: THREE.Vector3, b: THREE.Vector3) {
  const dir = new THREE.Vector3().subVectors(b, a);
  const len = dir.length();
  mesh.position.addVectors(a, b).multiplyScalar(0.5);
  mesh.scale.set(1, len, 1);
  mesh.quaternion.setFromUnitVectors(UP, dir.clone().normalize());
  return len;
}

function Segment({
  a,
  b,
  radius,
  color,
  active,
  emissive = 0.3,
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
      <cylinderGeometry args={[radius, radius, 1, 14]} />
      <meshStandardMaterial
        color={color}
        metalness={0.35}
        roughness={0.45}
        emissive={color}
        emissiveIntensity={active ? emissive : 0}
        opacity={active ? 1 : 0.35}
        transparent={!active}
      />
    </mesh>
  );
}

function Joint({
  p,
  radius,
  color,
  active,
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
      <sphereGeometry args={[radius, 20, 20]} />
      <meshStandardMaterial
        color={color}
        emissive={color}
        emissiveIntensity={active ? 0.6 : 0}
        opacity={active ? 1 : 0.35}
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
      <sphereGeometry args={[radius, 24, 24]} />
      <meshStandardMaterial
        color="#c8ccd6"
        metalness={0.2}
        roughness={0.5}
        opacity={active ? 1 : 0.4}
        transparent={!active}
      />
    </mesh>
  );
}

function Torso({
  hip,
  chest,
  active,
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
      {/* box scaled on Y between hip and chest; width/depth give slab volume */}
      <boxGeometry args={[0.32, 1, 0.18]} />
      <meshStandardMaterial
        color="#b0b6c2"
        metalness={0.2}
        roughness={0.55}
        opacity={active ? 1 : 0.4}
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

function SkeletonRig({
  frame,
  mode,
}: {
  frame: SkeletonFrame;
  mode: RenderMode;
}) {
  const { pos, activeSet } = useSmoothed(frame);

  const trunkBad = frame.form.errors.some((e) => e.toLowerCase().includes('lean'));
  const kneeBad = frame.form.errors.some(
    (e) => e.toLowerCase().includes('valgus') || e.toLowerCase().includes('caving'),
  );
  const depthBad = frame.form.errors.some((e) => e.toLowerCase().includes('parallel'));

  const good = '#22d39a';
  const bad = '#ff3b3b';
  const figureColor = '#9aa0ae';

  const boneColor = (a: JointName, b: JointName) => {
    if (mode === 'figure') return figureColor;
    if ((a === 'hip' && b === 'chest') || (a === 'chest' && b === 'neck')) {
      return trunkBad ? bad : good;
    }
    if (
      (a === 'leftHip' && b === 'leftKnee') ||
      (a === 'rightHip' && b === 'rightKnee')
    ) {
      return depthBad ? bad : good;
    }
    return good;
  };

  const jointColor = (name: JointName) => {
    if (mode === 'figure') return figureColor;
    if ((name === 'leftKnee' || name === 'rightKnee') && kneeBad) return bad;
    return '#ff3b3b';
  };

  // Segment radii per bone, thicker in figure mode
  const limbRadius = mode === 'figure' ? 0.075 : 0.025;
  const jointRadius = mode === 'figure' ? 0.055 : 0.05;

  return (
    <>
      {/* Head — sphere in both modes, bigger in figure */}
      <Head
        p={pos.head}
        radius={mode === 'figure' ? 0.12 : 0.07}
        active={activeSet.has('head')}
      />

      {/* Torso slab in figure mode; in skeleton mode the hip→chest cylinder is drawn by the BONES loop */}
      {mode === 'figure' && (
        <Torso hip={pos.hip} chest={pos.chest} active={activeSet.has('hip') && activeSet.has('chest')} />
      )}

      {BONES.map(([a, b]) => {
        // Skip the hip→chest bone in figure mode — the Torso slab replaces it
        if (mode === 'figure' && a === 'hip' && b === 'chest') return null;
        // Skip neck→head in figure mode — head sphere swallows it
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

      {/* Joint spheres only in skeleton mode */}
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

export function Skeleton3D({
  frame,
  mode,
}: {
  frame: SkeletonFrame | null;
  mode: RenderMode;
}) {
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
