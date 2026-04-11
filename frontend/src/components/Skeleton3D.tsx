import { Canvas, useFrame } from '@react-three/fiber';
import { OrbitControls, Grid } from '@react-three/drei';
import { useMemo, useRef } from 'react';
import * as THREE from 'three';
import type { SkeletonFrame, Vec3 } from '../types';

const ALPHA = 0.35; // EMA smoothing

type Smoothed = Record<'hip' | 'knee' | 'ankle' | 'shoulder', THREE.Vector3>;

function Bone({ a, b, color }: { a: THREE.Vector3; b: THREE.Vector3; color: string }) {
  const ref = useRef<THREE.Mesh>(null);
  useFrame(() => {
    const mesh = ref.current;
    if (!mesh) return;
    const mid = new THREE.Vector3().addVectors(a, b).multiplyScalar(0.5);
    const dir = new THREE.Vector3().subVectors(b, a);
    const len = dir.length();
    mesh.position.copy(mid);
    mesh.scale.set(1, len, 1);
    mesh.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir.clone().normalize());
  });
  return (
    <mesh ref={ref}>
      <cylinderGeometry args={[0.025, 0.025, 1, 12]} />
      <meshStandardMaterial color={color} metalness={0.4} roughness={0.3} emissive={color} emissiveIntensity={0.3} />
    </mesh>
  );
}

function Joint({ p, color = '#ff3b3b' }: { p: THREE.Vector3; color?: string }) {
  const ref = useRef<THREE.Mesh>(null);
  useFrame(() => {
    ref.current?.position.copy(p);
  });
  return (
    <mesh ref={ref}>
      <sphereGeometry args={[0.05, 20, 20]} />
      <meshStandardMaterial color={color} emissive={color} emissiveIntensity={0.6} />
    </mesh>
  );
}

function Rig({ frame }: { frame: SkeletonFrame }) {
  const smooth = useMemo<Smoothed>(
    () => ({
      hip: new THREE.Vector3(),
      knee: new THREE.Vector3(),
      ankle: new THREE.Vector3(),
      shoulder: new THREE.Vector3(),
    }),
    [],
  );

  useFrame(() => {
    (Object.keys(smooth) as (keyof Smoothed)[]).forEach((k) => {
      const target = frame.joints[k] as Vec3;
      smooth[k].lerp(new THREE.Vector3(target[0], target[1], target[2]), ALPHA);
    });
  });

  const trunkBad = frame.form.errors.some((e) => e.toLowerCase().includes('lean'));
  const kneeBad = frame.form.errors.some(
    (e) => e.toLowerCase().includes('valgus') || e.toLowerCase().includes('caving'),
  );
  const depthBad = frame.form.errors.some((e) => e.toLowerCase().includes('parallel'));

  const good = '#22d39a';
  const bad = '#ff3b3b';

  return (
    <>
      <Joint p={smooth.shoulder} />
      <Joint p={smooth.hip} />
      <Joint p={smooth.knee} color={kneeBad ? bad : '#ff3b3b'} />
      <Joint p={smooth.ankle} />
      <Bone a={smooth.shoulder} b={smooth.hip} color={trunkBad ? bad : good} />
      <Bone a={smooth.hip} b={smooth.knee} color={depthBad ? bad : good} />
      <Bone a={smooth.knee} b={smooth.ankle} color={good} />
    </>
  );
}

export function Skeleton3D({ frame }: { frame: SkeletonFrame | null }) {
  return (
    <Canvas camera={{ position: [2.2, 1.2, 2.2], fov: 45 }} shadows>
      <color attach="background" args={['#0a0b0f']} />
      <ambientLight intensity={0.4} />
      <directionalLight position={[4, 5, 3]} intensity={1.1} castShadow />
      <Grid
        args={[10, 10]}
        cellColor="#1f2330"
        sectionColor="#2a3040"
        fadeDistance={10}
        infiniteGrid
      />
      {frame && <Rig frame={frame} />}
      <OrbitControls target={[0, 0.7, 0]} enablePan={false} />
    </Canvas>
  );
}
