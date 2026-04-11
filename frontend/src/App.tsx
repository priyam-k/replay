import { useEffect, useState } from 'react';
import { Skeleton3D, type RenderMode } from './components/Skeleton3D';
import { FormDashboard } from './components/FormDashboard';
import { useSkeletonFeed, type AxisLabel, type AxisRemaps } from './hooks/useSkeletonFeed';
import { resolveSkeleton } from './defaultPose';
import type { SkeletonFrame } from './types';

function fmtTime(ms: number) {
  const s = Math.floor(ms / 1000);
  return `${String(Math.floor(s / 60)).padStart(2, '0')}:${String(s % 60).padStart(2, '0')}`;
}

function deg(rad: number) {
  return Math.round((rad * 180) / Math.PI);
}

/** Check if this frame is driving the right arm (IMU arm mode). */
function isArmMode(frame: SkeletonFrame | null): boolean {
  if (!frame) return false;
  return frame.activeJoints.includes('rightElbow') || frame.activeJoints.includes('rightWrist');
}

/** Derive angles from resolved joint positions. Adapts to arm vs leg mode. */
function jointAngles(frame: SkeletonFrame | null) {
  if (!frame) return { label1: 'HIP', v1: 0, label2: 'KNEE', v2: 0, label3: 'TRUNK', v3: 0 };
  const j = resolveSkeleton(frame.joints);

  if (isArmMode(frame)) {
    // Arm angles: shoulder flexion + elbow flexion
    const upperArm = [
      j.rightElbow[0] - j.rightShoulder[0],
      j.rightElbow[1] - j.rightShoulder[1],
      j.rightElbow[2] - j.rightShoulder[2],
    ];
    const forearm = [
      j.rightWrist[0] - j.rightElbow[0],
      j.rightWrist[1] - j.rightElbow[1],
      j.rightWrist[2] - j.rightElbow[2],
    ];
    // Shoulder angle: deviation from straight down (0° = arm at side)
    const shoulderAngle = deg(Math.acos(
      Math.max(-1, Math.min(1, -upperArm[1] / Math.hypot(upperArm[0], upperArm[1], upperArm[2])))
    ));
    // Elbow angle: angle between upper arm and forearm vectors
    const dot = upperArm[0]*forearm[0] + upperArm[1]*forearm[1] + upperArm[2]*forearm[2];
    const magU = Math.hypot(upperArm[0], upperArm[1], upperArm[2]);
    const magF = Math.hypot(forearm[0], forearm[1], forearm[2]);
    const elbowAngle = magU > 0 && magF > 0
      ? deg(Math.acos(Math.max(-1, Math.min(1, dot / (magU * magF)))))
      : 0;
    return { label1: 'SHOULDER', v1: shoulderAngle, label2: 'ELBOW', v2: elbowAngle, label3: 'TRUNK', v3: 0 };
  }

  // Leg / squat angles (original)
  const trunkVec = [j.chest[1] - j.hip[1], j.chest[2] - j.hip[2]];
  const thighVec = [j.leftKnee[1] - j.leftHip[1], j.leftKnee[2] - j.leftHip[2]];
  const shinVec = [j.leftAnkle[1] - j.leftKnee[1], j.leftAnkle[2] - j.leftKnee[2]];
  const trunkAngle = Math.atan2(-trunkVec[1], trunkVec[0]);
  const thighAngle = Math.atan2(-thighVec[1], -thighVec[0]);
  const shinAngle = Math.atan2(-shinVec[1], -shinVec[0]);
  return {
    label1: 'HIP', v1: deg(Math.PI - (trunkAngle + Math.PI / 2) - thighAngle),
    label2: 'KNEE', v2: deg(thighAngle - shinAngle),
    label3: 'TRUNK', v3: deg(trunkAngle),
  };
}

function App() {
  const { frame, source, calibrate, axisRemaps, sendRemap } = useSkeletonFeed();
  const [showAxisConfig, setShowAxisConfig] = useState(false);
  const [startedAt] = useState(() => performance.now());
  const [now, setNow] = useState(() => performance.now());
  const [mode, setMode] = useState<RenderMode>('skeleton');

  useEffect(() => {
    const id = setInterval(() => setNow(performance.now()), 500);
    return () => clearInterval(id);
  }, []);

  const angles = jointAngles(frame);
  const activeCount = frame?.activeJoints.length ?? 0;

  return (
    <div className="flex h-screen w-screen flex-col bg-iron-bg p-5 text-iron-text">
      {/* Top bar */}
      <header className="mb-4 flex items-center justify-between border border-iron-border bg-iron-panel px-5 py-3">
        <div className="flex items-baseline gap-3">
          <h1 className="text-2xl font-bold tracking-tight">
            IRON<span className="text-iron-accent">FORM</span>
          </h1>
          <span className="text-[11px] tracking-[0.3em] text-iron-muted">FORMFIGHT</span>
        </div>
        <div className="flex items-center gap-3">
          <ModeToggle mode={mode} onChange={setMode} />
          <div
            className={`flex items-center gap-2 border px-3 py-1 text-[11px] font-semibold tracking-[0.25em] ${
              source === 'ws'
                ? 'border-iron-good/50 bg-iron-good/10 text-iron-good'
                : 'border-iron-warn/50 bg-iron-warn/10 text-iron-warn'
            }`}
          >
            <span className="h-1.5 w-1.5 rounded-full bg-current" />
            {source === 'ws' ? 'CONNECTED' : 'MOCK FEED'}
          </div>
          <div className="font-mono text-sm text-iron-muted">SESSION {fmtTime(now - startedAt)}</div>
        </div>
      </header>

      {/* IMU Status Bar */}
      <div className="mb-4 flex items-center gap-4 border border-iron-border bg-iron-panel px-5 py-2">
        <span className="text-[11px] font-semibold tracking-[0.25em] text-iron-muted">IMU STATUS</span>
        {(['IMU_1', 'IMU_2', 'IMU_3'] as const).map((name) => {
          const connected = frame?.imu_status?.[name] ?? false;
          const label = name === 'IMU_1' ? 'CHEST' : name === 'IMU_2' ? 'UPPER ARM' : 'FOREARM';
          return (
            <div
              key={name}
              className={`flex items-center gap-2 border px-3 py-1 text-[11px] font-semibold tracking-[0.15em] ${
                connected
                  ? 'border-iron-good/50 bg-iron-good/10 text-iron-good'
                  : 'border-iron-bad/50 bg-iron-bad/10 text-iron-bad'
              }`}
            >
              <span className={`h-2 w-2 rounded-full ${connected ? 'bg-iron-good animate-pulse' : 'bg-iron-bad'}`} />
              {name} — {label} {connected ? 'ON' : 'OFF'}
            </div>
          );
        })}
        <div className="ml-auto flex items-center gap-3">
          <div
            className={`flex items-center gap-2 border px-3 py-1 text-[11px] font-semibold tracking-[0.15em] ${
              frame?.calibrated
                ? 'border-iron-good/50 bg-iron-good/10 text-iron-good'
                : 'border-iron-warn/50 bg-iron-warn/10 text-iron-warn'
            }`}
          >
            <span className={`h-2 w-2 rounded-full ${frame?.calibrated ? 'bg-iron-good' : 'bg-iron-warn animate-pulse'}`} />
            {frame?.calibrated ? 'CALIBRATED' : 'NOT CALIBRATED'}
          </div>
          <button
            onClick={calibrate}
            className="border border-iron-accent bg-iron-accent/10 px-4 py-1 text-[11px] font-semibold tracking-[0.25em] text-iron-accent transition-colors hover:bg-iron-accent/20 active:bg-iron-accent/30"
          >
            CALIBRATE
          </button>
          <button
            onClick={() => setShowAxisConfig((v) => !v)}
            className={`border px-4 py-1 text-[11px] font-semibold tracking-[0.25em] transition-colors ${
              showAxisConfig
                ? 'border-iron-accent bg-iron-accent/20 text-iron-accent'
                : 'border-iron-border bg-iron-bg text-iron-muted hover:text-iron-text'
            }`}
          >
            AXIS CONFIG
          </button>
        </div>
      </div>

      {/* Axis Remap Panel */}
      {showAxisConfig && (
        <AxisConfigPanel remaps={axisRemaps} onRemap={sendRemap} />
      )}

      {/* Main */}
      <main className="grid min-h-0 flex-1 grid-cols-[2fr_1fr] gap-4">
        <section className="relative border border-iron-border bg-iron-panel">
          <div className="pointer-events-none absolute left-4 top-3 z-10 flex items-center gap-3 text-[11px] tracking-[0.3em] text-iron-muted">
            <span>SKELETON</span>
            <span className="text-iron-good/80">● {activeCount} TRACKED</span>
          </div>
          <Skeleton3D frame={frame} mode={mode} />
          <div className="pointer-events-none absolute bottom-4 left-4 z-10 flex gap-4 font-mono text-[12px]">
            <AngleReadout label={angles.label1} value={angles.v1} />
            <AngleReadout label={angles.label2} value={angles.v2} />
            <AngleReadout label={angles.label3} value={angles.v3} />
          </div>
        </section>
        <section className="min-h-0">
          <FormDashboard frame={frame} />
        </section>
      </main>
    </div>
  );
}

function ModeToggle({ mode, onChange }: { mode: RenderMode; onChange: (m: RenderMode) => void }) {
  const btn = (m: RenderMode, label: string) => (
    <button
      key={m}
      onClick={() => onChange(m)}
      className={`px-3 py-1 text-[11px] font-semibold tracking-[0.25em] transition-colors ${
        mode === m ? 'bg-iron-accent text-white' : 'text-iron-muted hover:text-iron-text'
      }`}
    >
      {label}
    </button>
  );
  return (
    <div className="flex border border-iron-border bg-iron-bg">
      {btn('skeleton', 'SKELETON')}
      {btn('figure', 'FIGURE')}
    </div>
  );
}

function AngleReadout({ label, value }: { label: string; value: number }) {
  return (
    <div className="border border-iron-border bg-iron-bg/80 px-3 py-2 backdrop-blur">
      <div className="text-[9px] tracking-[0.25em] text-iron-muted">{label}</div>
      <div className="tabular-nums text-iron-text">{value}°</div>
    </div>
  );
}

const AXIS_OPTIONS: AxisLabel[] = ['+X', '-X', '+Y', '-Y', '+Z', '-Z'];
const IMU_LABELS: Record<string, string> = {
  IMU_1: 'CHEST',
  IMU_2: 'UPPER ARM',
  IMU_3: 'FOREARM',
};
const LOGICAL_AXES = ['ROLL (X)', 'PITCH (Y)', 'YAW (Z)'];

function AxisConfigPanel({
  remaps,
  onRemap,
}: {
  remaps: AxisRemaps;
  onRemap: (imuName: string, axes: [AxisLabel, AxisLabel, AxisLabel]) => void;
}) {
  return (
    <div className="mb-4 border border-iron-border bg-iron-panel px-5 py-3">
      <div className="mb-3 text-[11px] font-semibold tracking-[0.25em] text-iron-muted">
        AXIS MAPPING — PHYSICAL → LOGICAL
      </div>
      <div className="grid grid-cols-3 gap-4">
        {(['IMU_1', 'IMU_2', 'IMU_3'] as const).map((imuName) => {
          const current = remaps[imuName] ?? ['+X', '+Y', '+Z'];
          return (
            <div key={imuName} className="border border-iron-border bg-iron-bg p-3">
              <div className="mb-2 text-[11px] font-semibold tracking-[0.15em] text-iron-text">
                {imuName} — {IMU_LABELS[imuName]}
              </div>
              {LOGICAL_AXES.map((axisLabel, i) => (
                <div key={axisLabel} className="mb-1.5 flex items-center gap-2">
                  <span className="w-20 text-[10px] tracking-[0.1em] text-iron-muted">{axisLabel}</span>
                  <select
                    value={current[i]}
                    onChange={(e) => {
                      const next = [...current] as [AxisLabel, AxisLabel, AxisLabel];
                      next[i] = e.target.value as AxisLabel;
                      onRemap(imuName, next);
                    }}
                    className="border border-iron-border bg-iron-bg px-2 py-1 text-[11px] font-mono text-iron-text focus:border-iron-accent focus:outline-none"
                  >
                    {AXIS_OPTIONS.map((opt) => (
                      <option key={opt} value={opt}>
                        {opt}
                      </option>
                    ))}
                  </select>
                </div>
              ))}
            </div>
          );
        })}
      </div>
    </div>
  );
}

export default App;
