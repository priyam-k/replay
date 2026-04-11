import { useEffect, useState } from 'react';
import { Skeleton3D, type RenderMode } from './components/Skeleton3D';
import { FormDashboard } from './components/FormDashboard';
import { DebugPanel } from './components/DebugPanel';
import { useSkeletonFeed } from './hooks/useSkeletonFeed';
import { resolveSkeleton } from './defaultPose';
import type { PoseFrame } from './types';

function fmtTime(ms: number) {
  const s = Math.floor(ms / 1000);
  return `${String(Math.floor(s / 60)).padStart(2, '0')}:${String(s % 60).padStart(2, '0')}`;
}

function deg(rad: number) {
  return Math.round((rad * 180) / Math.PI);
}

function jointAngles(frame: PoseFrame | null) {
  if (!frame) return { hip: 0, knee: 0, trunk: 0 };
  const j = resolveSkeleton(frame.joints);
  const trunkVec = [j.chest[1] - j.hip[1], j.chest[2] - j.hip[2]];
  const thighVec = [j.leftKnee[1] - j.leftHip[1], j.leftKnee[2] - j.leftHip[2]];
  const shinVec  = [j.leftAnkle[1] - j.leftKnee[1], j.leftAnkle[2] - j.leftKnee[2]];
  const trunkAngle = Math.atan2(-trunkVec[1], trunkVec[0]);
  const thighAngle = Math.atan2(-thighVec[1], -thighVec[0]);
  const shinAngle  = Math.atan2(-shinVec[1], -shinVec[0]);
  return {
    trunk: deg(trunkAngle),
    hip:   deg(Math.PI - (trunkAngle + Math.PI / 2) - thighAngle),
    knee:  deg(thighAngle - shinAngle),
  };
}

function App() {
  const { frame, source, send } = useSkeletonFeed();
  const [startedAt] = useState(() => performance.now());
  const [now, setNow] = useState(() => performance.now());
  const [mode, setMode] = useState<RenderMode>('skeleton');

  useEffect(() => {
    const id = setInterval(() => setNow(performance.now()), 500);
    return () => clearInterval(id);
  }, []);

  const angles      = jointAngles(frame);
  const activeCount = frame?.active_joints.length ?? 0;
  const isMock        = source === 'mock';
  const isConnecting  = source === 'connecting';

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
              isMock        ? 'border-iron-warn/50   bg-iron-warn/10   text-iron-warn'
              : isConnecting ? 'border-iron-muted/50  bg-iron-muted/10  text-iron-muted'
                             : 'border-iron-good/50   bg-iron-good/10   text-iron-good'
            }`}
          >
            <span className={`h-1.5 w-1.5 rounded-full bg-current ${isConnecting ? 'animate-pulse' : ''}`} />
            {isMock ? 'MOCK FEED' : isConnecting ? 'CONNECTING…' : 'CONNECTED'}
          </div>
          <div className="font-mono text-sm text-iron-muted">SESSION {fmtTime(now - startedAt)}</div>
        </div>
      </header>

      {/* Main */}
      <main className="grid min-h-0 flex-1 grid-cols-[2fr_1fr] gap-4">
        {/* 3D viewport */}
        <section className="relative border border-iron-border bg-iron-panel">
          <div className="pointer-events-none absolute left-4 top-3 z-10 flex items-center gap-3 text-[11px] tracking-[0.3em] text-iron-muted">
            <span>SKELETON</span>
            <span className="text-iron-good/80">● {activeCount} TRACKED</span>
          </div>
          <Skeleton3D frame={frame} mode={mode} />
          <div className="pointer-events-none absolute bottom-4 left-4 z-10 flex gap-4 font-mono text-[12px]">
            <AngleReadout label="HIP"   value={angles.hip}   />
            <AngleReadout label="KNEE"  value={angles.knee}  />
            <AngleReadout label="TRUNK" value={angles.trunk} />
          </div>
        </section>

        {/* Right sidebar */}
        <section className="flex min-h-0 flex-col gap-4 overflow-y-auto">
          <div className="flex-1">
            <FormDashboard frame={frame} />
          </div>
          <DebugPanel send={send} disabled={isMock || isConnecting} />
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

export default App;
