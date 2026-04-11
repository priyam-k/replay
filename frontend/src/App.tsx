import { useEffect, useState } from 'react';
import { Skeleton3D, type RenderMode } from './components/Skeleton3D';
import { FormDashboard } from './components/FormDashboard';
import { useSkeletonFeed } from './hooks/useSkeletonFeed';
import { resolveSkeleton } from './defaultPose';
import type { SkeletonFrame } from './types';

function fmtTime(ms: number) {
  const s = Math.floor(ms / 1000);
  return `${String(Math.floor(s / 60)).padStart(2, '0')}:${String(s % 60).padStart(2, '0')}`;
}

function deg(rad: number) {
  return Math.round((rad * 180) / Math.PI);
}

function jointAngles(frame: SkeletonFrame | null) {
  if (!frame) return { hip: 0, knee: 0, trunk: 0 };
  const j = resolveSkeleton(frame.joints);
  const trunkVec = [j.chest[1] - j.hip[1], j.chest[2] - j.hip[2]];
  const thighVec = [j.leftKnee[1] - j.leftHip[1], j.leftKnee[2] - j.leftHip[2]];
  const shinVec = [j.leftAnkle[1] - j.leftKnee[1], j.leftAnkle[2] - j.leftKnee[2]];
  const trunkAngle = Math.atan2(-trunkVec[1], trunkVec[0]);
  const thighAngle = Math.atan2(-thighVec[1], -thighVec[0]);
  const shinAngle = Math.atan2(-shinVec[1], -shinVec[0]);
  return {
    trunk: deg(trunkAngle),
    hip: deg(Math.PI - (trunkAngle + Math.PI / 2) - thighAngle),
    knee: deg(thighAngle - shinAngle),
  };
}

function App() {
  const { frame, source } = useSkeletonFeed();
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
    <div className="flex h-screen w-screen flex-col bg-iron-bg p-4 text-iron-text font-body">
      {/* ── Top bar ── */}
      <header className="retro-panel mb-3 flex items-center justify-between px-4 py-2.5">
        {/* Title */}
        <div className="flex items-center gap-4">
          <h1
            className="font-pixel text-iron-accent glow"
            style={{ fontSize: '18px', letterSpacing: '2px' }}
          >
            IRON<span style={{ color: '#ccffcc' }}>FORM</span>
          </h1>
          <span className="text-iron-muted text-2xl tracking-widest">// FORMFIGHT //</span>
        </div>

        {/* Status cluster */}
        <div className="flex items-center gap-4">
          <ModeToggle mode={mode} onChange={setMode} />

          <div
            className={`flex items-center gap-2 border px-3 py-1 text-xl tracking-widest ${
              source === 'ws'
                ? 'border-iron-good/40 text-iron-good'
                : 'border-iron-warn/40 text-iron-warn'
            }`}
          >
            <span className="animate-blink">█</span>
            {source === 'ws' ? 'ONLINE' : 'DEMO MODE'}
          </div>

          <div className="text-iron-muted text-2xl tracking-widest">
            T+ {fmtTime(now - startedAt)}
          </div>
        </div>
      </header>

      {/* ── Main ── */}
      <main className="grid min-h-0 flex-1 grid-cols-[2fr_1fr] gap-3">
        {/* Skeleton viewport */}
        <section className="retro-panel relative flex flex-col">
          {/* Top overlay labels */}
          <div className="pointer-events-none absolute left-3 top-2 z-10 flex items-center gap-3 text-iron-muted text-xl tracking-widest">
            <span>// SKELETON VIEW //</span>
            <span className="text-iron-accent glow-sm">▶ {activeCount} SENSORS ACTIVE</span>
          </div>

          <Skeleton3D frame={frame} mode={mode} />

          {/* Bottom angle readouts */}
          <div className="pointer-events-none absolute bottom-3 left-3 z-10 flex gap-3">
            <AngleReadout label="HIP" value={angles.hip} />
            <AngleReadout label="KNEE" value={angles.knee} />
            <AngleReadout label="TRUNK" value={angles.trunk} />
          </div>

          {/* Corner decorations */}
          <CornerDeco />
        </section>

        {/* Dashboard panel */}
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
      className={`px-3 py-1 text-xl tracking-widest transition-colors ${
        mode === m
          ? 'bg-iron-accent text-iron-bg font-pixel'
          : 'text-iron-muted hover:text-iron-text'
      }`}
      style={mode === m ? { fontSize: '10px' } : {}}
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
    <div className="border border-iron-border bg-iron-bg/90 px-3 py-1.5">
      <div className="text-iron-muted" style={{ fontSize: '14px', letterSpacing: '2px' }}>{label}</div>
      <div className="text-iron-accent glow-sm text-3xl tabular-nums">{value}°</div>
    </div>
  );
}

/** Pixel-art style corner brackets drawn with Unicode box characters */
function CornerDeco() {
  const cls = 'pointer-events-none absolute text-iron-border text-2xl leading-none select-none';
  return (
    <>
      <span className={`${cls} left-2 top-2`}>╔</span>
      <span className={`${cls} right-2 top-2`}>╗</span>
      <span className={`${cls} left-2 bottom-2`}>╚</span>
      <span className={`${cls} right-2 bottom-2`}>╝</span>
    </>
  );
}

export default App;
