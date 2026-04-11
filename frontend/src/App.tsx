import { useEffect, useState } from 'react';
import { Skeleton3D } from './components/Skeleton3D';
import { FormDashboard } from './components/FormDashboard';
import { useSkeletonFeed } from './hooks/useSkeletonFeed';

function fmtTime(ms: number) {
  const s = Math.floor(ms / 1000);
  return `${String(Math.floor(s / 60)).padStart(2, '0')}:${String(s % 60).padStart(2, '0')}`;
}

function deg(rad: number) {
  return Math.round((rad * 180) / Math.PI);
}

function jointAngles(frame: ReturnType<typeof useSkeletonFeed>['frame']) {
  if (!frame) return { hip: 0, knee: 0, trunk: 0 };
  const { hip, knee, ankle, shoulder } = frame.joints;
  const thighAng = Math.atan2(knee[0] - hip[0], hip[1] - knee[1]);
  const shinAng = Math.atan2(ankle[0] - knee[0], knee[1] - ankle[1]);
  const trunkAng = Math.atan2(hip[0] - shoulder[0], shoulder[1] - hip[1]);
  return { hip: deg(thighAng - trunkAng), knee: deg(thighAng - shinAng), trunk: deg(trunkAng) };
}

function App() {
  const { frame, source } = useSkeletonFeed();
  const [startedAt] = useState(() => performance.now());
  const [now, setNow] = useState(() => performance.now());

  useEffect(() => {
    const id = setInterval(() => setNow(performance.now()), 500);
    return () => clearInterval(id);
  }, []);

  const angles = jointAngles(frame);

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
      </header>

      {/* Main */}
      <main className="grid min-h-0 flex-1 grid-cols-[2fr_1fr] gap-4">
        <section className="relative border border-iron-border bg-iron-panel">
          <div className="pointer-events-none absolute left-4 top-3 z-10 text-[11px] tracking-[0.3em] text-iron-muted">
            SKELETON
          </div>
          <Skeleton3D frame={frame} />
          <div className="pointer-events-none absolute bottom-4 left-4 z-10 flex gap-4 font-mono text-[12px]">
            <AngleReadout label="HIP" value={angles.hip} />
            <AngleReadout label="KNEE" value={angles.knee} />
            <AngleReadout label="TRUNK" value={angles.trunk} />
          </div>
        </section>
        <section className="min-h-0">
          <FormDashboard frame={frame} />
        </section>
      </main>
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
