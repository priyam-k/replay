import { useEffect, useRef, useState } from 'react';
import { Skeleton3D, type RenderMode } from './components/Skeleton3D';
import { FormDashboard } from './components/FormDashboard';
import { useSkeletonFeed } from './hooks/useSkeletonFeed';
import { useRecording } from './hooks/useRecording';
import { useReplay } from './hooks/useReplay';
import { resolveSkeleton } from './defaultPose';
import type { Recording, SkeletonFrame } from './types';

// ── Utilities ──────────────────────────────────────────────────────────────────

function fmtTime(ms: number) {
  const s = Math.floor(ms / 1000);
  return `${String(Math.floor(s / 60)).padStart(2, '0')}:${String(s % 60).padStart(2, '0')}`;
}

function fmtSec(s: number) {
  const m = Math.floor(s / 60);
  const sec = Math.floor(s % 60);
  return `${String(m).padStart(2, '0')}:${String(sec).padStart(2, '0')}`;
}

function deg(rad: number) {
  return Math.round((rad * 180) / Math.PI);
}

function jointAngles(frame: SkeletonFrame | null) {
  if (!frame) return { hip: 0, knee: 0, trunk: 0 };
  const j = resolveSkeleton(frame.joints);
  const trunkVec = [j.chest[1] - j.hip[1], j.chest[2] - j.hip[2]];
  const thighVec = [j.leftKnee[1] - j.leftHip[1], j.leftKnee[2] - j.leftHip[2]];
  const shinVec  = [j.leftAnkle[1] - j.leftKnee[1], j.leftAnkle[2] - j.leftKnee[2]];
  const trunkAngle = Math.atan2(-trunkVec[1], trunkVec[0]);
  const thighAngle = Math.atan2(-thighVec[1], -thighVec[0]);
  const shinAngle  = Math.atan2(-shinVec[1],  -shinVec[0]);
  return {
    trunk: deg(trunkAngle),
    hip:   deg(Math.PI - (trunkAngle + Math.PI / 2) - thighAngle),
    knee:  deg(thighAngle - shinAngle),
  };
}

// ── App ────────────────────────────────────────────────────────────────────────

type AppMode = 'live' | 'replay';

function App() {
  const { frame: liveFrame, source } = useSkeletonFeed();
  const { snapshot } = useRecording(liveFrame);

  const [appMode, setAppMode]       = useState<AppMode>('live');
  const [recording, setRecording]   = useState<Recording | null>(null);
  const [renderMode, setRenderMode] = useState<RenderMode>('skeleton');

  const replay = useReplay(recording);

  const [startedAt] = useState(() => performance.now());
  const [now, setNow] = useState(() => performance.now());
  useEffect(() => {
    const id = setInterval(() => setNow(performance.now()), 500);
    return () => clearInterval(id);
  }, []);

  const activeFrame = appMode === 'live' ? liveFrame : replay.frame;
  const angles      = jointAngles(activeFrame);
  const activeCount = activeFrame?.activeJoints.length ?? 0;

  const enterReplay = () => {
    const rec = snapshot();
    if (rec.length < 5) return; // need at least a tiny bit of footage
    setRecording(rec);
    setAppMode('replay');
  };

  const exitReplay = () => {
    setAppMode('live');
    setRecording(null);
  };

  return (
    <div className="flex h-screen w-screen flex-col bg-iron-bg p-5 text-iron-text">

      {/* ── Top bar ── */}
      <header className="mb-4 flex items-center justify-between border border-iron-border bg-iron-panel px-5 py-3">
        <div className="flex items-baseline gap-3">
          <h1 className="text-2xl font-bold tracking-tight">
            IRON<span className="text-iron-accent">FORM</span>
          </h1>
          <span className="text-[11px] tracking-[0.3em] text-iron-muted">FORMFIGHT</span>
          {appMode === 'replay' && (
            <span className="ml-1 rounded-sm bg-iron-accent/20 px-2 py-0.5 text-[10px] font-bold tracking-[0.2em] text-iron-accent">
              REPLAY
            </span>
          )}
        </div>

        <div className="flex items-center gap-3">
          <ModeToggle mode={renderMode} onChange={setRenderMode} />

          {/* Replay / Live toggle */}
          {appMode === 'live' ? (
            <button
              onClick={enterReplay}
              className="flex items-center gap-2 border border-iron-border bg-iron-panel px-3 py-1 text-[11px] font-semibold tracking-[0.25em] text-iron-muted transition-colors hover:border-iron-accent/50 hover:text-iron-accent"
            >
              ⏮ REPLAY
            </button>
          ) : (
            <button
              onClick={exitReplay}
              className="flex items-center gap-2 border border-iron-good/50 bg-iron-good/10 px-3 py-1 text-[11px] font-semibold tracking-[0.25em] text-iron-good transition-colors hover:bg-iron-good/20"
            >
              ● LIVE
            </button>
          )}

          {appMode === 'live' && (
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
          )}

          <div className="font-mono text-sm text-iron-muted">
            SESSION {fmtTime(now - startedAt)}
          </div>
        </div>
      </header>

      {/* ── Main ── */}
      <main className="grid min-h-0 flex-1 grid-cols-[2fr_1fr] gap-4">

        {/* Skeleton panel */}
        <section className="relative flex flex-col border border-iron-border bg-iron-panel">
          <div className="pointer-events-none absolute left-4 top-3 z-10 flex items-center gap-3 text-[11px] tracking-[0.3em] text-iron-muted">
            <span>SKELETON</span>
            <span className="text-iron-good/80">● {activeCount} TRACKED</span>
          </div>

          <Skeleton3D frame={activeFrame} mode={renderMode} />

          {/* Angle readouts */}
          <div className="pointer-events-none absolute bottom-4 left-4 z-10 flex gap-4 font-mono text-[12px]">
            <AngleReadout label="HIP"   value={angles.hip} />
            <AngleReadout label="KNEE"  value={angles.knee} />
            <AngleReadout label="TRUNK" value={angles.trunk} />
          </div>

          {/* Replay controls overlay */}
          {appMode === 'replay' && recording && (
            <ReplayControls replay={replay} />
          )}
        </section>

        {/* Dashboard */}
        <section className="min-h-0">
          <FormDashboard frame={activeFrame} />
        </section>
      </main>
    </div>
  );
}

// ── Sub-components ─────────────────────────────────────────────────────────────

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
      {btn('figure',   'FIGURE')}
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

function ReplayControls({ replay }: { replay: ReturnType<typeof useReplay> }) {
  const { playhead, duration, playing, play, pause, seek } = replay;
  const barRef = useRef<HTMLDivElement>(null);

  const seekFromEvent = (e: React.MouseEvent) => {
    const bar = barRef.current;
    if (!bar || duration === 0) return;
    const rect = bar.getBoundingClientRect();
    const frac = Math.max(0, Math.min(1, (e.clientX - rect.left) / rect.width));
    seek(frac * duration);
  };

  const progress = duration > 0 ? playhead / duration : 0;

  return (
    <div className="absolute bottom-0 left-0 right-0 z-20 border-t border-iron-border bg-iron-bg/95 px-4 py-3 backdrop-blur">
      {/* Timeline scrubber */}
      <div
        ref={barRef}
        className="relative mb-3 h-1.5 w-full cursor-pointer bg-iron-border"
        onClick={seekFromEvent}
        onMouseMove={(e) => e.buttons === 1 && seekFromEvent(e)}
      >
        {/* Filled portion */}
        <div
          className="absolute inset-y-0 left-0 bg-iron-accent transition-none"
          style={{ width: `${progress * 100}%` }}
        />
        {/* Scrubber thumb */}
        <div
          className="absolute top-1/2 h-3 w-3 -translate-x-1/2 -translate-y-1/2 rounded-full border border-iron-accent bg-iron-bg"
          style={{ left: `${progress * 100}%` }}
        />
      </div>

      {/* Controls row */}
      <div className="flex items-center gap-4">
        {/* Play / Pause */}
        <button
          onClick={playing ? pause : play}
          className="flex h-7 w-7 items-center justify-center border border-iron-border bg-iron-panel text-iron-text transition-colors hover:border-iron-accent/60 hover:text-iron-accent"
        >
          {playing ? '⏸' : '▶'}
        </button>

        {/* Time */}
        <span className="font-mono text-[11px] text-iron-muted tabular-nums">
          {fmtSec(playhead)} / {fmtSec(duration)}
        </span>

        {/* Playback speed label */}
        <span className="ml-auto text-[10px] tracking-[0.2em] text-iron-muted">
          1× SPEED
        </span>
      </div>
    </div>
  );
}

export default App;
