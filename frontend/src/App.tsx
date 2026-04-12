import { useCallback, useEffect, useState } from 'react';
import { Skeleton3D, type RenderMode } from './components/Skeleton3D';
import { useSkeletonFeed, type AxisLabel, type AxisRemaps } from './hooks/useSkeletonFeed';

function fmtTime(ms: number) {
  const s = Math.floor(ms / 1000);
  return `${String(Math.floor(s / 60)).padStart(2, '0')}:${String(s % 60).padStart(2, '0')}`;
}

function App() {
  const { frame, source, calibrate, axisRemaps, sendRemap, calibrationProgress, sendMode } = useSkeletonFeed();
  const [showAxisConfig, setShowAxisConfig] = useState(false);
  const [startedAt] = useState(() => performance.now());
  const [now, setNow] = useState(() => performance.now());
  const [mode, setMode] = useState<RenderMode>('skeleton');
  const [showIMU, setShowIMU] = useState(false);
  const [trackingMode, setTrackingMode] = useState<'arm' | 'leg'>('arm');

  // Sync tracking mode from server frames
  useEffect(() => {
    if (frame?.tracking_mode) setTrackingMode(frame.tracking_mode);
  }, [frame?.tracking_mode]);

  const handleTrackingMode = useCallback((m: 'arm' | 'leg') => {
    setTrackingMode(m);
    sendMode(m);
  }, [sendMode]);

  useEffect(() => {
    const id = setInterval(() => setNow(performance.now()), 500);
    return () => clearInterval(id);
  }, []);

  // Keyboard shortcut: R to recalibrate
  useEffect(() => {
    const handler = (e: KeyboardEvent) => {
      if (e.target instanceof HTMLInputElement || e.target instanceof HTMLSelectElement) return;
      if (e.key === 'r' || e.key === 'R') calibrate();
    };
    window.addEventListener('keydown', handler);
    return () => window.removeEventListener('keydown', handler);
  }, [calibrate]);

  const activeCount = frame?.activeJoints?.length ?? 0;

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
          <TrackingModeToggle mode={trackingMode} onChange={handleTrackingMode} />
          <button
            onClick={() => setShowIMU((v) => !v)}
            className={`border px-3 py-1 text-[11px] font-semibold tracking-[0.25em] transition-colors ${showIMU
                ? 'border-iron-good bg-iron-good/20 text-iron-good'
                : 'border-iron-border bg-iron-bg text-iron-muted hover:text-iron-text'
              }`}
          >
            IMU
          </button>
          <div
            className={`flex items-center gap-2 border px-3 py-1 text-[11px] font-semibold tracking-[0.25em] ${source === 'ws'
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
          const label = frame?.imu_labels?.[name] ?? name;
          return (
            <div
              key={name}
              className={`flex items-center gap-2 border px-3 py-1 text-[11px] font-semibold tracking-[0.15em] ${connected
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
          {/* Calibration status with progress bar */}
          <div className="relative flex items-center gap-2 border px-3 py-1 text-[11px] font-semibold tracking-[0.15em] overflow-hidden"
            style={{
              borderColor: frame?.calibrated
                ? 'rgba(34,211,154,0.5)'
                : 'rgba(251,191,36,0.5)',
              backgroundColor: frame?.calibrated
                ? 'rgba(34,211,154,0.1)'
                : 'rgba(251,191,36,0.1)',
              color: frame?.calibrated ? '#22d39a' : '#fbbf24',
            }}
          >
            {calibrationProgress > 0 && calibrationProgress < 1 && (
              <div
                className="absolute left-0 top-0 h-full bg-iron-warn/20 transition-all duration-200"
                style={{ width: `${calibrationProgress * 100}%` }}
              />
            )}
            <span className={`relative z-10 h-2 w-2 rounded-full ${
              frame?.calibrated ? 'bg-iron-good' : 'bg-iron-warn animate-pulse'
            }`} />
            <span className="relative z-10">
              {calibrationProgress > 0 && calibrationProgress < 1
                ? `CALIBRATING ${Math.round(calibrationProgress * 100)}%`
                : frame?.calibrated ? 'CALIBRATED' : 'NOT CALIBRATED'}
            </span>
          </div>
          <button
            onClick={calibrate}
            disabled={calibrationProgress > 0 && calibrationProgress < 1}
            className="border border-iron-accent bg-iron-accent/10 px-4 py-1 text-[11px] font-semibold tracking-[0.25em] text-iron-accent transition-colors hover:bg-iron-accent/20 active:bg-iron-accent/30 disabled:opacity-40 disabled:cursor-not-allowed"
            title="Press R to recalibrate"
          >
            {calibrationProgress > 0 && calibrationProgress < 1 ? 'HOLD T-POSE...' : 'CALIBRATE'}
          </button>
          <button
            onClick={() => setShowAxisConfig((v) => !v)}
            className={`border px-4 py-1 text-[11px] font-semibold tracking-[0.25em] transition-colors ${showAxisConfig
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

      {/* Euler Angles Readout */}
      {frame?.euler_angles && (
        <div className="mb-4 flex items-center gap-4 border border-iron-border bg-iron-panel px-5 py-2">
          <span className="text-[11px] font-semibold tracking-[0.25em] text-iron-muted">EULER °</span>
          {(['IMU_1', 'IMU_2', 'IMU_3'] as const).map((name) => {
            const euler = frame.euler_angles?.[name];
            const label = frame.imu_labels?.[name] ?? name;
            return (
              <div
                key={name}
                className="flex items-center gap-3 border border-iron-border bg-iron-bg px-3 py-1"
              >
                <span className="text-[10px] font-semibold tracking-[0.1em] text-iron-muted w-16">{label}</span>
                <span className="font-mono text-[11px] text-iron-text tabular-nums">
                  R<span className="text-iron-accent">{euler?.roll?.toFixed(1).padStart(7) ?? '---'}</span>
                </span>
                <span className="font-mono text-[11px] text-iron-text tabular-nums">
                  P<span className="text-iron-accent">{euler?.pitch?.toFixed(1).padStart(7) ?? '---'}</span>
                </span>
                <span className="font-mono text-[11px] text-iron-text tabular-nums">
                  Y<span className="text-iron-accent">{euler?.yaw?.toFixed(1).padStart(7) ?? '---'}</span>
                </span>
              </div>
            );
          })}
        </div>
      )}

      {/* Main — full-width 3D viewer */}
      <main className="min-h-0 flex-1">
        <section className="relative h-full border border-iron-border bg-iron-panel">
          <div className="pointer-events-none absolute left-4 top-3 z-10 flex items-center gap-3 text-[11px] tracking-[0.3em] text-iron-muted">
            <span>SKELETON</span>
            <span className="text-iron-good/80">● {activeCount} TRACKED</span>
          </div>
          <Skeleton3D frame={frame} mode={mode} showIMU={showIMU} />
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
      className={`px-3 py-1 text-[11px] font-semibold tracking-[0.25em] transition-colors ${mode === m ? 'bg-iron-accent text-white' : 'text-iron-muted hover:text-iron-text'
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

function TrackingModeToggle({ mode, onChange }: { mode: 'arm' | 'leg'; onChange: (m: 'arm' | 'leg') => void }) {
  const btn = (m: 'arm' | 'leg', label: string) => (
    <button
      key={m}
      onClick={() => onChange(m)}
      className={`px-3 py-1 text-[11px] font-semibold tracking-[0.25em] transition-colors ${mode === m ? 'bg-iron-good text-white' : 'text-iron-muted hover:text-iron-text'
        }`}
    >
      {label}
    </button>
  );
  return (
    <div className="flex border border-iron-border bg-iron-bg">
      {btn('arm', 'ARM')}
      {btn('leg', 'LEG')}
    </div>
  );
}

const AXIS_OPTIONS: AxisLabel[] = ['+X', '-X', '+Y', '-Y', '+Z', '-Z', '0'];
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
