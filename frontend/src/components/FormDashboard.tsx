import type { SkeletonFrame } from '../types';
import { ScoreMeter } from './ScoreMeter';
import { RepCounter } from './RepCounter';
import { ErrorCallouts } from './ErrorCallouts';

function RetroPanel({ children, className = '' }: { children: React.ReactNode; className?: string }) {
  return (
    <div className={`retro-panel ${className}`}>{children}</div>
  );
}

export function FormDashboard({ frame }: { frame: SkeletonFrame | null }) {
  const score = frame?.form.score ?? 0;
  const reps = frame?.form.rep_count ?? 0;
  const errors = frame?.form.errors ?? [];

  return (
    <div className="flex h-full flex-col gap-3">
      {/* Score ring */}
      <RetroPanel className="flex flex-col items-center px-4 pt-4 pb-3">
        <ScoreMeter score={score} />
      </RetroPanel>

      {/* Rep counter */}
      <RetroPanel className="flex items-center justify-center">
        <RepCounter reps={reps} />
      </RetroPanel>

      {/* Error callouts */}
      <RetroPanel className="flex-1 px-4 py-3">
        <ErrorCallouts errors={errors} />
      </RetroPanel>

      {/* Status footer */}
      <RetroPanel className="flex items-center justify-between px-4 py-2">
        <div className="flex items-center gap-2 text-iron-accent text-xl">
          <span className="animate-blink">█</span>
          <span className="tracking-widest glow-sm">RECORDING</span>
        </div>
        <span className="text-iron-muted text-xl tracking-widest">IRONFORM v0.1</span>
      </RetroPanel>
    </div>
  );
}
